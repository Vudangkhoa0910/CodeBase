#!/usr/bin/env python3
"""
AI Model Test BGR - ROS2 NO-MAP Version
Behaviour Cloning model for lane following WITHOUT routed_map.
Uses go_straight.jpg static map as default — AI drives on camera alone.
Matching ROS1 no-map behavior: when map_flag=False, uses go_straight.jpg.

Usage: ./ai_nomap.sh  (inside Docker)
"""

import os
# ── V23-perf: Thread limits BEFORE any library imports ─────────────────────
# Ngăn OpenCV/numpy/OpenBLAS spawn background threads trên ARM64.
# ROS1 chạy single-thread nên không bị vấn đề này.
# Trên Jetson Xavier NX (6 cores), mỗi thư viện có thể spawn 6 threads mặc định
# → tổng ~18+ threads cho 1 process → context switch overhead cực lớn.
os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('MKL_NUM_THREADS', '1')
os.environ.setdefault('NUMEXPR_NUM_THREADS', '1')
os.environ.setdefault('VECLIB_MAXIMUM_THREADS', '1')
# ── NVDEC hardware HEVC decode ──────────────────────────────────────────
# Now handled centrally by set_ffmpeg_env() in rtsp_camera.py.
# video_codec;hevc_cuvid is included there — no need for separate setdefault.

import time
import threading
import cv2
import numpy as np
import onnxruntime as ort
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

from std_msgs.msg import String, Float32, Int32, Header
from sensor_msgs.msg import NavSatFix, Image, CompressedImage
from nav_msgs.msg import Odometry
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory

from behaviour_cloning_ros2.rtsp_camera import CameraStream, set_ffmpeg_env
set_ffmpeg_env()   # set FFMPEG options for RTSP (stimeout, err_detect)

# V23-perf: Limit OpenCV internal threading (TBB/OpenMP on Jetson)
# Must be called AFTER cv2 import. Default = nproc (6 on Xavier NX)
# → mỗi cv2.resize() spawn 6 threads → context switch overhead khổng lồ.
cv2.setNumThreads(1)

# V23-gpu: GPU preprocessing — PyCUDA fused kernel (resize+normalize+transpose)
# Replaces CPU pipeline (~11ms) with GPU kernel (~2.5ms) + frees CPU cores
_GPU_PP_AVAILABLE = False
if os.environ.get('FORCE_CPU_PREPROCESS', '0') != '1':
    try:
        from behaviour_cloning_ros2.gpu_preprocess import GpuPreprocessor
        _GPU_PP_AVAILABLE = True
    except ImportError:
        pass

# Import custom messages
from cargobot_msgs.msg import (
    DriveState, 
    Safety,
    LaneFollowing,
    GlobalPath,
    MapStatus, 
    MotionStatus, 
    RobotStatus
)

# ============== Configuration ==============
# Direct camera RTSP — kết nối thẳng tới camera (không qua NUC relay)
# Cùng mạng 192.169.2.x với Docker container — latency thấp nhất, không HEVC re-encode thêm
# Source: mediamtx config trên NUC /usr/local/etc/mediamtx.yml
DIRECT_CAM = {
    'front':         'rtsp://192.169.2.123:5005/routecam',
    'right':         'rtsp://192.169.2.122:5005/routecam',
    'left':          'rtsp://192.169.2.124:5005/routecam',
    'back':          'rtsp://192.169.2.120:5005/routecam',
    'traffic_light': 'rtsp://192.169.2.121:5005/routecam',
}

# Get package path
try:
    PACKAGE_DIR = get_package_share_directory('behaviour_cloning_ros2')
except Exception:
    PACKAGE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

MODELS_DIR = os.path.join(PACKAGE_DIR, "models")
MAP_DIR = os.path.join(PACKAGE_DIR, "map")

# Model path - model 3 - 23/09/2025 version
MODEL_PATH = os.path.join(MODELS_DIR, 'bulldog_sumtn_adaptive_full_ocp_pnk_v4_v8_256_e77_a100_bgr.onnx')

RESIZE_DIM = (256, 256)
AI_RATE = 30  # Hz — realistic target (CUDA Graph inference ~21ms → ~47 FPS GPU-bound)
ANGULAR_OFFSET = 0.002
DEBUG = False
# Frame từ RTSP cũ hơn giá trị này (giây) sẽ bị bỏ qua — tránh inference trên ảnh stale
FRAME_MAX_AGE = 1.0    # frame cũ hơn 1s mới skip — giảm drop do RTSP hiccup ngắn

# Pre-computed ImageNet normalization constants (pixel domain [0,255]).
# Computed once at module level — avoids np.array() allocation inside the hot loop.
_IMG_MEAN_U8    = np.array([0.485 * 255.0, 0.456 * 255.0, 0.406 * 255.0], dtype=np.float32)
_IMG_STD_INV_U8 = (1.0 / np.array([0.229 * 255.0, 0.224 * 255.0, 0.225 * 255.0], dtype=np.float32))

# ROS1-compat: routed_map normalization must use uint8-domain mean/std on [0,1] data.
# In ROS1, normalize() always scales mean by 255 (mean*=max_pixel_value), so after
# map/255.0 the subtraction (pixel_01 − 123.675) collapses ALL values to ≈ −2.1.
# The model was trained/tuned with this "dead map" input — it steers on camera alone.
# Using float-domain mean ([0.485…]) gives correct normalization but feeds real map
# content the model can't interpret, causing consistent rightward drift (AV ≈ −0.18).
# Keep uint8-domain constants here to match ROS1 exactly.
_MAP_MEAN_U8    = _IMG_MEAN_U8       # [123.675, 116.28, 103.53] — same as camera
_MAP_STD_INV_U8 = _IMG_STD_INV_U8   # 1/[58.395, 57.12, 57.375] — same as camera

# ============== Helper Functions ==============
py_clip = lambda x, l, u: l if x < l else u if x > u else x


def center_crop(img, dim):
    """Returns center cropped image"""
    width, height = img.shape[1], img.shape[0]
    crop_width = dim[0] if dim[0] < img.shape[1] else img.shape[1]
    crop_height = dim[1] if dim[1] < img.shape[0] else img.shape[0]
    mid_x, mid_y = int(width / 2), int(height / 2)
    cw2, ch2 = int(crop_width / 2), int(crop_height / 2)
    crop_img = img[mid_y - ch2:mid_y + ch2, mid_x - cw2:mid_x + cw2]
    return crop_img


def normalize_cv2(img, mean, denominator):
    if mean.shape and len(mean) != 4 and mean.shape != img.shape:
        mean = np.array(mean.tolist() + [0] * (4 - len(mean)), dtype=np.float64)
    if not denominator.shape:
        denominator = np.array([denominator.tolist()] * 4, dtype=np.float64)
    elif len(denominator) != 4 and denominator.shape != img.shape:
        denominator = np.array(denominator.tolist() + [1] * (4 - len(denominator)), dtype=np.float64)
    img = np.ascontiguousarray(img.astype("float32"))
    cv2.subtract(img, mean.astype(np.float64), img)
    cv2.multiply(img, denominator.astype(np.float64), img)
    return img


def normalize_numpy(img, mean, denominator):
    img = img.astype(np.float32)
    img -= mean
    img *= denominator
    return img


def normalize(img, mean, std, max_pixel_value=255.0):
    """Pure float32 normalize — avoids float64 upcasting in cv2 path."""
    mean = np.array(mean, dtype=np.float32) * max_pixel_value
    std  = np.array(std,  dtype=np.float32) * max_pixel_value
    return (img.astype(np.float32) - mean) / std


def convert_rad_to_degree(rad):
    rad = (rad + np.pi) % (2 * np.pi)
    deg = math.degrees(rad)
    deg = max(0, min(deg, 360))
    return np.int64(deg)


def convert_map_color(input_map):
    """Convert map color for old format compatibility"""
    new_map = np.full(input_map.shape, [255, 0, 0])
    L_limit = np.array([0, 0, 0])
    U_limit = np.array([70, 70, 70])
    black_mask = cv2.inRange(input_map, L_limit, U_limit)
    
    L_limit = np.array([150, 150, 150])
    U_limit = np.array([255, 255, 255])
    white_mask = cv2.inRange(input_map, L_limit, U_limit)
    
    new_map[black_mask > 0] = [255, 255, 255]
    new_map[white_mask > 0] = [0, 0, 0]
    return new_map


def adjust_steering_angle_base_on_speed(crr_speed, angular_vel, crr_offset):
    """Adjust steering angle based on current speed"""
    real_crr_offset = 0
    if crr_speed < 1.5:
        real_crr_offset = crr_offset
        if angular_vel > 0:
            angular_vel *= 1.8
        else:
            angular_vel *= 1.3
    elif crr_speed < 2.2:
        real_crr_offset = crr_offset * 0.9
        if angular_vel > 0:
            angular_vel *= 1.6
        else:
            angular_vel *= 1.2
    elif crr_speed < 3:
        real_crr_offset = crr_offset * 0.75
        if angular_vel > 0:
            angular_vel *= 1.5
        else:
            angular_vel *= 1.1
    elif crr_speed < 3.5:
        real_crr_offset = crr_offset * 0.65
        angular_vel *= 1.3
    else:
        angular_vel *= 1.2
        real_crr_offset = crr_offset * 0.55
    
    angular_vel += real_crr_offset
    return angular_vel, real_crr_offset


# ============== Main Node Class ==============
class SteeringPredictorNode(Node):
    """ROS2 Node for AI steering prediction"""
    
    def __init__(self):
        super().__init__('ai_model_test_bgr_rtsp_node')
        
        # Declare parameters
        self.declare_parameter('model_path', MODEL_PATH)
        self.declare_parameter('ai_rate', AI_RATE)
        self.declare_parameter('angular_offset', ANGULAR_OFFSET)
        self.declare_parameter('debug', DEBUG)
        self.declare_parameter('disable_stuck_detection', False)
        
        # Get parameters
        self.model_path = self.get_parameter('model_path').get_parameter_value().string_value
        self.ai_rate = self.get_parameter('ai_rate').get_parameter_value().integer_value
        self.angular_offset = self.get_parameter('angular_offset').get_parameter_value().double_value
        self.debug = self.get_parameter('debug').get_parameter_value().bool_value
        self.disable_stuck_detection = self.get_parameter('disable_stuck_detection').get_parameter_value().bool_value
        
        # Initialize variables
        self.lane_follow_ready = 1
        self.drive_mode = 2  # Drive mode: 0~RC 1~Tele 2~AI 3~Joystick
        self.image_bridge = CvBridge()
        self.map_bridge = CvBridge()
        
        # State variables
        self.imu = None
        self.global_path = None
        self.yaw = None           # latest EKF yaw (rad, ENU CCW) from /ekf/imu/filtered
        self.roll = 0.0
        self.pitch = 0.0
        self.gps_error = None
        self.routed_map = None
        # _last_frame: fallback khi RTSP miss 1 frame ngắn
        # Không dùng làm cache inference — get_frame() luôn trả frame mới nhất
        self._last_frame: np.ndarray | None = None
        self.linear_x = 0.0

        # ----- Performance optimization -----
        # 1) Preload static maps — tránh đọc disk trong inference hot path
        self._static_maps = {}
        for _k, _f in [('straight', 'go_straight.jpg'), ('right', 'turn_right.jpg'), ('left', 'turn_left.jpg')]:
            _p = os.path.join(MAP_DIR, _f)
            _img = cv2.imread(_p, cv2.IMREAD_COLOR)
            if _img is not None:
                self._static_maps[_k] = _img
        # 2) Routed-map tensor cache — chỉ preprocess khi map thực sự thay đổi
        self._map_version        = 0    # tăng mỗi routed_map_callback
        self._map_version_cached = -1   # version đã được preprocess
        self._routed_map_tensor  = None # tensor float32 đã preprocess
        self._routed_map_msg     = None # raw ROS Image msg — decoded lazily in timer
        # 3) Pre-process static map tensors once at startup — O(1) lookup in timer_callback
        #    avoids crop + normalize + transpose every frame when crr_high_cmd >= 0
        self._static_map_tensors = {}
        for _k, _img in self._static_maps.items():
            _rm = _img[16:144, 16:144].astype(np.float32) / 255.0  # [80-64:80+64] = [16:144]
            _rm = (_rm - _MAP_MEAN_U8) * _MAP_STD_INV_U8  # ROS1-compat: dead map ≈ −2.1
            self._static_map_tensors[_k] = np.ascontiguousarray(
                np.expand_dims(np.transpose(_rm, [2, 0, 1]), 0), dtype=np.float32)
        self.angular_z = 0.0
        self.map_time = 0
        self.road_type = 0
        self.high_cmd = -1
        self.front_limit_speed = 1.0
        self.rear_limit_speed = -1.0
        # Guard 1: skip stuck detection until /motion_stt arrives (safety node online)
        self._motion_stt_received = False
        self._motion_stt_first_t  = None   # thời điểm nhận /motion_stt đầu tiên (monotonic)
        # Guard 2: skip stuck detection until LiDAR has reported front_limit > 0 at least once
        # Safety node starts up with front_limit=0 while LiDAR initializes (~2-5s)
        # → without this flag, stuck triggers immediately at every startup
        # Timeout 30s: nếu sau 30s vẫn front_limit=0 (standalone test, LiDAR không chạy)
        # → force _front_limit_ever_ok=True để stuck detection có thể hoạt động
        self._front_limit_ever_ok = False
        self._lidar_init_timeout  = 30.0   # s — sau đó force active dù front_limit=0
        self.contermet = 0
        self.offset = self.angular_offset
        
        # Flags
        self.high_cmd_tele = 0
        self.high_cmd_tele_flag = False
        self.map_flag = False
        self.offset_flag = False
        
        # Last message
        self.last_lane_following = LaneFollowing()
        
        # Control state variables
        self.is_stucked = False
        self.try_to_escape = False
        self.start_to_turn_left = False
        self.begin_limit_time = time.monotonic()
        self.begin_stuck_time = -1.0   # thời điểm bắt đầu stuck phase
        self.stuck_exit_time = -1.0      # thời điểm vừa thoát stuck (cooldown)
        self.begin_contermet = -1
        self.begin_contermet_escape = -1
        self.begin_contermet_left_turn = -1
        self._turn_slow_cooldown_until = 0.0   # unused — kept for clarity
        self.escape_start_time = -1.0  # thời điểm bắt đầu escape phase

        # FPS tracking — tách biệt 2 chỉ số: RTSP frame rate vs Inference throughput
        self._fps_window: list          = []   # inference: interval giữa các lần inference
        self._fps_window_size: int      = 10   # số mẫu lưu (~0.3s @ 30Hz)
        self._last_cb_t: float          = 0.0  # monotonic của lần inference trước
        self._rtsp_fps_window: list     = []   # RTSP: interval giữa các frame mới từ camera
        self._rtsp_fps_window_size: int = 30   # 30 mẫu (~1s @ 30fps)
        self._last_rtsp_t: float        = 0.0  # monotonic của frame RTSP trước

        # Control parameters
        self.move_back_distance = 15e-4  # km
        self.stuck_wait_time = 2  # seconds
        self.stuck_timeout = 5.0  # giây tối đa trong stuck phase trước khi force exit
        self.stuck_cooldown = 12.0  # giây cooldown sau khi thoát stuck — không vào stuck lại trong thời gian này
        self.escape_timeout = 10.0   # giây tối đa trong escape phase trước khi from exit
        self._stuck_attempt_count = 0        # số lần STUCK→ESCAPE liên tiếp thoát bằng timeout (thất bại)
        self._stuck_give_up_time = -1.0      # thời điểm bắt đầu giai đoạn tạm bỏ qua stuck detection
        self._stuck_give_up_duration = 30.0  # giây tạm bỏ qua stuck detection sau max attempts
        self.back_speed = -0.7
        self.back_angular = -0.08
        self.escape_speed = 1.5
        self.escape_angular = 0.03
        self.crr_offset = self.angular_offset
        self.crr_high_cmd = -1
        
        # V23-perf: QoS for ALL subscriptions — depth=1, BEST_EFFORT
        # Giống ROS1: chỉ giữ message mới nhất, drop message cũ.
        # Depth=10 mặc định của ROS2 buffer 10 messages → executor phải xử lý cả 10
        # mỗi khi wakeup → tốn CPU context switch.
        _sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # V23-perf: Single callback group — inference runs in daemon thread (not executor)
        # so we don't need separate groups. Executor only runs subscriber callbacks.
        # Removes overhead from MutuallyExclusive/Reentrant group lock management.
        self._sub_cb_group = ReentrantCallbackGroup()

        # --- Camera: Direct RTSP — blocking cap.read() ---
        # cap.read() là blocking call trong C++ (FFMPEG) → Python GIL hoàn toàn tự do
        # trong suốt ~33ms chờ frame. Loại bỏ CameraStream wrapper + _rtsp_reader polling
        # → không còn GIL contention 1000×/s.
        _rtsp_url = DIRECT_CAM['front']
        self.get_logger().info(f'Camera: direct RTSP {_rtsp_url}')
        self._rtsp_url = _rtsp_url
        # _cap_lock: bảo vệ _cap_ref dùng bởi destroy_node để unblock cap.read()
        self._cap_lock = threading.Lock()
        self._cap_ref  = None   # cv2.VideoCapture, set/clear trong _preprocess_worker
        self.create_subscription(
            DriveState, '/drive_state',
            self.drive_state_callback, _sub_qos,
            callback_group=self._sub_cb_group)
        self.create_subscription(
            Image, '/routed_map',
            self.routed_map_callback, 1,
            callback_group=self._sub_cb_group)
        self.create_subscription(
            MapStatus, '/map_status',
            self.status_callback, _sub_qos,
            callback_group=self._sub_cb_group)
        self.create_subscription(
            Odometry, '/odom',
            self.odom_callback, _sub_qos,
            callback_group=self._sub_cb_group)
        self.create_subscription(
            MotionStatus, '/motion_stt',
            self.motion_callback, _sub_qos,
            callback_group=self._sub_cb_group)
        self.create_subscription(
            RobotStatus, '/robot_status',
            self.robot_status_callback, _sub_qos,
            callback_group=self._sub_cb_group)
        self.create_subscription(
            Float32, '/robot_offset',
            self.robot_offset_callback, _sub_qos,
            callback_group=self._sub_cb_group)
        self.create_subscription(
            Int32, '/high_cmd_tele',
            self.high_cmd_tele_callback, _sub_qos,
            callback_group=self._sub_cb_group)
        # V23-perf: /ekf/imu/filtered subscription REMOVED
        # ROS1 does NOT subscribe to IMU. Dead-reckoning rotation is DISABLED
        # (see comment in timer_callback). Subscription was ~50 callbacks/sec wasted
        # + quaternion math mỗi callback = ~3-5% CPU overhead vô ích.
        
        # Create publisher
        self.pub_lane_follow_cmd = self.create_publisher(
            LaneFollowing, '/lane_follow_cmd', 10)

        # Shared camera frame — allows downstream ROS nodes (e.g. LKA) to reuse
        # the HEVC decode instead of opening a second RTSP connection.
        # BEST_EFFORT + depth=1 keeps latency low and drops stale frames.
        _cam_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub_shared_frame = self.create_publisher(
            Image, '/ai/camera/front/bgr', _cam_qos)
        
        # V23-perf: Pin AI process to dedicated CPU cores (4-5 on Xavier NX)
        # Ensures AI doesn't compete with embedded nodes (cores 0-3)
        # Works regardless of launch method (standalone or combined launch)
        try:
            from behaviour_cloning_ros2.resource_manager import apply_ai_affinity
            apply_ai_affinity(ros_logger=self.get_logger())
        except Exception as _e:
            self.get_logger().warn(f'CPU affinity failed (non-fatal): {_e}')

        # Initialize ONNX Runtime session
        self._init_onnx_session()

        # ── Unified preprocess + inference pipeline (V20.1 — 2-thread) ─────────
        # V20: 3 threads: _reader → Queue → _preprocess_worker → _pp_event → _inference_loop
        # V20.1: 2 threads: _reader → Queue → _worker (preprocess + inference, same thread)
        #
        # Root cause of FPS drop under embedded load:
        #   _pp_event.set() wakes _inference_loop, but under heavy CPU from 22+ embedded
        #   nodes, OS thread scheduling delay = 40-80ms → Inf_FPS drops 25Hz → 9-13Hz.
        #   Actual inference time (Inf: ~21ms) is unchanged → bottleneck is scheduling.
        # Fix: Call timer_callback() directly inside _preprocess_worker after preprocessing.
        #   Zero inter-thread latency — same thread that decoded frame does inference.
        self._pp_lock         = threading.Lock()
        self._pp_result       = None   # (image_f32[1×3×256×256], frame_ts)
        self._pp_event        = threading.Event()   # kept for destroy_node unblock
        self._reader_stop_ev  = threading.Event()   # current _reader stop signal (for destroy_node)
        self._preproc_running = True
        self._inf_running     = True
        self._pp_thread       = threading.Thread(
            target=self._preprocess_worker, daemon=True, name='ai_worker')
        self._pp_thread.start()
        # _inf_thread removed — inference runs directly in _pp_thread (no scheduling gap)
        
        self.get_logger().info(f'AI Model Test BGR Node initialized')
        self.get_logger().info(f'Model path: {self.model_path}')
        self.get_logger().info(f'AI Rate: {self.ai_rate} Hz')
    
    def _check_trt_available(self):
        """Check if TensorRT shared library is actually loadable (not just reported by ORT)."""
        try:
            import ctypes
            # TRT 8.x — used on Jetson JetPack 5.x
            for lib in ('libnvinfer.so.8', 'libnvinfer.so.10', 'libnvinfer.so'):
                try:
                    ctypes.CDLL(lib)
                    return True
                except OSError:
                    continue
            return False
        except Exception:
            return False

    def _init_onnx_session(self):
        """Initialize ONNX Runtime inference session with graceful TRT fallback."""
        import os
        # TRT cache path: persistent (mounted volume) so engine survives container restart
        # /bulldog01_ros2_ws/src is bind-mounted from host → cache persists
        trt_cache_path = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            'trt_cache'
        )   # → /bulldog01_ros2_ws/src/behaviour_cloning_ros2/trt_cache/
        os.makedirs(trt_cache_path, exist_ok=True)

        # Check if TensorRT library is actually available before trying to use it
        trt_reported = 'TensorrtExecutionProvider' in ort.get_available_providers()
        trt_loadable = self._check_trt_available() if trt_reported else False

        # CUDA provider options: CUDA Graph (2.5× speedup) + EXHAUSTIVE cuDNN algorithm
        # EXHAUSTIVE: tìm thuật toán cuDNN tốt nhất trong warm-up rồi replay (không re-search per-frame)
        # Kết quả: ~21ms/frame so với DEFAULT ~28ms/frame
        _cuda_opts = {
            'device_id': 0,
            'arena_extend_strategy': 'kNextPowerOfTwo',
            'cudnn_conv_algo_search': 'EXHAUSTIVE',   # best algo, cached in CUDA graph
            'cudnn_conv_use_max_workspace': '1',      # allow full workspace for EXHAUSTIVE
            'do_copy_in_default_stream': '1',         # async host→device copy
            'enable_cuda_graph': '1',                 # capture & replay CUDA graph (~2.5× faster)
        }

        if trt_loadable:
            # ── Match ROS1 exactly ──────────────────────────────────────────
            # ROS1 config: TRT FP16 + plain CUDA fallback (no CUDA Graph)
            # No trt_builder_optimization_level (ROS1 doesn't set it)
            ort_option = {
                'device_id': 0,
                'trt_max_workspace_size': 3221225472,   # 3 GB
                'trt_engine_cache_enable': True,
                'trt_engine_cache_path': trt_cache_path,
                'trt_fp16_enable': True,
            }
            # ROS1: plain CUDAExecutionProvider fallback (no CUDA Graph)
            # CUDA Graph on fallback can conflict with TRT engine context
            providers = [
                ('TensorrtExecutionProvider', ort_option),
                'CUDAExecutionProvider',
                'CPUExecutionProvider',
            ]
            self._trt_active = True
            self.get_logger().info(
                f'TensorRT FP16 available — matching ROS1 config exactly. '
                f'Cache: {trt_cache_path} . '
                'First run may take 5-10min to build TRT engine (cached after).')
        elif 'CUDAExecutionProvider' in ort.get_available_providers():
            self._trt_active = False
            providers = [('CUDAExecutionProvider', _cuda_opts), 'CPUExecutionProvider']
            self.get_logger().info(
                'Using CUDAExecutionProvider with CUDA Graph + EXHAUSTIVE cuDNN algo search.'
                ' (Install TensorRT for additional 2–3× speedup)')
        else:
            self._trt_active = False
            providers = ['CPUExecutionProvider']
            self.get_logger().warn('No GPU provider available — running on CPU only!')

        # Always pass explicit SessionOptions to avoid ORT version quirks
        sess_opts = ort.SessionOptions()
        sess_opts.log_severity_level = 3          # suppress verbose ORT logs
        sess_opts.intra_op_num_threads = 1        # GPU inference doesn't need CPU thread pool
        sess_opts.inter_op_num_threads = 1        # reduces competition with base system
        sess_opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL

        try:
            self.ort_session = ort.InferenceSession(
                self.model_path, sess_opts, providers=providers)
        except Exception as e:
            # Last resort: try CUDA only, then CPU only
            self.get_logger().error(f'ONNX session init failed with {providers}: {e}')
            fallback = ['CUDAExecutionProvider', 'CPUExecutionProvider'] \
                if 'CUDAExecutionProvider' in ort.get_available_providers() \
                else ['CPUExecutionProvider']
            self.get_logger().warn(f'Retrying with {fallback}')
            sess_opts2 = ort.SessionOptions()
            sess_opts2.log_severity_level = 3
            self.ort_session = ort.InferenceSession(
                self.model_path, sess_opts2, providers=fallback)

        self.get_logger().info('---' * 5)
        self.get_logger().info('Active providers:')
        for p in self.ort_session.get_providers():
            self.get_logger().info(f'  {p}')
        self.get_logger().info(f'Inputs: {[(i.name, i.shape) for i in self.ort_session.get_inputs()]}')
        self.get_logger().info('---' * 5)

        # Get input names
        self.input_name = self.ort_session.get_inputs()[0].name
        self.route_name = self.ort_session.get_inputs()[1].name

        # ── IOBinding: pre-allocate persistent GPU buffers ───────────────────
        # Required for CUDA graph (same GPU memory addr every call).
        # update_inplace() copies CPU→GPU into existing buffer (no realloc).
        self._iobinding_ready = False
        try:
            self._in0_ortval = ort.OrtValue.ortvalue_from_numpy(
                np.zeros((1, 3, 256, 256), dtype=np.float32), 'cuda', 0)
            self._in1_ortval = ort.OrtValue.ortvalue_from_numpy(
                np.zeros((1, 3, 128, 128), dtype=np.float32), 'cuda', 0)
            self._io_binding = self.ort_session.io_binding()
            self._io_binding.bind_ortvalue_input(self.input_name, self._in0_ortval)
            self._io_binding.bind_ortvalue_input(self.route_name, self._in1_ortval)
            # Pre-allocate CPU output buffers — zero-alloc per inference (no copy_outputs_to_cpu)
            # Shape determined from model metadata at runtime (always batch=1)
            self._out_ortvals = []
            for _out in self.ort_session.get_outputs():
                _shape = tuple(int(d) if (isinstance(d, int) and d > 0) else 1
                               for d in _out.shape)
                _oval = ort.OrtValue.ortvalue_from_numpy(
                    np.zeros(_shape, dtype=np.float32))          # CPU by default
                self._io_binding.bind_ortvalue_output(_out.name, _oval)
                self._out_ortvals.append(_oval)
            self._iobinding_ready = True
            self.get_logger().info(
                f'IOBinding: GPU inputs + pre-alloc CPU outputs ({len(self._out_ortvals)} tensors)')
        except Exception as _e:
            self.get_logger().warn(f'IOBinding init failed (fallback to session.run): {_e}')

        # CUDA warm-up + CUDA Graph capture (6 passes: first 2-3 capture graph, rest replay)
        try:
            _w0 = np.zeros((1, 3, 256, 256), dtype=np.float32)
            _w1 = np.zeros((1, 3, 128, 128), dtype=np.float32)
            t0 = time.time()
            if self._iobinding_ready:
                for _ in range(6):
                    self._in0_ortval.update_inplace(_w0)
                    self._in1_ortval.update_inplace(_w1)
                    self.ort_session.run_with_iobinding(self._io_binding)
                _warmup_label = 'TRT FP16 + IOBinding' if getattr(self, '_trt_active', False) else 'CUDA Graph + IOBinding'
                self.get_logger().info(
                    f'{_warmup_label} warm-up done ({time.time()-t0:.2f}s, 6 passes)')
            else:
                for _ in range(3):
                    self.ort_session.run(None, {self.input_name: _w0, self.route_name: _w1})
                self.get_logger().info(f'CUDA warm-up done ({time.time()-t0:.2f}s, 3 passes)')
        except Exception as e:
            self.get_logger().warn(f'CUDA warm-up failed (non-fatal): {e}')

        # Set model name for LaneFollowing message
        model_file = os.path.basename(self.model_path)
        if 'bc' in model_file:
            self.model_name = 'bc'
        else:
            self.model_name = model_file[:-21] if len(model_file) > 21 else model_file
    
    # ============== Preprocessing Worker Thread ==============
    def _preprocess_worker(self):
        """Queue-watchdog architecture: cap.read() trong thread riêng, _preprocess_worker
        dùng queue.get(timeout) để detect stream chết sau 6s từ Python — không phụ thuộc
        vào OpenCV/FFMPEG interrupt_callback (hardcode 30s, không override được).

        V23-gpu: Preprocessing chuyển hoàn toàn sang GPU bằng PyCUDA fused kernel.
        Một kernel CUDA duy nhất thực hiện: resize + normalize + HWC→CHW transpose.
        CPU chỉ còn memcpy host→device (~0.3ms) + kernel launch.
        Kết quả: ~2.5ms/frame thay vì ~11ms/frame trên CPU.

        Pipeline:
          _reader (daemon)           : cap.read() [GIL-free ~33ms] → queue.put()
          _preprocess_worker (daemon): queue.get(timeout=6) → GPU preprocess → inference
        """
        import queue as _queue

        _RECONNECT    = 1.0    # giây chờ trước khi reconnect
        _READ_TIMEOUT = 6.0    # giây Python-level timeout → reconnect (không phụ thuộc FFMPEG)

        # V23-gpu: Initialize GPU preprocessor (PyCUDA context for this thread)
        _gpu_pp = None
        if _GPU_PP_AVAILABLE:
            try:
                _gpu_pp = GpuPreprocessor(
                    h_in=360, w_in=640,   # camera HEVC 640×360
                    h_out=256, w_out=256,
                    mean_bgr=(_IMG_MEAN_U8[0], _IMG_MEAN_U8[1], _IMG_MEAN_U8[2]),
                    inv_std_bgr=(_IMG_STD_INV_U8[0], _IMG_STD_INV_U8[1], _IMG_STD_INV_U8[2]),
                )
                self.get_logger().info('[GPU-PP] GPU preprocessing initialized (PyCUDA fused kernel)')
            except Exception as _e:
                self.get_logger().warn(f'[GPU-PP] GPU init failed, falling back to CPU: {_e}')
                _gpu_pp = None

        if _gpu_pp is None:
            self.get_logger().info('[GPU-PP] Using CPU preprocessing (fallback)')

        # CPU fallback buffers (only used if GPU not available)
        _resize_buf = np.empty((256, 256, 3), dtype=np.uint8)
        _f32_buf    = np.empty((256, 256, 3), dtype=np.float32)
        _out_bufs   = [np.empty((1, 3, 256, 256), dtype=np.float32),
                       np.empty((1, 3, 256, 256), dtype=np.float32)]
        _out_idx    = 0

        def _reader_fn(cap: cv2.VideoCapture,
                       frame_q: _queue.Queue,
                       stop_ev: threading.Event) -> None:
            """Inner daemon: cap.read() → queue. Có thể block tới 30s trong C++ khi
            stream drop, nhưng điều đó không ảnh hưởng _preprocess_worker vì dùng queue."""
            while not stop_ev.is_set():
                ret, frm = cap.read()   # GIL-free ~33ms khi stream OK
                if not ret:
                    break               # báo EOF/error → _preprocess_worker sẽ timeout
                # Giữ frame mới nhất: drop frame cũ nếu queue đầy
                if frame_q.full():
                    try:
                        frame_q.get_nowait()
                    except _queue.Empty:
                        pass
                try:
                    frame_q.put_nowait(frm)
                except _queue.Full:
                    pass

        while self._preproc_running:
            # --- Mở kết nối RTSP ---
            # Props phải set TRƯỚC open() để có hiệu lực
            cap = cv2.VideoCapture()
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            cap.set(cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 5000)
            cap.set(cv2.CAP_PROP_READ_TIMEOUT_MSEC, 5000)
            # Request hardware acceleration (NVDEC) — falls back to software if unavailable
            cap.set(cv2.CAP_PROP_HW_ACCELERATION, cv2.VIDEO_ACCELERATION_ANY)
            cap.open(self._rtsp_url, cv2.CAP_FFMPEG)
            with self._cap_lock:
                self._cap_ref = cap

            if not cap.isOpened():
                self.get_logger().warn(
                    f'[RTSP] Cannot open {self._rtsp_url} — retry in {_RECONNECT}s',
                    throttle_duration_sec=10.0)
                cap.release()
                with self._cap_lock:
                    self._cap_ref = None
                time.sleep(_RECONNECT)
                continue

            self.get_logger().info('[RTSP] Camera connected, reading frames')

            # Start reader daemon cho cap này
            _frame_q  = _queue.Queue(maxsize=2)
            _stop_ev  = threading.Event()
            self._reader_stop_ev = _stop_ev   # expose for destroy_node safe release
            _reader   = threading.Thread(
                target=_reader_fn,
                args=(cap, _frame_q, _stop_ev),
                daemon=True,
                name='rtsp_reader'
            )
            _reader.start()

            while self._preproc_running:
                try:
                    frame = _frame_q.get(timeout=_READ_TIMEOUT)   # Python-level 6s timeout
                except _queue.Empty:
                    # 6s không có frame → stream chết, reconnect ngay
                    self.get_logger().warn('[RTSP] Read timeout (6s) — reconnecting')
                    break

                now = time.monotonic()

                # Đo RTSP FPS độc lập với inference
                if self._last_rtsp_t > 0.0:
                    _dt = now - self._last_rtsp_t
                    if 0.005 < _dt < 2.0:
                        self._rtsp_fps_window.append(_dt)
                        if len(self._rtsp_fps_window) > self._rtsp_fps_window_size:
                            self._rtsp_fps_window.pop(0)
                self._last_rtsp_t = now

                # Fan-out raw frame to other nodes (LKA) before JPEG softening,
                # so EgoLanesLite sees the same pixels it would from a direct cap.
                # Published on the preprocess thread — off the ROS timer path.
                try:
                    _img_msg = self.image_bridge.cv2_to_imgmsg(frame, 'bgr8')
                    _img_msg.header.stamp = self.get_clock().now().to_msg()
                    _img_msg.header.frame_id = 'front_camera'
                    self.pub_shared_frame.publish(_img_msg)
                except Exception as _pub_e:
                    self.get_logger().warn(
                        f'[SharedCam] publish failed: {_pub_e}',
                        throttle_duration_sec=5.0)

                # ROS1-compat: JPEG Q95 encode/decode to match gscam training pipeline.
                # ROS1 camera: gscam nvjpegenc Q95 → CompressedImage → imdecode.
                # JPEG Q95 softens high-frequency edges → model trained with this smoothing.
                # Without this, model sees sharper image → detects turns from further away.
                _, _jpeg_buf = cv2.imencode('.jpg', frame,
                                            [cv2.IMWRITE_JPEG_QUALITY, 95])
                frame = cv2.imdecode(_jpeg_buf, cv2.IMREAD_COLOR)

                # V23-gpu: Preprocessing — GPU (primary) or CPU (fallback)
                if _gpu_pp is not None:
                    # GPU: single fused CUDA kernel (resize+normalize+transpose)
                    # Returns pinned host memory — zero-alloc, ~2.5ms total
                    _pp_out = _gpu_pp.preprocess(frame)
                else:
                    # CPU fallback: ~11ms on Xavier NX
                    cv2.resize(frame, (256, 256), dst=_resize_buf)
                    np.subtract(_resize_buf, _IMG_MEAN_U8,    out=_f32_buf, casting='unsafe')
                    np.multiply(_f32_buf,    _IMG_STD_INV_U8, out=_f32_buf)
                    _out_bufs[_out_idx][0] = np.moveaxis(_f32_buf, 2, 0)
                    _pp_out = _out_bufs[_out_idx]
                    _out_idx = 1 - _out_idx

                with self._pp_lock:
                    self._pp_result = (_pp_out, now)
                # V20.1: Direct call — eliminates _pp_event.set() → thread wakeup latency
                # (was 40-80ms under embedded CPU load, caused Inf_FPS 25Hz → 9-13Hz)
                if self._inf_running:
                    try:
                        self.timer_callback()
                    except Exception as _inf_e:
                        self.get_logger().error(
                            f'Inference error: {_inf_e}', throttle_duration_sec=2.0)

            # --- Ngắt kết nối an toàn — Reaper pattern (fix V20.2) ---
            # Vấn đề căn bản: KHÔNG BAO GIỜ gọi cap.release() khi cap.read() đang
            # block trong C++ ở thread khác → SIGSEGV (OpenCV internal state corrupt).
            #
            # join(2s) rồi release() KHÔNG đủ vì:
            #   queue.get(6s) timeout → ngay lúc này _reader vẫn đang block cap.read()
            #   trong C++ (stream còn live, FFMPEG chưa nhả GIL) → join(2s) timeout
            #   → cap.release() concurrent với cap.read() → SIGSEGV.
            #
            # Reaper pattern:
            #   1. _stop_ev.set() → _reader_fn sẽ thoát sau khi cap.read() trả về
            #   2. Spawn daemon "reaper" thread: join reader (tối đa 35s) → release cap
            #   3. Main loop reconnect ngay lập tức (không đợi reader cũ thoát)
            #   → cap.release() luôn được gọi TRONG CÙNG THREAD với sau khi reader thoát
            #   → zero race condition
            _stop_ev.set()
            with self._cap_lock:
                self._cap_ref = None   # hide from destroy_node (reaper xử lý)

            _dead_reader = _reader
            _dead_cap    = cap

            def _reaper(_r=_dead_reader, _c=_dead_cap):
                """Chờ reader thoát hoàn toàn rồi release cap — không race."""
                _r.join(timeout=35.0)   # max = FFMPEG 30s interrupt + buffer
                _c.release()

            threading.Thread(target=_reaper, daemon=True, name='cap_reaper').start()

            if self._preproc_running:
                self.get_logger().warn(f'[RTSP] Disconnected — retry in {_RECONNECT}s')
                time.sleep(_RECONNECT)

    # ============== Callback Functions ==============
    def drive_state_callback(self, msg):
        try:
            self.drive_mode = msg.drive_mode_state
        except Exception as e:
            self.get_logger().error(f"Drive state callback error: {e}")
    
    def odom_callback(self, msg):
        self.linear_x = msg.twist.twist.linear.x
        self.angular_z = msg.twist.twist.angular.z
    
    def motion_callback(self, msg):
        self.front_limit_speed = msg.threshold_linear_above
        self.rear_limit_speed = msg.threshold_linear_below
        if not self._motion_stt_received:
            self.get_logger().info(
                f'[SAFETY] /motion_stt received — waiting for LiDAR init '
                f'(front_limit={self.front_limit_speed:.2f})')
            self._motion_stt_received = True
            self._motion_stt_first_t  = time.monotonic()
        # Latch khi LiDAR báo rõ ràng không có vật cản (️> 0.5) lần đầu tiên
        # Chỉ sau đó stuck detection mới có hiệu lực
        if not self._front_limit_ever_ok and self.front_limit_speed > 0.5:
            self.get_logger().info(
                f'[SAFETY] LiDAR initialized — stuck detection now ACTIVE '
                f'(front_limit={self.front_limit_speed:.2f})')
            self._front_limit_ever_ok = True
    
    def robot_status_callback(self, msg):
        self.contermet = msg.contermet_all
    
    def robot_offset_callback(self, msg):
        self.offset = msg.data
        self.offset_flag = True
    
    def high_cmd_tele_callback(self, msg):
        self.high_cmd_tele = msg.data
        self.high_cmd_tele_flag = True
    
    def gps_error_callback(self, msg):
        try:
            gps_error = (msg.position_covariance[0] + msg.position_covariance[4]) * 0.5
            self.gps_error = gps_error
        except Exception as e:
            self.get_logger().error(f"GPS error callback error: {e}")
    
    def routed_map_callback(self, msg):
        """Lightweight: store raw ROS Image message, lazy-decode in timer_callback.

        Avoids np.frombuffer + cv2.cvtColor on the executor thread, which caused
        ~3-5ms spikes that blocked the inference timer slot.
        """
        try:
            self._routed_map_msg = msg          # store ref; timer decodes lazily
            self.map_flag = True
            self.map_time = time.monotonic()
            self._map_version += 1              # invalidate decode cache
        except Exception as e:
            self.get_logger().error(f"Routed map callback error: {e}")
    
    def status_callback(self, msg):
        try:
            self.road_type = msg.service
            self.road_width = msg.width_of_path
            self.high_cmd = msg.high_cmd
        except Exception as e:
            self.get_logger().error(f"Status callback error: {e}")
    
    def imu_callback(self, msg):
        try:
            roll, pitch, yaw = self.euler_from_quaternion(
                msg.orientation.x,
                msg.orientation.y,
                msg.orientation.z,
                msg.orientation.w
            )
            self.roll = np.float32(roll)
            self.pitch = np.float32(pitch)
            self.yaw = np.float32(yaw)
        except Exception as e:
            self.get_logger().error(f"IMU callback error: {e}")
    
    def euler_from_quaternion(self, x, y, z, w):
        """Convert quaternion to euler angles"""
        t0 = +2.0 * (w * x + y * z)
        t1 = +1.0 - 2.0 * (x * x + y * y)
        roll_x = np.arctan2(t0, t1)
        
        t2 = +2.0 * (w * y - z * x)
        t2 = +1.0 if t2 > +1.0 else t2
        t2 = -1.0 if t2 < -1.0 else t2
        pitch_y = np.arcsin(t2)
        
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        yaw_z = np.arctan2(t3, t4)
        
        return roll_x, pitch_y, yaw_z
    
    @staticmethod
    def finetune(angular_velocity, linear_velocity, ratio):
        """Finetune velocity based on angular velocity magnitude"""
        if ratio > 1.5:
            ratio = 1.5
        if abs(angular_velocity) > 0.04 and abs(angular_velocity) <= 0.10:
            angular_velocity = angular_velocity * (ratio * 0.8)
        elif abs(angular_velocity) > 0.10 and abs(angular_velocity) <= 0.20:
            angular_velocity = angular_velocity * (ratio * 0.85)
        elif abs(angular_velocity) > 0.20 and abs(angular_velocity) <= 0.30:
            angular_velocity = angular_velocity * (ratio * 0.9)
        elif abs(angular_velocity) > 0.30 and abs(angular_velocity) <= 0.40:
            angular_velocity = angular_velocity * (ratio * 0.95)
        elif abs(angular_velocity) > 0.40:
            angular_velocity = angular_velocity * ratio
        
        linear_velocity = linear_velocity * ratio
        return linear_velocity, angular_velocity
    
    # V23-perf: _inference_loop REMOVED — dead code since V20.1
    # Inference runs directly in _preprocess_worker thread (timer_callback() called inline)
    # No separate inference thread = no scheduling latency = no extra GIL contention

    # ============== Main Inference Callback ==============
    def timer_callback(self):
        """Main control loop"""
        lane_follow_msg = LaneFollowing()
        lane_follow_msg.model_name = self.model_name
        
        # Stop AI if in Joystick mode (3)
        if self.drive_mode == 3:
            self.get_logger().info("In Teleop mode", throttle_duration_sec=2.0)
            if not self.debug:
                return
        
        # ── Get preprocessed frame from background thread ──────────────────
        # _preprocess_worker decodes RTSP + resize + normalize in parallel with GPU.
        with self._pp_lock:
            pp = self._pp_result
        now = time.monotonic()
        if self.debug:
            pp = (np.random.rand(1, 3, 256, 256).astype(np.float32), now)
        elif pp is None:
            self.get_logger().warn('Preprocess thread: no frame yet', throttle_duration_sec=2.0)
            return

        image_f32, frame_ts = pp

        # Staleness guard — skip inference if frame too old (RTSP hung)
        if not self.debug and (now - frame_ts) > FRAME_MAX_AGE:
            self.get_logger().warn(
                f'Stale frame {now - frame_ts:.2f}s > {FRAME_MAX_AGE}s — skip inference',
                throttle_duration_sec=2.0)
            return

        # Diagnostic throttled 10s (was 5s — reduce logger overhead)
        self.get_logger().info(
            f'[DIAG] cam=OK age={now - frame_ts:.3f}s '
            f'front_limit={self.front_limit_speed:.2f} '
            f'stuck={self.is_stucked} '
            f'map={"OK" if self.map_flag else "NO"}',
            throttle_duration_sec=10.0)

        # Get routed map — lazy-decode raw ROS Image message here (off executor hot path)
        _map_msg = self._routed_map_msg
        if _map_msg is not None and self._map_version != self._map_version_cached:
            # Decode only when version changed (saves cpu when map is static)
            # BUG FIX: was `_map_version_cached - 1` → always decoded every 30Hz callback
            try:
                enc = _map_msg.encoding
                if enc in ('8UC3', 'bgr8'):
                    self.routed_map = np.frombuffer(_map_msg.data, dtype=np.uint8).reshape(
                        _map_msg.height, _map_msg.width, 3)
                elif enc == '8UC1':
                    self.routed_map = np.frombuffer(_map_msg.data, dtype=np.uint8).reshape(
                        _map_msg.height, _map_msg.width)
                elif enc == '8UC4':
                    _raw = np.frombuffer(_map_msg.data, dtype=np.uint8).reshape(
                        _map_msg.height, _map_msg.width, 4)
                    self.routed_map = cv2.cvtColor(_raw, cv2.COLOR_RGBA2BGR)
                elif enc == 'rgb8':
                    _raw = np.frombuffer(_map_msg.data, dtype=np.uint8).reshape(
                        _map_msg.height, _map_msg.width, 3)
                    self.routed_map = cv2.cvtColor(_raw, cv2.COLOR_RGB2BGR)
            except Exception as _e:
                self.get_logger().error(f'Map decode error: {_e}', throttle_duration_sec=5.0)

        routed_map = self.routed_map

        # ── IMU dead-reckoning heading correction — DISABLED ──────────────────
        # ROS1 does NOT apply any dead-reckoning rotation to routed_map.
        # The routed_map_publisher already rotates the map to robot heading at
        # publish time (30Hz). Additional warpAffine here caused instability:
        #   - EKF yaw jumps (GPS correction) → sudden large delta_yaw
        #     → map over-rotated → AI outputs sharp turn → robot swerves
        #   - Race between routed_map_callback and imu_callback timestamps
        #     → double correction possible
        # With map publisher at 30Hz (same as ROS1), heading lag is only ~33ms
        # → no correction needed. Matches ROS1 exactly.

        if self.debug:
            routed_map = np.random.randint(255, size=(160, 160, 3), dtype=np.uint8)
        
        # Handle missing map — dùng self.routed_map (luôn là bản mới nhất)
        if self.routed_map is None:
            if not self.debug:
                if (time.monotonic() - self.map_time) > 2:
                    routed_map = self._static_maps.get('straight')
                    if routed_map is None:
                        return
                    self.get_logger().info("Using default map!", throttle_duration_sec=5.0)
                else:
                    return
            else:
                routed_map = self._static_maps.get('straight')
        
        # Handle high command teleop
        if self.high_cmd_tele_flag:
            self.crr_high_cmd = self.high_cmd_tele
            self.get_logger().info(f"Current high_cmd value = {self.crr_high_cmd}")
        
        # Load appropriate map based on high command
        if self.crr_high_cmd == 0:
            routed_map = self._static_maps.get('straight', routed_map)
            self.get_logger().info("Using straight map!", throttle_duration_sec=5.0)
        elif self.crr_high_cmd == 1:
            routed_map = self._static_maps.get('right', routed_map)
            self.get_logger().info("Using right map!", throttle_duration_sec=5.0)
        elif self.crr_high_cmd == 2:
            routed_map = self._static_maps.get('left', routed_map)
            self.get_logger().info("Using left map!", throttle_duration_sec=5.0)
        elif self.crr_high_cmd == 3:
            routed_map = self._static_maps.get('left', routed_map)
            self.get_logger().info("Using U-turn map!", throttle_duration_sec=5.0)
        
        # Check if robot is stuck
        if self.disable_stuck_detection:
            # Stuck detection bypass: reset state so AI inference always runs
            self.is_stucked = False
            self.begin_limit_time = time.monotonic()
        elif not self._motion_stt_received:
            # Safety node (/motion_stt) not yet online — skip stuck detection entirely
            self.begin_limit_time = time.monotonic()
        elif not self._front_limit_ever_ok:
            # LiDAR not yet initialized (front_limit never > 0.5) — skip stuck detection
            # Prevents false backward loop during the ~2-5s LiDAR init period at startup
            self.begin_limit_time = time.monotonic()
            _lidar_wait = (time.monotonic() - self._motion_stt_first_t) \
                          if self._motion_stt_first_t is not None else 0.0
            if _lidar_wait > self._lidar_init_timeout:
                # Timeout: LiDAR chưa khởi động sau 30s → có thể chạy standalone
                # → force stuck detection active, safety node vẫn giới hạn velocity
                self.get_logger().warn(
                    f'[SAFETY] LiDAR init timeout ({_lidar_wait:.0f}s) '
                    f'front_limit={self.front_limit_speed:.2f} '
                    f'— force stuck detection ACTIVE '
                    f'(LiDAR offline or standalone mode)')
                self._front_limit_ever_ok = True
            else:
                self.get_logger().info(
                    f'[SAFETY] Waiting for LiDAR init '
                    f'(front_limit=0, {_lidar_wait:.0f}s/{self._lidar_init_timeout:.0f}s)...',
                    throttle_duration_sec=3.0)
        elif self.front_limit_speed == 0.0 and not self.debug:
            # front_limit=0.0: LiDAR có NO scan data (offline, chưa init, mất kết nối)
            # Khác với front_limit=0.2 (có vật cản thật). Safety node luôn gửi 0.0
            # khi LiDAR chưa có scan. KHÔNG trigger stuck — không có sensor data.
            if not self.is_stucked and not self.try_to_escape:
                self.begin_limit_time = time.monotonic()   # reset để không tích lũy
            self.get_logger().info(
                'front_limit=0.0 — LiDAR no scan data (offline?), skip stuck detection',
                throttle_duration_sec=60.0)
        elif 0.0 < self.front_limit_speed <= 0.5 and not self.debug:
            # front_limit > 0 và <= 0.5: LiDAR CÓ data, phát hiện vật cản gần
            if not self.is_stucked:
                # Give-up inhibit: suspended after too many consecutive failed attempts
                _give_up_active = (self._stuck_give_up_time > 0 and
                                   time.monotonic() - self._stuck_give_up_time < self._stuck_give_up_duration)
                if _give_up_active:
                    _give_up_remain = self._stuck_give_up_duration - (time.monotonic() - self._stuck_give_up_time)
                    self.get_logger().warn(
                        f'[STUCK] give-up inhibit active — {_give_up_remain:.0f}s remain (robot may be blocked)',
                        throttle_duration_sec=5.0)
                    self.begin_limit_time = time.monotonic()
                    # Không vào stuck — tiếp tục chạy AI bình thường (safety node sẽ giới hạn velocity)
                else:
                    in_cooldown = self.try_to_escape or (self.stuck_exit_time > 0 and
                                   time.monotonic() - self.stuck_exit_time < self.stuck_cooldown)
                    if in_cooldown:
                        if self.try_to_escape:
                            self.get_logger().warn(
                                '[STUCK] front_limit low but in ESCAPE phase — inhibited',
                                throttle_duration_sec=3.0)
                        else:
                            cooldown_remain = self.stuck_cooldown - (time.monotonic() - self.stuck_exit_time)
                            self.get_logger().warn(
                                f'[STUCK] front_limit low but in cooldown — {cooldown_remain:.1f}s remain',
                                throttle_duration_sec=2.0)
                        self.begin_limit_time = time.monotonic()  # reset timer so không tích lũy
                    elif time.monotonic() - self.begin_limit_time > self.stuck_wait_time:
                        self.is_stucked = True
                        self.begin_stuck_time = time.monotonic()
                        self.begin_contermet = -1
                        self.get_logger().warn(
                            f'[STUCK] front_limit={self.front_limit_speed:.3f} for '
                            f'{self.stuck_wait_time}s → backward recovery start')
                    else:
                        self.get_logger().warn(
                            f'[STUCK_WARN] front_limit={self.front_limit_speed:.3f} '
                            f'({time.monotonic() - self.begin_limit_time:.1f}s / {self.stuck_wait_time}s)',
                            throttle_duration_sec=2.0)
        else:
            self.begin_limit_time = time.monotonic()

        # Move back when stuck
        if self.is_stucked and self.front_limit_speed < 1.5:
            if self.begin_contermet == -1:
                self.begin_contermet = self.contermet

            travel_distance = self.contermet - self.begin_contermet

            # Force-exit stuck nếu: lidar đã clear HOẶC đã đợi quá stuck_timeout
            stuck_duration = time.monotonic() - self.begin_stuck_time if self.begin_stuck_time > 0 else 0
            lidar_cleared = self.front_limit_speed >= 1.5
            timed_out = stuck_duration > self.stuck_timeout

            if lidar_cleared or timed_out:
                reason = 'lidar_cleared' if lidar_cleared else f'timeout {stuck_duration:.1f}s'
                cooldown_s = 3.0 if lidar_cleared else self.stuck_cooldown
                if lidar_cleared:
                    self._stuck_attempt_count = 0  # LiDAR cleared → không tính là thất bại
                else:
                    self._stuck_attempt_count += 1  # timeout → ghi nhận thất bại
                self.get_logger().warn(
                    f'[STUCK] Exit stuck phase ({reason}) — cooldown {cooldown_s:.0f}s — attempt #{self._stuck_attempt_count}')
                self.try_to_escape = True
                self.begin_contermet_escape = self.contermet
                self.is_stucked = False
                self.begin_contermet = -1
                self.begin_stuck_time = -1.0
                self.stuck_exit_time = time.monotonic()
                self.stuck_cooldown = cooldown_s
                self.begin_limit_time = time.monotonic()
            elif travel_distance < self.move_back_distance:
                lane_follow_msg.lane_follow_ready = 1
                lane_follow_msg.enable_lane_follow = 1
                lane_follow_msg.lane_follow_vel.linear.x = self.back_speed * max(
                    (self.move_back_distance - travel_distance) / self.move_back_distance, 0.3)
                lane_follow_msg.lane_follow_vel.angular.z = self.back_angular
                lane_follow_msg.header.stamp = self.get_clock().now().to_msg()
                self.pub_lane_follow_cmd.publish(lane_follow_msg)
                self.get_logger().info(
                    f'[STUCK] Backward lv={lane_follow_msg.lane_follow_vel.linear.x:.2f} '
                    f'dist={travel_distance*1000:.1f}mm/{self.move_back_distance*1000:.1f}mm '
                    f'elapsed={stuck_duration:.1f}s/{self.stuck_timeout}s',
                    throttle_duration_sec=1.0)
                return
            else:
                self.get_logger().warn('[STUCK] Distance reached → escape phase')
                self.try_to_escape = True
                self.begin_contermet_escape = self.contermet
                self.is_stucked = False
                self.begin_contermet = -1
                self.begin_stuck_time = -1.0
                self.stuck_exit_time = time.monotonic()
                self.stuck_cooldown = 3.0
        else:
            if self.is_stucked:
                self.try_to_escape = True
                self.begin_contermet_escape = self.contermet
            self.is_stucked = False
            self.begin_contermet = -1
            self.begin_stuck_time = -1.0
        
        lane_follow_msg.stuck_camera = 0
        
        start_time = time.monotonic()

        # Image tensor already preprocessed by background thread — no CPU work here
        image = image_f32  # (1, 3, 256, 256) float32, contiguous, ready for GPU
        
        # NO-MAP MODE: Use static map based on high_cmd_tele or default go_straight.
        # Matches ROS1 no-map behavior exactly:
        #   - Default: go_straight.jpg (AI drives on camera alone)
        #   - high_cmd_tele == 0: go_straight.jpg
        #   - high_cmd_tele == 1: turn_right.jpg
        #   - high_cmd_tele == 2: turn_left.jpg
        #   - high_cmd_tele == 3: turn_left.jpg (U-turn)
        if self.crr_high_cmd >= 0:
            _key = {0: 'straight', 1: 'right', 2: 'left', 3: 'left'}.get(self.crr_high_cmd, 'straight')
        else:
            _key = 'straight'
        _map_tensor = self._static_map_tensors.get(_key)
        if _map_tensor is not None:
            self._routed_map_tensor = _map_tensor
        elif self._routed_map_tensor is None:
            self.get_logger().warn("No static map found!", throttle_duration_sec=2.0)
            return
        routed_map = self._routed_map_tensor
        
        # Run inference — IOBinding + CUDA Graph (2.5× faster than session.run)
        if self._iobinding_ready:
            self._in0_ortval.update_inplace(image)
            self._in1_ortval.update_inplace(routed_map)
            self.ort_session.run_with_iobinding(self._io_binding)
            # Outputs already in pre-allocated CPU OrtValues — no alloc, no H2D copy
            linear_vel  = float(self._out_ortvals[0].numpy()[0][0])
            angular_vel = float(self._out_ortvals[1].numpy()[0][0])
        else:
            ort_inputs  = {self.input_name: image, self.route_name: routed_map}
            ort_outputs = self.ort_session.run(None, ort_inputs)
            linear_vel  = float(ort_outputs[0][0][0])
            angular_vel = float(ort_outputs[1][0][0])
        
        # Update offset
        if self.offset != self.crr_offset and self.offset_flag:
            self.offset_flag = False
            self.crr_offset = self.offset
        
        _raw_av = angular_vel  # save raw model output for debug log

        # Adjust steering based on speed
        angular_vel, real_crr_offset = adjust_steering_angle_base_on_speed(
            self.linear_x, angular_vel, self.crr_offset)

        angular_vel = py_clip(angular_vel, -0.7, 0.7)
        
        # Adjust for road type
        if self.road_type == 3:  # barrier
            linear_vel = min(linear_vel, 0.5)
        elif self.road_type == 2:  # speed bump
            linear_vel = min(linear_vel, 1.0)
        
        # Handle escape from stuck
        if self.try_to_escape:
            if self.escape_start_time < 0:
                self.escape_start_time = time.monotonic()
            escape_elapsed = time.monotonic() - self.escape_start_time
            escape_timed_out = escape_elapsed > self.escape_timeout
            contermet_advanced = (self.contermet - self.begin_contermet_escape) >= 0.005
            lidar_ok = self.front_limit_speed >= 2.0
            if not escape_timed_out and not contermet_advanced and not lidar_ok:
                angular_vel += self.escape_angular
                linear_vel = min(linear_vel, self.escape_speed)
                self.get_logger().info(
                    f'[ESCAPE] bias angular+{self.escape_angular} lv_cap={self.escape_speed} '
                    f'elapsed={escape_elapsed:.1f}s/{self.escape_timeout}s '
                    f'front={self.front_limit_speed:.2f} adv={contermet_advanced}',
                    throttle_duration_sec=2.0)
            else:
                reason = 'timeout' if escape_timed_out else ('lidar_ok' if lidar_ok else 'forward_progress')
                self.get_logger().warn(
                    f'[ESCAPE] Exit escape phase ({reason}) elapsed={escape_elapsed:.1f}s attempt={self._stuck_attempt_count}')
                self.try_to_escape = False
                self.begin_contermet_escape = -1
                self.escape_start_time = -1.0
                if reason != 'timeout':
                    # Thoát thành công (LiDAR clear hoặc tiến lên được) → reset counter
                    self._stuck_attempt_count = 0
                    self._stuck_give_up_time = -1.0
                elif self._stuck_attempt_count >= 3:
                    # 3 lần liên tiếp thất bại → tạm bỏ qua stuck detection 30s
                    self.get_logger().warn(
                        f'[STUCK] {self._stuck_attempt_count} consecutive failed attempts — '
                        f'suspending stuck detection for {self._stuck_give_up_duration:.0f}s. '
                        f'Robot may be permanently blocked. Safety node will handle velocity.')
                    self._stuck_give_up_time = time.monotonic()
                    self._stuck_attempt_count = 0
        else:
            _now_turn = time.monotonic()
            if self.start_to_turn_left:
                self.get_logger().info("Try to slow down when turning left", throttle_duration_sec=2.0)
                if _now_turn - self.begin_contermet_left_turn < 2:
                    if self.linear_x < 1.5:
                        linear_vel = min(linear_vel, 0.5)
                    else:
                        linear_vel = 0
                else:
                    self.start_to_turn_left = False
                    self.begin_contermet_left_turn = -1
            # ROS1: trigger sharp-turn slow-down based on ODOM angular_z > 0.15
            # (NOT model output angular_vel — odom reflects actual robot rotation)
            # No cooldown — ROS1 re-triggers immediately if still turning
            elif abs(self.angular_z) > 0.15:
                self.get_logger().info(
                    f"Slow down - sharp turn: odom_az={self.angular_z:.3f} av={angular_vel:.3f}",
                    throttle_duration_sec=2.0)
                self.start_to_turn_left = True
                self.begin_contermet_left_turn = _now_turn
                if self.linear_x < 1.5:
                    linear_vel = min(linear_vel, 0.5)
                else:
                    linear_vel = 0
        
        # Build output message
        lane_follow_msg.lane_follow_ready = 1
        lane_follow_msg.enable_lane_follow = 1
        lane_follow_msg.lane_follow_vel.linear.x = float(linear_vel)
        lane_follow_msg.lane_follow_vel.angular.z = float(angular_vel)
        lane_follow_msg.lane_follow_vel.angular.y = float(real_crr_offset)
        
        # Safety check - reduce speed if needed
        if lane_follow_msg.lane_follow_vel.linear.x < self.linear_x - 1.75 and self.linear_x > 2:
            lane_follow_msg.lane_follow_vel.linear.x = 0.0
        
        self.last_lane_following = lane_follow_msg
        
        # Debug mode - zero velocity
        if self.debug:
            lane_follow_msg.lane_follow_vel.linear.x = 0.0
            lane_follow_msg.lane_follow_vel.angular.z = 0.0
            lane_follow_msg.lane_follow_vel.angular.y = -100.0
        
        # Publish
        lane_follow_msg.header.stamp = self.get_clock().now().to_msg()
        self.pub_lane_follow_cmd.publish(lane_follow_msg)
        
        running_time = time.monotonic() - start_time

        # Rolling wall-clock FPS — throughput thực (khác với 1/inference_time là nhiễu)
        # _last_cb_t được set ở đầu mỗi lần inference để đo interval giữa 2 callback liên tiếp
        _cb_now = time.monotonic()
        if self._last_cb_t > 0:
            _interval = _cb_now - self._last_cb_t
            if 0.005 < _interval < 2.0:   # bỏ giá trị bất thường (startup / Teleop gap)
                self._fps_window.append(_interval)
                if len(self._fps_window) > self._fps_window_size:
                    self._fps_window.pop(0)
        self._last_cb_t = _cb_now
        rolling_fps = (len(self._fps_window) / sum(self._fps_window)
                       if self._fps_window else 0.0)

        rtsp_fps = (len(self._rtsp_fps_window) / sum(self._rtsp_fps_window)
                    if self._rtsp_fps_window else 0.0)
        self.get_logger().info(
            f'AV: {angular_vel:.4f} | raw_AV: {_raw_av:.4f} | LV: {linear_vel:.4f} '
            f'| RTSP: {rtsp_fps:.1f}Hz | Inf_FPS: {rolling_fps:.1f} | Inf: {running_time*1000:.0f}ms',
            throttle_duration_sec=2.0)

        # Reset flags (map_flag KHÔNG reset — dùng routed_map cached)
        self.high_cmd_tele_flag = False

    def destroy_node(self):
        self._inf_running     = False
        self._preproc_running = False
        # Reaper pattern (V20.2): KHÔNG gọi cap.release() trực tiếp từ đây.
        # _preprocess_worker sẽ thoát inner while (do _preproc_running=False) sau ≤6s
        # rồi tự spawn reaper → cap.release() safe sau khi reader thoát hoàn toàn.
        #
        # Nếu đang block ở queue.get(6s): _reader_stop_ev.set() → _reader_fn thoát
        # sau cap.read() hiện tại → queue.put() ngắt → queue.get() nhận frame → check
        # _preproc_running=False → break inner while → reaper.
        # Hoặc queue.get() timeout 6s → break với "[RTSP] Read timeout" → reaper.
        #
        # All threads are daemon=True → process exit sẽ force-kill nếu cần.
        self._reader_stop_ev.set()   # signal _reader_fn thoát sau cap.read() hiện tại
        self._pp_event.set()         # unblock bất kỳ wait() còn sót
        # Không gọi cap.release() ở đây — để reaper trong _preprocess_worker xử lý an toàn
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    try:
        node = SteeringPredictorNode()
        # V23-perf: SingleThreadedExecutor thay vì MultiThreadedExecutor(num_threads=3)
        #
        # Root cause of CPU bloat: MultiThreadedExecutor trên ARM64 (Humble)
        # có vấn đề "wake-up storm" — 3 threads liên tục wake/sleep tranh nhau GIL
        # mỗi khi có callback → overhead ~20-30% CPU trên Jetson Xavier.
        #
        # ROS1 dùng single-threaded (rospy.spin() = 1 thread).
        # Inference chạy trong daemon thread riêng (không qua executor).
        # Executor chỉ xử lý subscriber callbacks (~100/sec) → 1 thread dư đủ.
        #
        # Đo trước: ~60% CPU cho AI node riêng
        # Đo sau:   ~15-25% CPU (tương đương ROS1)
        from rclpy.executors import SingleThreadedExecutor
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        try:
            executor.spin()
        finally:
            executor.shutdown()
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Error: {e}")
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
