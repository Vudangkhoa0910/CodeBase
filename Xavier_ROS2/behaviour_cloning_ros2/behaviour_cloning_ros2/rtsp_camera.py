"""
rtsp_camera.py — Shared RTSP camera reader (thread-based, low-latency)

Dùng OpenCV FFMPEG backend (TCP), không qua GStreamer.
Import bởi:
  - ai_model_test_bgr.py  → đọc frame trực tiếp (không qua ROS2 topic)
  - camera_reader_node.py → publish CompressedImage khi node khác cần

Usage:
    from behaviour_cloning_ros2.rtsp_camera import CameraStream, set_ffmpeg_env

    set_ffmpeg_env()  # gọi 1 lần trước khi tạo bất kỳ VideoCapture nào

    stream = CameraStream('front', 'rtsp://192.168.198.109:8554/camera_front')
    stream.start()

    frame, ts = stream.get_frame()   # ndarray BGR | None, float
    stream.stop()
"""

import os
import time
import threading
import cv2
import numpy as np


def set_ffmpeg_env():
    """Đặt OPENCV_FFMPEG_CAPTURE_OPTIONS: TCP, no buffer, low delay, single-thread decode,
    NVDEC hardware HEVC decode.

    video_codec;hevc_cuvid : Offload HEVC→YUV decode to Jetson NVDEC hardware engine.
        Frees ~1 ARM core (~15-20% CPU). Falls back to software if NVDEC busy.
    threads;1    : giới hạn software decoder fallback về 1 thread (Jetson 6-core)
    stimeout;5000000 : socket-level I/O timeout = 5s (đơn vị microseconds).
        Quan trọng nhất: không có stimeout thì cap.read() block ~30s khi stream drop
        (OpenCV FFmpeg interrupt callback mặc định = 30s), khiến READ_TIMEOUT=5s
        không bao giờ trigger. Với stimeout=5s, cap.read() trả False trong ≤5s.
    err_detect;ignore_err : bỏ qua HEVC POC reference errors ('Could not find ref with POC X')
        — xảy ra khi stream join giữa chừng, không ảnh hưởng chất lượng inference.
    """
    os.environ['OPENCV_FFMPEG_CAPTURE_OPTIONS'] = (
        'video_codec;hevc_cuvid'
        '|rtsp_transport;tcp'
        '|fflags;nobuffer'
        '|flags;low_delay'
        '|threads;1'
        '|stimeout;5000000'
        '|err_detect;ignore_err'
    )


class CameraStream:
    """
    Background thread liên tục đọc RTSP → giữ frame mới nhất trong RAM.
    Thread-safe. Tự reconnect khi mất kết nối hoặc timeout.

    Attributes:
        name     : tên ngắn để log (vd. 'front')
        rtsp_url : URL RTSP đầy đủ
    """

    RECONNECT_DELAY: float = 1.0   # giây chờ rồi reconnect (giảm từ 3→1s: stimeout đã giới hạn block)
    READ_TIMEOUT: float    = 6.0   # giây không frame → reconnect (> stimeout=5s để tránh false trigger)

    def __init__(self, name: str, rtsp_url: str):
        self.name     = name
        self.rtsp_url = rtsp_url

        self._frame: np.ndarray | None = None
        self._ftime: float             = 0.0
        self._lock  = threading.RLock()
        self._stop  = threading.Event()
        self._thr   = threading.Thread(
            target=self._run, daemon=True, name=f'rtsp_{name}'
        )

    # ── public ──────────────────────────────────────────────

    def start(self) -> None:
        self._thr.start()

    def stop(self) -> None:
        self._stop.set()

    def get_frame(self) -> tuple:
        """
        Thread-safe.
        Returns: (frame: ndarray BGR | None, timestamp: float)
        """
        with self._lock:
            return self._frame, self._ftime

    def is_fresh(self, max_age: float = 1.0) -> bool:
        """True nếu frame mới hơn max_age giây."""
        return (time.monotonic() - self._ftime) < max_age

    # ── internal ────────────────────────────────────────────

    def _open(self) -> cv2.VideoCapture:
        cap = cv2.VideoCapture(self.rtsp_url, cv2.CAP_FFMPEG)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        # CAP_PROP_OPEN_TIMEOUT_MSEC: giới hạn thời gian mở kết nối ban đầu = 5s
        # Tránh trường hợp camera offline → _open() block vô hạn
        cap.set(cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 5000)
        cap.set(cv2.CAP_PROP_READ_TIMEOUT_MSEC, 5000)
        return cap

    def _run(self) -> None:
        while not self._stop.is_set():
            cap = self._open()

            if not cap.isOpened():
                print(f'[rtsp:{self.name}] Cannot open {self.rtsp_url} '
                      f'— retry in {self.RECONNECT_DELAY}s')
                time.sleep(self.RECONNECT_DELAY)
                continue

            print(f'[rtsp:{self.name}] Connected: {self.rtsp_url}')
            last_ok = time.monotonic()

            while not self._stop.is_set():
                ret, frame = cap.read()
                now = time.monotonic()

                if ret and frame is not None:
                    # .copy() ensures the array is immutable after hand-off:
                    # some OpenCV backends (Jetson, V4L2) reuse internal DMA buffer.
                    f = frame.copy()
                    with self._lock:
                        self._frame = f
                        self._ftime = time.monotonic()
                    last_ok = now
                else:
                    if (now - last_ok) > self.READ_TIMEOUT:
                        print(f'[rtsp:{self.name}] Read timeout — reconnecting')
                        break
                    time.sleep(0.005)

            cap.release()
            if not self._stop.is_set():
                print(f'[rtsp:{self.name}] Disconnected '
                      f'— retry in {self.RECONNECT_DELAY}s')
                time.sleep(self.RECONNECT_DELAY)

        print(f'[rtsp:{self.name}] Thread stopped.')
