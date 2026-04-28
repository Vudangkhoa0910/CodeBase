#!/usr/bin/env python3
"""
Diagnostic: So sánh AI pipeline ROS2.
Chạy trong Docker: python3 /bulldog01_ros2_ws/src/diagnose_ai.py

Kiểm tra:
1. Camera frame resolution + shape
2. Routed map encoding, shape, channel values
3. Model raw output (AV, LV) trước adjust_steering
4. Lưu ảnh camera + map ra /tmp/ để xem trực tiếp
"""
import os
os.environ.setdefault('OMP_NUM_THREADS', '1')

import time
import cv2
import numpy as np
import onnxruntime as ort

# ---- Config ----
RTSP_URL = 'rtsp://192.169.2.123:5005/routecam'
MODEL_PATH = '/bulldog01_ros2_ws/install/behaviour_cloning_ros2/share/behaviour_cloning_ros2/models/bulldog_sumtn_adaptive_full_ocp_pnk_v4_v8_256_e77_a100_bgr.onnx'

IMG_MEAN = np.array([0.485 * 255.0, 0.456 * 255.0, 0.406 * 255.0], dtype=np.float32)
IMG_STD_INV = 1.0 / np.array([0.229 * 255.0, 0.224 * 255.0, 0.225 * 255.0], dtype=np.float32)
MAP_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
MAP_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)

def preprocess_image(frame):
    """CPU preprocessing — giống hệt ROS2 CPU fallback"""
    resized = cv2.resize(frame, (256, 256))
    f32 = resized.astype(np.float32)
    f32 -= IMG_MEAN
    f32 *= IMG_STD_INV
    chw = np.transpose(f32, [2, 0, 1])
    return np.expand_dims(chw, 0).astype(np.float32)

def preprocess_map_bgr(routed_map):
    """Map preprocessing — input BGR, giống ROS2 hiện tại"""
    crop = routed_map[80-64:80+64, 80-64:80+64].astype(np.float32) / 255.0
    crop = (crop - MAP_MEAN) / MAP_STD
    chw = np.transpose(crop, [2, 0, 1])
    return np.expand_dims(chw, 0).astype(np.float32)

def preprocess_map_rgb(routed_map):
    """Map preprocessing — input RGB (simulating ROS1 accidental double-swap)"""
    # Convert BGR to RGB first
    crop = cv2.cvtColor(routed_map[80-64:80+64, 80-64:80+64], cv2.COLOR_BGR2RGB)
    crop = crop.astype(np.float32) / 255.0
    crop = (crop - MAP_MEAN) / MAP_STD
    chw = np.transpose(crop, [2, 0, 1])
    return np.expand_dims(chw, 0).astype(np.float32)

def main():
    print("=" * 60)
    print("  AI Diagnostic Tool")
    print("=" * 60)

    # ---- 1. Camera frame ----
    print("\n[1] Camera frame...")
    os.environ['OPENCV_FFMPEG_CAPTURE_OPTIONS'] = 'rtsp_transport;tcp|stimeout;5000000'
    cap = cv2.VideoCapture(RTSP_URL, cv2.CAP_FFMPEG)
    if not cap.isOpened():
        print("  ERROR: Cannot open RTSP stream")
        return

    # Read a few frames to stabilize
    for _ in range(10):
        ret, frame = cap.read()

    if not ret or frame is None:
        print("  ERROR: Cannot read frame")
        cap.release()
        return

    print(f"  Frame shape: {frame.shape} (H, W, C)")
    print(f"  Frame dtype: {frame.dtype}")
    print(f"  Channel means: B={frame[:,:,0].mean():.1f} G={frame[:,:,1].mean():.1f} R={frame[:,:,2].mean():.1f}")
    cv2.imwrite('/tmp/diag_camera_frame.jpg', frame)
    print(f"  Saved: /tmp/diag_camera_frame.jpg")

    # ---- 2. Model setup ----
    print("\n[2] Model setup...")
    ort_option = {
        'device_id': 0,
        'trt_max_workspace_size': 3221225472,
        'trt_engine_cache_enable': True,
        'trt_fp16_enable': True,
        'trt_engine_cache_path': '/bulldog01_ros2_ws/install/behaviour_cloning_ros2/lib/trt_cache'
    }
    sess = ort.InferenceSession(MODEL_PATH, providers=[
        ('TensorrtExecutionProvider', ort_option),
        'CUDAExecutionProvider',
        'CPUExecutionProvider',
    ])
    providers = sess.get_providers()
    print(f"  Active providers: {providers}")
    inputs = sess.get_inputs()
    for inp in inputs:
        print(f"  Input: {inp.name} shape={inp.shape}")

    input_name = inputs[0].name
    route_name = inputs[1].name

    # ---- 3. Inference with camera + dummy straight map ----
    print("\n[3] Inference — camera frame + dummy straight map...")
    image_tensor = preprocess_image(frame)

    # Create a simple straight-line map (white road, red line down center)
    dummy_map = np.zeros((160, 160, 3), dtype=np.uint8)
    # Black background, red vertical line in center (route going straight)
    dummy_map[:, 78:82, 2] = 255  # Red channel for BGR

    map_tensor_bgr = preprocess_map_bgr(dummy_map)
    map_tensor_rgb = preprocess_map_rgb(dummy_map)

    # Test with BGR map
    outputs_bgr = sess.run(None, {input_name: image_tensor, route_name: map_tensor_bgr})
    lv_bgr = float(outputs_bgr[0][0][0])
    av_bgr = float(outputs_bgr[1][0][0])

    # Test with RGB map
    outputs_rgb = sess.run(None, {input_name: image_tensor, route_name: map_tensor_rgb})
    lv_rgb = float(outputs_rgb[0][0][0])
    av_rgb = float(outputs_rgb[1][0][0])

    print(f"  BGR map → AV={av_bgr:.4f} LV={lv_bgr:.4f}")
    print(f"  RGB map → AV={av_rgb:.4f} LV={lv_rgb:.4f}")
    print(f"  Difference: AV_diff={av_bgr-av_rgb:.4f}")

    # ---- 4. Get real routed_map from ROS topic ----
    print("\n[4] Real routed_map from /routed_map topic...")
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import Image

        rclpy.init()
        node = rclpy.create_node('diag_node')

        map_msg = [None]
        def map_cb(msg):
            map_msg[0] = msg

        node.create_subscription(Image, '/routed_map', map_cb, 1)

        # Spin for a few seconds to get a message
        start = time.time()
        while map_msg[0] is None and time.time() - start < 10:
            rclpy.spin_once(node, timeout_sec=0.5)

        if map_msg[0] is not None:
            msg = map_msg[0]
            print(f"  Encoding: {msg.encoding}")
            print(f"  Size: {msg.width}x{msg.height}")
            print(f"  Data length: {len(msg.data)} bytes")

            if msg.encoding in ('8UC3', 'bgr8'):
                rmap = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
                print(f"  Shape: {rmap.shape} — treated as BGR")
                print(f"  Channel means: ch0={rmap[:,:,0].mean():.1f} ch1={rmap[:,:,1].mean():.1f} ch2={rmap[:,:,2].mean():.1f}")
                cv2.imwrite('/tmp/diag_routed_map_raw.png', rmap)
                print(f"  Saved raw (as-is): /tmp/diag_routed_map_raw.png")

                # Test model with real map as BGR
                map_t = preprocess_map_bgr(rmap)
                out = sess.run(None, {input_name: image_tensor, route_name: map_t})
                print(f"  Model(BGR map) → AV={float(out[1][0][0]):.4f} LV={float(out[0][0][0]):.4f}")

                # Test model with real map converted to RGB
                rmap_rgb = cv2.cvtColor(rmap, cv2.COLOR_BGR2RGB)
                map_t_rgb = preprocess_map_bgr(rmap_rgb)  # preprocess_map_bgr just normalizes, no color change
                out2 = sess.run(None, {input_name: image_tensor, route_name: map_t_rgb})
                print(f"  Model(RGB map) → AV={float(out2[1][0][0]):.4f} LV={float(out2[0][0][0]):.4f}")

            elif msg.encoding == '8UC4':
                rmap = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 4)
                print(f"  Shape: {rmap.shape} — 4 channels (BGRA/RGBA)")
                print(f"  Channel means: ch0={rmap[:,:,0].mean():.1f} ch1={rmap[:,:,1].mean():.1f} ch2={rmap[:,:,2].mean():.1f} ch3={rmap[:,:,3].mean():.1f}")

                # Convert with COLOR_RGBA2BGR (ROS1 AI node behavior)
                rmap_bgr = cv2.cvtColor(rmap, cv2.COLOR_RGBA2BGR)
                cv2.imwrite('/tmp/diag_routed_map_rgba2bgr.png', rmap_bgr)
                print(f"  Saved COLOR_RGBA2BGR: /tmp/diag_routed_map_rgba2bgr.png")

                map_t = preprocess_map_bgr(rmap_bgr)
                out = sess.run(None, {input_name: image_tensor, route_name: map_t})
                print(f"  Model(RGBA2BGR) → AV={float(out[1][0][0]):.4f} LV={float(out[0][0][0]):.4f}")
            else:
                print(f"  Unknown encoding: {msg.encoding}")
        else:
            print("  No /routed_map message received in 10s")
            print("  (Is start.sh running with a route set?)")

        node.destroy_node()
        rclpy.shutdown()
    except Exception as e:
        print(f"  ROS2 error: {e}")
        print("  (Run with: source /opt/ros/humble/setup.bash && source /bulldog01_ros2_ws/install/setup.bash)")

    # ---- 5. Multi-frame AV analysis ----
    print("\n[5] Multi-frame AV analysis (10 frames, camera-only with dummy map)...")
    avs = []
    for i in range(10):
        ret, frame = cap.read()
        if not ret:
            break
        img_t = preprocess_image(frame)
        out = sess.run(None, {input_name: img_t, route_name: map_tensor_bgr})
        av = float(out[1][0][0])
        avs.append(av)

    if avs:
        print(f"  AV values: {[f'{a:.4f}' for a in avs]}")
        print(f"  AV mean={np.mean(avs):.4f} std={np.std(avs):.4f}")
        if np.mean(avs) < -0.05:
            print(f"  ⚠ Consistent RIGHT bias (mean AV < -0.05)")
        elif np.mean(avs) > 0.05:
            print(f"  ⚠ Consistent LEFT bias (mean AV > 0.05)")
        else:
            print(f"  ✓ AV centered (no strong bias)")

    cap.release()
    print("\n" + "=" * 60)
    print("Done. Check /tmp/diag_*.png files for visual comparison.")
    print("=" * 60)

if __name__ == '__main__':
    main()
