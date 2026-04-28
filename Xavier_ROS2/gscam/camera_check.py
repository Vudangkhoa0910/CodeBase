#!/usr/bin/env python3
"""
Camera RTSP pipeline benchmark.

Tests multiple capture pipelines against an RTSP camera and reports:
  - Resolution, FPS, per-frame read latency, CPU usage
  - Saves sample frames for visual inspection

Modes:
  benchmark (default):  Compare pipeline performance
  latency:              Capture frames with ms timestamps for visual latency test

Usage (inside Docker container):
  python3 /ros2_ws/src/aa_vio/test/camera_check.py
  python3 /ros2_ws/src/aa_vio/test/camera_check.py --latency
  python3 /ros2_ws/src/aa_vio/test/camera_check.py --latency --pipeline ffmpeg_default
  python3 /ros2_ws/src/aa_vio/test/camera_check.py --latency --url rtsp://192.168.1.120:5005/routecam

Configure RTSP URL and test duration in the CONFIGURATION section below.
"""

import argparse
import os
import signal
import sys
import time
import threading

import cv2
import numpy as np
import psutil

# ============================================================
# CONFIGURATION — edit these before running
# ============================================================
RTSP_URL = "rtsp://192.168.2.123:5005/routecam"
TEST_DURATION_SEC = 30
SAVE_FRAMES = True
SAVE_DIR = "/ros2_ws/src/aa_vio/debug"
# ============================================================

PIPELINES = {
    "gst_nvv4l2_drop": (
        "rtspsrc location={url} latency=0 ! "
        "rtpjitterbuffer ! decodebin ! "
        "nvvidconv ! video/x-raw,format=BGRx ! "
        "videoconvert ! video/x-raw,format=BGR ! "
        "appsink drop=true max-buffers=1"
    ),
    "gst_nvv4l2_queue": (
        "rtspsrc location={url} latency=0 ! "
        "rtpjitterbuffer ! decodebin ! "
        "queue leaky=2 max-size-buffers=1 ! "
        "nvvidconv ! video/x-raw,format=BGRx ! "
        "videoconvert ! video/x-raw,format=BGR ! "
        "appsink drop=true max-buffers=1"
    ),
    "gst_nvv4l2_queue_tuned": (
        "rtspsrc location={url} latency=0 ! "
        "rtpjitterbuffer ! decodebin ! "
        "queue leaky=2 max-size-buffers=1 max-size-time=0 max-size-bytes=0 ! "
        "nvvidconv ! video/x-raw,format=BGRx ! "
        "videoconvert ! video/x-raw,format=BGR ! "
        "appsink drop=true max-buffers=1"
    ),
    "gst_hw_nvmm": (
        "rtspsrc location={url} latency=0 ! "
        "queue ! rtph265depay ! h265parse ! nvv4l2decoder ! "
        "nvvidconv ! video/x-raw,width=640,height=360,format=BGRx ! "
        "videoconvert ! video/x-raw,format=BGR ! "
        "appsink sync=false drop=true max-buffers=1"
    ),
    "gst_sw_avdec": (
        "rtspsrc location={url} latency=0 ! "
        "queue max-size-buffers=1 max-size-time=0 max-size-bytes=0 ! rtph265depay ! h265parse ! avdec_h265 ! "
        "videoscale ! video/x-raw,width=640,height=360 ! "
        "videoconvert ! video/x-raw,format=BGR ! "
        "appsink sync=false drop=true max-buffers=1"
    ),
    # "gst_decodebin_resize": (
    #     "rtspsrc location={url} latency=0 ! "
    #     "decodebin ! "
    #     "nvvidconv ! video/x-raw, format=BGRx ! "
    #     "videoconvert ! video/x-raw,format=BGR ! "
    #     "appsink sync=false drop=true max-buffers=1"
    # ),
    "gst_decodebin": (
        "rtspsrc location={url} latency=0 ! "
        "decodebin ! "
        "nvvidconv ! video/x-raw,format=BGRx ! "
        "videoconvert ! video/x-raw,format=BGR ! "
        "appsink sync=false drop=true max-buffers=1"
    ),
    "gst_hw_nvmm_cfg": (
        "rtspsrc location={url} latency=0 ! "
        "queue ! rtph265depay ! h265parse config-interval=-1 ! nvv4l2decoder ! "
        "nvvidconv ! video/x-raw,width=640,height=360,format=BGRx ! "
        "videoconvert ! video/x-raw,format=BGR ! "
        "appsink sync=false drop=true max-buffers=1"
    ),
    
   #"gst_hw_noparse": (
   #     "rtspsrc location={url} latency=0 ! "
   #     "queue max-size-buffers=1 ! rtph265depay ! nvv4l2decoder ! "
   #     "nvvidconv ! video/x-raw, width=640, height=360, format=BGRx ! "
   #     "videoconvert ! video/x-raw, format=BGR ! "
   #     "appsink sync=false drop=true max-buffers=1"
   # ),
    
    "gst_hw_noparse": (
        "rtspsrc location={url} latency=0 ! "
        "queue max-size-buffers=1 ! "
        "rtph265depay ! nvv4l2decoder ! "
        "nvvidconv ! video/x-raw , format=BGRx ! "
        "videoconvert !  video/x-raw, format=BGR  ! "
        "appsink sync=false drop=true max-buffers=1"
    ),
    "ffmpeg_default": None,  # plain cv2.VideoCapture with FFMPEG backend
}

OPEN_TIMEOUT_SEC = 15


def open_capture(name, url):
    """Open a VideoCapture for the given pipeline name."""
    pipeline_str = PIPELINES[name]
    if pipeline_str is None:
        cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
    else:
        gst = pipeline_str.format(url=url)
        cap = cv2.VideoCapture(gst, cv2.CAP_GSTREAMER)
    return cap


def _open_with_timeout(name, url, timeout_sec):
    """Open capture and read first frame in a thread with timeout."""
    result = {"cap": None, "frame": None, "ok": False}

    def _worker():
        cap = open_capture(name, url)
        if not cap.isOpened():
            return
        ret, frame = cap.read()
        if ret:
            result["cap"] = cap
            result["frame"] = frame
            result["ok"] = True
        else:
            cap.release()

    t = threading.Thread(target=_worker, daemon=True)
    t.start()
    t.join(timeout=timeout_sec)
    if not result["ok"]:
        # Thread may still be alive (hung pipeline) — it's daemonic, will die on exit
        return None, None
    return result["cap"], result["frame"]


def run_benchmark(name, url, duration, save_dir=None):
    """Run a single pipeline benchmark. Returns dict of results."""
    print(f"\n{'='*60}")
    print(f"  Pipeline: {name}")
    print(f"{'='*60}")

    cap, first_frame = _open_with_timeout(name, url, OPEN_TIMEOUT_SEC)
    if cap is None:
        print(f"  FAILED to open pipeline (timeout={OPEN_TIMEOUT_SEC}s)")
        return None

    frame = first_frame

    h, w = frame.shape[:2]
    print(f"  Resolution: {w}x{h}")

    # Prepare save directory
    frame_save_dir = None
    if save_dir:
        frame_save_dir = os.path.join(save_dir, name)
        os.makedirs(frame_save_dir, exist_ok=True)

    # Warmup: discard a few frames
    for _ in range(5):
        cap.read()

    # Benchmark
    process = psutil.Process(os.getpid())
    cpu_before = process.cpu_times()
    wall_start = time.time()

    frame_count = 0
    read_times = []
    saved_count = 0

    while True:
        elapsed = time.time() - wall_start
        if elapsed >= duration:
            break

        t0 = time.perf_counter()
        ret, frame = cap.read()
        t1 = time.perf_counter()

        if not ret:
            continue

        read_times.append((t1 - t0) * 1000.0)  # ms
        frame_count += 1

        # Save frames (at most ~2 fps to avoid flooding disk)
        if frame_save_dir and (frame_count == 1 or read_times[-1] < 500):
            if saved_count < duration * 2:
                ts = "{:.3f}".format(elapsed)
                path = os.path.join(frame_save_dir, f"frame_{saved_count:04d}_t{ts}s.jpg")
                cv2.imwrite(path, frame)
                saved_count += 1

    wall_elapsed = time.time() - wall_start
    cpu_after = process.cpu_times()
    cap.release()

    # Calculate metrics
    cpu_user = cpu_after.user - cpu_before.user
    cpu_sys = cpu_after.system - cpu_before.system
    cpu_total = cpu_user + cpu_sys
    cpu_pct = (cpu_total / wall_elapsed) * 100.0 if wall_elapsed > 0 else 0

    fps = frame_count / wall_elapsed if wall_elapsed > 0 else 0
    read_arr = np.array(read_times) if read_times else np.array([0.0])

    results = {
        "resolution": f"{w}x{h}",
        "frames": frame_count,
        "fps": fps,
        "read_avg_ms": np.mean(read_arr),
        "read_median_ms": np.median(read_arr),
        "read_p95_ms": np.percentile(read_arr, 95),
        "read_min_ms": np.min(read_arr),
        "read_max_ms": np.max(read_arr),
        "jitter_std_ms": np.std(read_arr),
        "cpu_pct": cpu_pct,
        "saved": saved_count,
    }

    print(f"  Frames:     {frame_count} in {wall_elapsed:.1f}s")
    print(f"  FPS:        {fps:.1f}")
    print(f"  Read time:  avg={results['read_avg_ms']:.1f}ms  "
          f"median={results['read_median_ms']:.1f}ms  "
          f"p95={results['read_p95_ms']:.1f}ms  "
          f"min={results['read_min_ms']:.1f}ms  "
          f"max={results['read_max_ms']:.1f}ms")
    print(f"  Jitter:     std={results['jitter_std_ms']:.1f}ms")
    print(f"  CPU usage:  {cpu_pct:.1f}%")
    if saved_count > 0:
        print(f"  Saved:      {saved_count} frames -> {frame_save_dir}")

    return results


def print_summary(all_results):
    """Print comparison table."""
    valid = {k: v for k, v in all_results.items() if v is not None}
    if not valid:
        print("\nNo successful pipelines!")
        return

    print(f"\n{'='*90}")
    print("  COMPARISON SUMMARY")
    print(f"{'='*90}")
    header = f"{'Pipeline':<25} | {'Res':<10} | {'FPS':>5} | {'Read avg':>9} | {'Read p95':>9} | {'Jitter':>7} | {'CPU':>5}"
    print(header)
    print("-" * len(header))
    for name, r in valid.items():
        print(f"{name:<25} | {r['resolution']:<10} | {r['fps']:>5.1f} | "
              f"{r['read_avg_ms']:>7.1f}ms | {r['read_p95_ms']:>7.1f}ms | "
              f"{r['jitter_std_ms']:>5.1f}ms | {r['cpu_pct']:>4.1f}%")

    # Recommendation
    best = min(valid.items(), key=lambda x: x[1]['read_avg_ms'])
    print(f"\n  Recommended: {best[0]} (lowest avg read time: {best[1]['read_avg_ms']:.1f}ms)")


def run_latency(url, pipeline_name, duration, save_dir):
    """Capture frames at ~1fps with millisecond timestamps for latency measurement.

    Pair with clock_display.py running on a monitor visible to the camera.
    Latency = filename timestamp - clock value visible in saved image.
    """
    print(f"\n{'='*60}")
    print(f"  LATENCY CAPTURE MODE")
    print(f"  Pipeline: {pipeline_name}")
    print(f"  URL: {url}")
    print(f"  Duration: {duration}s, saving ~1 frame/sec")
    print(f"{'='*60}")

    cap, first_frame = _open_with_timeout(pipeline_name, url, OPEN_TIMEOUT_SEC)
    if cap is None:
        print(f"  FAILED to open pipeline (timeout={OPEN_TIMEOUT_SEC}s)")
        return

    h, w = first_frame.shape[:2]
    print(f"  Resolution: {w}x{h}")

    out_dir = os.path.join(save_dir, "latency_" + pipeline_name)
    os.makedirs(out_dir, exist_ok=True)

    # Warmup
    for _ in range(10):
        cap.read()

    print(f"  Capturing...")
    saved = 0
    wall_start = time.time()
    next_capture = wall_start

    while True:
        now = time.time()
        if now - wall_start >= duration:
            break

        ret, frame = cap.read()
        if not ret:
            continue

        # Save ~1 frame per second
        if now >= next_capture:
            capture_ts = time.time()
            epoch_str = "{:.3f}".format(capture_ts)

            fname = "{}.jpg".format(epoch_str)
            path = os.path.join(out_dir, fname)
            cv2.imwrite(path, frame)

            print(f"    [{saved}] captured at {epoch_str}")
            saved += 1
            next_capture = now + 1.0

    cap.release()
    print(f"\n  Saved {saved} frames to: {out_dir}")
    print(f"  Latency = filename_timestamp - clock_timestamp_in_image")
    print(f"  Latency = filename_time - clock_time_in_image")


def main():
    parser = argparse.ArgumentParser(description="Camera RTSP pipeline benchmark")
    parser.add_argument("--url", default=RTSP_URL, help="RTSP URL")
    parser.add_argument("--latency", action="store_true", help="Latency capture mode")
    parser.add_argument("--pipeline", default="ffmpeg_default",
                        choices=list(PIPELINES.keys()),
                        help="Pipeline for latency mode (default: ffmpeg_default)")
    parser.add_argument("--duration", type=int, default=TEST_DURATION_SEC,
                        help="Test duration in seconds")
    parser.add_argument("--save-dir", default=SAVE_DIR, help="Output directory")
    args = parser.parse_args()

    if args.latency:
        run_latency(args.url, args.pipeline, args.duration, args.save_dir)
    else:
        print(f"Camera RTSP Pipeline Benchmark")
        print(f"URL:      {args.url}")
        print(f"Duration: {args.duration}s per pipeline")
        print(f"Save dir: {args.save_dir if SAVE_FRAMES else 'disabled'}")

        save_dir = args.save_dir if SAVE_FRAMES else None
        if save_dir:
            os.makedirs(save_dir, exist_ok=True)

        all_results = {}
        for name in PIPELINES:
            all_results[name] = run_benchmark(name, args.url, args.duration, save_dir)

        print_summary(all_results)


if __name__ == "__main__":
    main()
