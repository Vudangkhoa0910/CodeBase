#!/bin/bash
# record.sh — Record camera sessions trực tiếp trên Xavier (chạy LOCAL trên Xavier)
# ffmpeg dùng 127.0.0.1:8554, record 4 camera song song vào disk Xavier
# KHÔNG re-encode, chỉ stream-copy → CPU thấp
#
# Deploy & chạy từ Mac:
#   scp record.sh xavier@10.8.0.111:~/record.sh
#   ssh xavier@10.8.0.111 'bash ~/record.sh test_10s 10'
#
# Usage (khi đã SSH vào Xavier):
#   bash ~/record.sh                   → auto session name, 10s (test)
#   bash ~/record.sh run1              → session "run1", 10s
#   bash ~/record.sh run1 120          → session "run1", 120s
#
# Output: ~/data/semantic_safety/results/<SESSION>/
#   camera_front.mp4   (480x360, H265)
#   camera_back.mp4    (160x120, H265)
#   camera_left.mp4    (160x120, H265)
#   camera_right.mp4   (160x120, H265)
#
# Pull về Mac sau khi xong:
#   scp -r xavier@10.8.0.111:~/data/semantic_safety/results/<SESSION> ~/Working/AutoPilot/results/

set -e

SESSION=${1:-"session_$(date +%Y%m%d_%H%M%S)"}
DURATION=${2:-10}   # default 10s để test trước

OUT_DIR="$HOME/data/semantic_safety/results/${SESSION}"

echo "======================================="
echo " Session : $SESSION"
echo " Duration: ${DURATION}s"
echo " Output  : ${OUT_DIR}"
echo "======================================="
echo ""

mkdir -p "$OUT_DIR"

echo "[1] Starting ffmpeg (5 cameras in parallel, stream-copy from raw source)..."
# Dùng camera_front/back/left/right trực tiếp (raw, không re-encode, không overlay)
# mediamtx proxy từ: 192.168.1.124/123/120/121/122:5005/routecam

cd "$OUT_DIR"

ffmpeg -y -rtsp_transport tcp -i rtsp://127.0.0.1:8554/camera_front \
  -t "$DURATION" -c copy -movflags +faststart camera_front.mp4 \
  > front.log 2>&1 &
PID_FRONT=$!

ffmpeg -y -rtsp_transport tcp -i rtsp://127.0.0.1:8554/camera_back \
  -t "$DURATION" -c copy -movflags +faststart camera_back.mp4 \
  > back.log 2>&1 &
PID_BACK=$!

ffmpeg -y -rtsp_transport tcp -i rtsp://127.0.0.1:8554/camera_left \
  -t "$DURATION" -c copy -movflags +faststart camera_left.mp4 \
  > left.log 2>&1 &
PID_LEFT=$!

ffmpeg -y -rtsp_transport tcp -i rtsp://127.0.0.1:8554/camera_right \
  -t "$DURATION" -c copy -movflags +faststart camera_right.mp4 \
  > right.log 2>&1 &
PID_RIGHT=$!

ffmpeg -y -rtsp_transport tcp -i rtsp://127.0.0.1:8554/camera_traffic_light \
  -t "$DURATION" -c copy -movflags +faststart camera_traffic_light.mp4 \
  > traffic_light.log 2>&1 &
PID_TL=$!

echo "  PIDs: front=$PID_FRONT back=$PID_BACK left=$PID_LEFT right=$PID_RIGHT traffic_light=$PID_TL"
echo "  Recording ${DURATION}s... (waiting)"

wait $PID_FRONT $PID_BACK $PID_LEFT $PID_RIGHT $PID_TL

echo ""
echo "=== Done ==="
echo ""
echo "File sizes:"
ls -lh "$OUT_DIR"/*.mp4 2>/dev/null || echo "WARNING: no mp4 found — xem *.log"
echo ""
echo "Pull về Mac:"
echo "  scp -r xavier@10.8.0.111:${OUT_DIR} ~/Working/AutoPilot/results/"
