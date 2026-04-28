#!/bin/bash
# setup_semantic_model.sh
# Download YOLOv8n ONNX model for semantic_safety_node.py
# Run once on Xavier before starting semantic safety

MODEL_PATH="/tmp/yolov8n.onnx"

if [ -f "$MODEL_PATH" ]; then
    echo "[OK] Model already exists: $MODEL_PATH"
    exit 0
fi

echo "[INFO] Downloading YOLOv8n ONNX (~6MB)..."

# Try GitHub releases first
wget -q --show-progress -O "$MODEL_PATH" \
    "https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8n.onnx" \
    && echo "[OK] Downloaded to $MODEL_PATH" && exit 0

# Fallback: use pip to export
echo "[INFO] wget failed, trying ultralytics pip export..."
pip install ultralytics -q
python3 -c "
from ultralytics import YOLO
model = YOLO('yolov8n.pt')
model.export(format='onnx', imgsz=640)
import shutil, os
src = 'yolov8n.onnx'
if os.path.exists(src):
    shutil.move(src, '$MODEL_PATH')
    print('[OK] Exported to $MODEL_PATH')
else:
    print('[ERROR] Export failed')
    exit(1)
" && exit 0

echo "[WARN] Could not download ONNX model."
echo "       Node will fallback to built-in HOG person detector (no file needed)."
echo "       HOG is less accurate but works without any model file."
