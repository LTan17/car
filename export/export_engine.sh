#!/bin/bash

MODEL_DIR="../model"
TRTEXEC="/usr/src/tensorrt/bin/trtexec"

ONNX_NAME="$1"
ENGINE_NAME="$2"

if [ "$#" -ne 2 ]; then
    echo "Usage: $0 <onnx_file> <engine_file>"
    echo "Example: $0 best.onnx best_fp16.engine"
    exit 1
fi

ONNX_PATH="$MODEL_DIR/$ONNX_NAME"
ENGINE_PATH="$MODEL_DIR/$ENGINE_NAME"

if [ ! -f "$ONNX_PATH" ]; then
    echo "Error: Không tìm thấy file $ONNX_PATH"
    exit 1
fi

echo "ONNX   : $ONNX_PATH"
echo "ENGINE : $ENGINE_PATH"
echo "FP16   : enabled"
echo "--------------------------------"

"$TRTEXEC" \
    --onnx="$ONNX_PATH" \
    --saveEngine="$ENGINE_PATH" \
    --fp16 \
    --workspace=2048

if [ $? -eq 0 ]; then
    echo "--------------------------------"
    echo "Done: $ENGINE_PATH"
else
    echo "--------------------------------"
    echo "TensorRT conversion failed!"
    exit 1
fi