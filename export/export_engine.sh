#!/bin/bash

if [ "$#" -ne 2 ]; then
    echo "Usage: $0 <onnx_file> <engine_file>"
    echo "Example: $0 best.onnx best_fp16.engine"
    exit 1
fi

ONNX_PATH="$1"
ENGINE_PATH="$2"

if [ ! -f "$ONNX_PATH" ]; then
    echo "Error: Không tìm thấy ONNX:"
    echo "  $ONNX_PATH"
    exit 1
fi

# Tìm trtexec
TRTEXEC=$(command -v trtexec 2>/dev/null)

if [ -z "$TRTEXEC" ]; then
    for path in \
        /usr/src/tensorrt/bin/trtexec \
        /usr/bin/trtexec \
        /usr/local/bin/trtexec
    do
        if [ -x "$path" ]; then
            TRTEXEC="$path"
            break
        fi
    done
fi

# Nếu vẫn chưa thấy thì tìm trong /usr
if [ -z "$TRTEXEC" ]; then
    echo "Đang tìm trtexec..."
    TRTEXEC=$(find /usr -type f -name trtexec 2>/dev/null | head -n 1)
fi

if [ -z "$TRTEXEC" ]; then
    echo "Error: Không tìm thấy trtexec."
    exit 1
fi

echo "trtexec: $TRTEXEC"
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
    echo "Done:"
    echo "  $ENGINE_PATH"
else
    echo "--------------------------------"
    echo "TensorRT conversion failed!"
    exit 1
fi
