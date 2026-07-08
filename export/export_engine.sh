#!/usr/bin/env bash

set -euo pipefail

# ============================================================
# ONNX -> TensorRT engine
#
# Usage:
#   ./export_engine.sh model.onnx
#   ./export_engine.sh model.onnx output.engine
#   ./export_engine.sh model.onnx output.engine fp32
#
# Mặc định:
#   output: cùng tên ONNX, hậu tố _fp16.engine
#   precision: fp16
#   input name: input
#   input shape: 1x3x384x640
# ============================================================

if [ "$#" -lt 1 ]; then
    echo "Cách dùng:"
    echo "  $0 <model.onnx> [output.engine] [fp16|fp32]"
    exit 1
fi

ONNX_FILE="$1"
PRECISION="${3:-fp16}"

if [ ! -f "$ONNX_FILE" ]; then
    echo "Lỗi: không tìm thấy ONNX:"
    echo "  $ONNX_FILE"
    exit 1
fi

ONNX_DIR="$(dirname "$ONNX_FILE")"
ONNX_NAME="$(basename "$ONNX_FILE" .onnx)"

if [ "$#" -ge 2 ]; then
    ENGINE_FILE="$2"
else
    ENGINE_FILE="${ONNX_DIR}/${ONNX_NAME}_${PRECISION}.engine"
fi

INPUT_NAME="input"
INPUT_SHAPE="1x3x384x640"

# Tìm trtexec
if command -v trtexec >/dev/null 2>&1; then
    TRTEXEC="$(command -v trtexec)"
elif [ -x "/usr/src/tensorrt/bin/trtexec" ]; then
    TRTEXEC="/usr/src/tensorrt/bin/trtexec"
else
    echo "Lỗi: không tìm thấy trtexec."
    echo "Kiểm tra TensorRT đã được cài cùng JetPack chưa."
    exit 1
fi

echo "=============================================="
echo "trtexec   : $TRTEXEC"
echo "ONNX      : $ONNX_FILE"
echo "Engine    : $ENGINE_FILE"
echo "Precision : $PRECISION"
echo "Input     : $INPUT_NAME:$INPUT_SHAPE"
echo "=============================================="

COMMON_ARGS=(
    "--onnx=${ONNX_FILE}"
    "--saveEngine=${ENGINE_FILE}"
    "--shapes=${INPUT_NAME}:${INPUT_SHAPE}"
    "--workspace=512"                      
    "--profilingVerbosity=detailed"
)

case "$PRECISION" in
    fp16)
        PRECISION_ARGS=("--fp16")
        ;;
    fp32)
        PRECISION_ARGS=()
        ;;
    *)
        echo "Lỗi: precision chỉ nhận fp16 hoặc fp32."
        exit 1
        ;;
esac

"$TRTEXEC" \
    "${COMMON_ARGS[@]}" \
    "${PRECISION_ARGS[@]}"

echo
echo "Export thành công:"
echo "  $ENGINE_FILE"
ls -lh "$ENGINE_FILE"
