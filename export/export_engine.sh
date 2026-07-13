#!/usr/bin/env bash
set -euo pipefail

# Export ONNX -> TensorRT engine FP16 on NVIDIA Jetson Nano.
#
# Usage:
#   ./onnx_to_fp16_engine.sh model.onnx
#   ./onnx_to_fp16_engine.sh model.onnx model_fp16.engine
#
# Dynamic-shape example:
#   MIN_SHAPES="input:1x3x224x224" \
#   OPT_SHAPES="input:4x3x224x224" \
#   MAX_SHAPES="input:8x3x224x224" \
#   ./onnx_to_fp16_engine.sh model.onnx model_fp16.engine
#
# Multiple inputs:
#   MIN_SHAPES="images:1x3x640x640,input_ids:1x16" \
#   OPT_SHAPES="images:1x3x640x640,input_ids:1x32" \
#   MAX_SHAPES="images:1x3x640x640,input_ids:1x64" \
#   ./onnx_to_fp16_engine.sh model.onnx
#
# Optional environment variables:
#   WORKSPACE_MB=1024
#   VERBOSE=1
#   EXTRA_ARGS="--someTrtexecFlag"

ONNX_PATH="${1:-}"
ENGINE_PATH="${2:-}"

if [[ -z "${ONNX_PATH}" ]]; then
  echo "Usage: $0 <model.onnx> [output.engine]" >&2
  exit 1
fi

if [[ ! -f "${ONNX_PATH}" ]]; then
  echo "Error: ONNX file not found: ${ONNX_PATH}" >&2
  exit 1
fi

if [[ -z "${ENGINE_PATH}" ]]; then
  ENGINE_PATH="${ONNX_PATH%.*}_fp16.engine"
fi

WORKSPACE_MB="${WORKSPACE_MB:-1024}"
VERBOSE="${VERBOSE:-0}"
MIN_SHAPES="${MIN_SHAPES:-}"
OPT_SHAPES="${OPT_SHAPES:-}"
MAX_SHAPES="${MAX_SHAPES:-}"
EXTRA_ARGS="${EXTRA_ARGS:-}"

find_trtexec() {
  local candidates=(
    "$(command -v trtexec 2>/dev/null || true)"
    "/usr/src/tensorrt/bin/trtexec"
    "/usr/local/TensorRT/bin/trtexec"
  )

  for candidate in "${candidates[@]}"; do
    if [[ -n "${candidate}" && -x "${candidate}" ]]; then
      echo "${candidate}"
      return 0
    fi
  done

  return 1
}

TRTEXEC="$(find_trtexec || true)"

if [[ -z "${TRTEXEC}" ]]; then
  echo "Error: trtexec was not found." >&2
  echo "Common Jetson path: /usr/src/tensorrt/bin/trtexec" >&2
  echo "Check TensorRT installation with: dpkg -l | grep -i tensorrt" >&2
  exit 1
fi

mkdir -p "$(dirname "${ENGINE_PATH}")"

ARGS=(
  "--onnx=${ONNX_PATH}"
  "--saveEngine=${ENGINE_PATH}"
  "--fp16"
)

# TensorRT versions differ:
# - Older JetPack/TensorRT commonly use --workspace
# - Newer TensorRT versions prefer --memPoolSize=workspace:...
if "${TRTEXEC}" --help 2>&1 | grep -q -- "--memPoolSize"; then
  ARGS+=("--memPoolSize=workspace:${WORKSPACE_MB}MiB")
else
  ARGS+=("--workspace=${WORKSPACE_MB}")
fi

if [[ -n "${MIN_SHAPES}" || -n "${OPT_SHAPES}" || -n "${MAX_SHAPES}" ]]; then
  if [[ -z "${MIN_SHAPES}" || -z "${OPT_SHAPES}" || -z "${MAX_SHAPES}" ]]; then
    echo "Error: MIN_SHAPES, OPT_SHAPES and MAX_SHAPES must all be provided." >&2
    exit 1
  fi

  ARGS+=(
    "--minShapes=${MIN_SHAPES}"
    "--optShapes=${OPT_SHAPES}"
    "--maxShapes=${MAX_SHAPES}"
  )
fi

if [[ "${VERBOSE}" == "1" ]]; then
  ARGS+=("--verbose")
fi

if [[ -n "${EXTRA_ARGS}" ]]; then
  # Intentional word splitting so EXTRA_ARGS can contain multiple flags.
  # shellcheck disable=SC2206
  EXTRA_ARGS_ARRAY=(${EXTRA_ARGS})
  ARGS+=("${EXTRA_ARGS_ARRAY[@]}")
fi

echo "TensorRT executable : ${TRTEXEC}"
echo "Input ONNX          : ${ONNX_PATH}"
echo "Output engine       : ${ENGINE_PATH}"
echo "Workspace           : ${WORKSPACE_MB} MiB"
echo "Precision           : FP16"
echo

"${TRTEXEC}" "${ARGS[@]}"

echo
echo "Done: ${ENGINE_PATH}"
echo "Note: TensorRT engine files are tied to the Jetson/TensorRT/CUDA environment"
echo "that built them, so build and run the engine on the target Jetson Nano."
