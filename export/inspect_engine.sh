ChatGPT

viết cho t file bash để export từ onnx sang engine fp16 trên jetson nano đi

Đây là file bash:

Chạy như sau:

chmod +x onnx_to_fp16_engine.sh
./onnx_to_fp16_engine.sh model.onnx model_fp16.engine

Với model có input động:

MIN_SHAPES="images:1x3x640x640" \
OPT_SHAPES="images:1x3x640x640" \
MAX_SHAPES="images:4x3x640x640" \
./onnx_to_fp16_engine.sh model.onnx model_fp16.engine

Tăng workspace khi cần:

WORKSPACE_MB=2048 ./onnx_to_fp16_engine.sh model.onnx

Script tự dò trtexec, hỗ trợ cả cú pháp workspace của TensorRT cũ và mới, đồng thời build engine ở chế độ FP16. Engine nên được build trực tiếp trên Jetson Nano vì nó phụ thuộc phiên bản TensorRT, CUDA và phần cứng.

car4@ceec:~/Desktop/CAR3/export$ ./export_engine.sh ../model/twin_v1.onnx ../model/twin_v1.1.engine
TensorRT executable : /usr/src/tensorrt/bin/trtexec
Input ONNX          : ../model/twin_v1.onnx
Output engine       : ../model/twin_v1.1.engine
Workspace           : 1024 MiB
Precision           : FP16

&&&& RUNNING TensorRT.trtexec [TensorRT v8201] # /usr/src/tensorrt/bin/trtexec --onnx=../model/twin_v1.onnx --saveEngine=../model/twin_v1.1.engine --fp16 --workspace=1024
[07/13/2026-13:30:00] [I] === Model Options ===
[07/13/2026-13:30:00] [I] Format: ONNX
[07/13/2026-13:30:00] [I] Model: ../model/twin_v1.onnx
[07/13/2026-13:30:00] [I] Output:
[07/13/2026-13:30:00] [I] === Build Options ===
[07/13/2026-13:30:00] [I] Max batch: explicit batch
[07/13/2026-13:30:00] [I] Workspace: 1024 MiB
[07/13/2026-13:30:00] [I] minTiming: 1
[07/13/2026-13:30:00] [I] avgTiming: 8
[07/13/2026-13:30:00] [I] Precision: FP32+FP16
[07/13/2026-13:30:00] [I] Calibration: 
[07/13/2026-13:30:00] [I] Refit: Disabled
[07/13/2026-13:30:00] [I] Sparsity: Disabled
[07/13/2026-13:30:00] [I] Safe mode: Disabled
[07/13/2026-13:30:00] [I] DirectIO mode: Disabled
[07/13/2026-13:30:00] [I] Restricted mode: Disabled
[07/13/2026-13:30:00] [I] Save engine: ../model/twin_v1.1.engine
[07/13/2026-13:30:00] [I] Load engine: 
[07/13/2026-13:30:00] [I] Profiling verbosity: 0
[07/13/2026-13:30:00] [I] Tactic sources: Using default tactic sources
[07/13/2026-13:30:00] [I] timingCacheMode: local
[07/13/2026-13:30:00] [I] timingCacheFile: 
[07/13/2026-13:30:00] [I] Input(s)s format: fp32:CHW
[07/13/2026-13:30:00] [I] Output(s)s format: fp32:CHW
[07/13/2026-13:30:00] [I] Input build shapes: model
[07/13/2026-13:30:00] [I] Input calibration shapes: model
[07/13/2026-13:30:00] [I] === System Options ===
[07/13/2026-13:30:00] [I] Device: 0
[07/13/2026-13:30:00] [I] DLACore: 
[07/13/2026-13:30:00] [I] Plugins:
[07/13/2026-13:30:00] [I] === Inference Options ===
[07/13/2026-13:30:00] [I] Batch: Explicit
[07/13/2026-13:30:00] [I] Input inference shapes: model
[07/13/2026-13:30:00] [I] Iterations: 10
[07/13/2026-13:30:00] [I] Duration: 3s (+ 200ms warm up)
[07/13/2026-13:30:00] [I] Sleep time: 0ms
[07/13/2026-13:30:00] [I] Idle time: 0ms
[07/13/2026-13:30:00] [I] Streams: 1
[07/13/2026-13:30:00] [I] ExposeDMA: Disabled
[07/13/2026-13:30:00] [I] Data transfers: Enabled
[07/13/2026-13:30:00] [I] Spin-wait: Disabled
[07/13/2026-13:30:00] [I] Multithreading: Disabled
[07/13/2026-13:30:00] [I] CUDA Graph: Disabled
[07/13/2026-13:30:00] [I] Separate profiling: Disabled
[07/13/2026-13:30:00] [I] Time Deserialize: Disabled
[07/13/2026-13:30:00] [I] Time Refit: Disabled
[07/13/2026-13:30:00] [I] Skip inference: Disabled
[07/13/2026-13:30:00] [I] Inputs:
[07/13/2026-13:30:00] [I] === Reporting Options ===
[07/13/2026-13:30:00] [I] Verbose: Disabled
[07/13/2026-13:30:00] [I] Averages: 10 inferences
[07/13/2026-13:30:00] [I] Percentile: 99
[07/13/2026-13:30:00] [I] Dump refittable layers:Disabled
[07/13/2026-13:30:00] [I] Dump output: Disabled
[07/13/2026-13:30:00] [I] Profile: Disabled
[07/13/2026-13:30:00] [I] Export timing to JSON file: 
[07/13/2026-13:30:00] [I] Export output to JSON file: 
[07/13/2026-13:30:00] [I] Export profile to JSON file: 
[07/13/2026-13:30:00] [I] 
[07/13/2026-13:30:00] [I] === Device Information ===
[07/13/2026-13:30:00] [I] Selected Device: NVIDIA Tegra X1
[07/13/2026-13:30:00] [I] Compute Capability: 5.3
[07/13/2026-13:30:00] [I] SMs: 1
[07/13/2026-13:30:00] [I] Compute Clock Rate: 0.9216 GHz
[07/13/2026-13:30:00] [I] Device Global Memory: 3963 MiB
[07/13/2026-13:30:00] [I] Shared Memory per SM: 64 KiB
[07/13/2026-13:30:00] [I] Memory Bus Width: 64 bits (ECC disabled)
[07/13/2026-13:30:00] [I] Memory Clock Rate: 0.01275 GHz
[07/13/2026-13:30:00] [I] 
[07/13/2026-13:30:00] [I] TensorRT version: 8.2.1
[07/13/2026-13:30:04] [I] [TRT] [MemUsageChange] Init CUDA: CPU +229, GPU +0, now: CPU 248, GPU 3151 (MiB)
[07/13/2026-13:30:04] [I] [TRT] [MemUsageSnapshot] Begin constructing builder kernel library: CPU 248 MiB, GPU 3180 MiB
[07/13/2026-13:30:04] [I] [TRT] [MemUsageSnapshot] End constructing builder kernel library: CPU 278 MiB, GPU 3209 MiB
[07/13/2026-13:30:04] [I] Start parsing network model
[07/13/2026-13:30:04] [I] [TRT] ----------------------------------------------------------------
[07/13/2026-13:30:04] [I] [TRT] Input filename:   ../model/twin_v1.onnx
[07/13/2026-13:30:04] [I] [TRT] ONNX IR version:  0.0.10
[07/13/2026-13:30:04] [I] [TRT] Opset version:    18
[07/13/2026-13:30:04] [I] [TRT] Producer name:    pytorch
[07/13/2026-13:30:04] [I] [TRT] Producer version: 2.11.0+cu128
[07/13/2026-13:30:04] [I] [TRT] Domain:           
[07/13/2026-13:30:04] [I] [TRT] Model version:    0
[07/13/2026-13:30:04] [I] [TRT] Doc string:       
[07/13/2026-13:30:04] [I] [TRT] ----------------------------------------------------------------
[07/13/2026-13:30:04] [W] [TRT] onnx2trt_utils.cpp:366: Your ONNX model has been generated with INT64 weights, while TensorRT does not natively support INT64. Attempting to cast down to INT32.
[07/13/2026-13:30:04] [E] [TRT] ModelImporter.cpp:773: While parsing node number 82 [Reshape -> "view_4"]:
[07/13/2026-13:30:04] [E] [TRT] ModelImporter.cpp:774: --- Begin node ---
[07/13/2026-13:30:04] [E] [TRT] ModelImporter.cpp:775: input: "permute"
input: "val_296"
output: "view_4"
name: "node_Reshape_640"
op_type: "Reshape"
9 {
  1: "namespace"
  2: ": model.model.SingleLiteNetPlus/caam: model.model.CAAM/view_4: aten.view.default"
}
9 {
  1: "pkg.onnxscript.rewriter.rule_name"
  2: "ReshapeReshape"
}
9 {
  1: "pkg.torch.onnx.class_hierarchy"
  2: "[\'model.model.SingleLiteNetPlus\', \'model.model.CAAM\', \'aten.view.default\']"
}
9 {
  1: "pkg.torch.onnx.fx_node"
  2: "%view_4 : [num_users=1] = call_function[target=torch.ops.aten.view.default](args = (%view_1, [1, -1, 480, 16]), kwargs = {})"
}
9 {
  1: "pkg.torch.onnx.name_scopes"
  2: "[\'\', \'caam\', \'view_4\']"
}
9 {
  1: "pkg.torch.onnx.stack_trace"
  2: "File \"/content/drive/MyDrive/UCR2025_A_Khoi/model/model.py\", line 472, in forward\n    out_caam=self.caam(out_encoder)\n  File \"/content/drive/MyDrive/UCR2025_A_Khoi/model/model.py\", line 97, in forward\n    cam = cam.view(B, -1, rH*rW, K) # [B, bin_num_h * bin_num_w, rH * rW, K]"
}

[07/13/2026-13:30:04] [E] [TRT] ModelImporter.cpp:776: --- End node ---
[07/13/2026-13:30:04] [E] [TRT] ModelImporter.cpp:779: ERROR: ModelImporter.cpp:162 In function parseGraph:
[6] Invalid Node - node_Reshape_640
Attribute not found: allowzero
[07/13/2026-13:30:04] [E] Failed to parse onnx file
[07/13/2026-13:30:04] [I] Finish parsing network model
[07/13/2026-13:30:04] [E] Parsing model failed
[07/13/2026-13:30:04] [E] Failed to create engine from model.
[07/13/2026-13:30:04] [E] Engine set up failed
&&&& FAILED TensorRT.trtexec [TensorRT v8201] # /usr/src/tensorrt/bin/trtexec --onnx=../model/twin_v1.onnx --saveEngine=../model/twin_v1.1.engine --fp16 --workspace=1024

Lỗi chính là ONNX opset 18 không tương thích tốt với ONNX parser của TensorRT 8.2.1 trên Jetson Nano, cụ thể tại node:

Reshape -> view_4
Attribute not found: allowzero

allowzero được bổ sung vào schema Reshape từ ONNX opset 14. Model của bạn dùng opset 18 nhưng node không ghi rõ thuộc tính này; parser TensorRT 8.2.1 lại cố đọc nó và fail. Mặc định của allowzero là 0.
Cách nên dùng: export lại ONNX với opset 13

Trong code export PyTorch, sửa thành:

import torch

model.eval()

dummy_input = torch.randn(1, 3, 480, 640).cuda()

torch.onnx.export(
    model,
    dummy_input,
    "twin_v1_opset13.onnx",
    export_params=True,
    opset_version=13,
    do_constant_folding=True,
    input_names=["input"],
    output_names=["output"],
    dynamic_axes=None,
    dynamo=False,
)

Thay kích thước dummy_input và tên output đúng theo model của bạn.

PyTorch cho phép chọn opset_version theo phiên bản mà backend đích hỗ trợ; với TensorRT cũ, nên chủ động export opset thấp hơn thay vì dùng opset mặc định mới.

Sau đó build lại:

./export_engine.sh \
    ../model/twin_v1_opset13.onnx \
    ../model/twin_v1_opset13_fp16.engine

Cách nhanh: vá trực tiếp file ONNX hiện tại

Vì node lỗi đang reshape thành:

[1, -1, 480, 16]

không có dimension 0, thêm allowzero=0 sẽ giữ nguyên hành vi.

Tạo file fix_allowzero.py:

#!/usr/bin/env python3

import argparse
import onnx


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Add allowzero=0 to ONNX Reshape nodes."
    )
    parser.add_argument("input", help="Input ONNX model")
    parser.add_argument("output", help="Output patched ONNX model")
    args = parser.parse_args()

    model = onnx.load(args.input)

    patched = 0

    for node in model.graph.node:
        if node.op_type != "Reshape":
            continue

        has_allowzero = any(attr.name == "allowzero" for attr in node.attribute)

        if not has_allowzero:
            node.attribute.append(
                onnx.helper.make_attribute("allowzero", 0)
            )
            patched += 1

    onnx.checker.check_model(model)
    onnx.save(model, args.output)

    print(f"Patched {patched} Reshape node(s)")
    print(f"Saved to: {args.output}")


if __name__ == "__main__":
    main()

Chạy trên máy đang có Python và package ONNX:

pip install onnx
python3 fix_allowzero.py \
    twin_v1.onnx \
    twin_v1_trt82.onnx

Copy model đã vá sang Nano rồi build:

./export_engine.sh \
    ../model/twin_v1_trt82.onnx \
    ../model/twin_v1.1.engine

Kiểm tra trước khi build

python3 - <<'PY'
import onnx

path = "../model/twin_v1_trt82.onnx"
model = onnx.load(path)

print("IR version:", model.ir_version)
print("Opsets:", [(x.domain or "ai.onnx", x.version) for x in model.opset_import])

for i, node in enumerate(model.graph.node):
    if node.op_type == "Reshape":
        attrs = {
            attr.name: onnx.helper.get_attribute_value(attr)
            for attr in node.attribute
        }
        print(i, node.name, attrs)
PY

Bạn cần thấy các node Reshape có:

{'allowzero': 0}

Các dòng khác trong log không phải lỗi

Your ONNX model has been generated with INT64 weights...

Đây chỉ là cảnh báo TensorRT cast INT64 xuống INT32.

Precision: FP32+FP16

Cũng bình thường. --fp16 cho phép TensorRT chọn FP16 ở layer phù hợp, không có nghĩa toàn bộ graph và I/O bắt buộc FP16.

Input(s) format: fp32:CHW
Output(s) format: fp32:CHW

Input/output vẫn FP32, còn tính toán bên trong có thể chạy FP16.

Thứ tự khuyến nghị: export lại với opset_version=13 trước; chỉ dùng script vá allowzero khi không thuận tiện export lại model.

viết bash hoặc file python in ra các thông tin quan trọng của file.engine nữa

Mình làm sẵn cả bản Python và Bash:

Chép cả hai file vào cùng thư mục trên Jetson rồi chạy:

chmod +x inspect_engine.py inspect_engine.sh

./inspect_engine.sh ../model/twin_v1.1.engine

Script sẽ in và lưu các thông tin quan trọng:

    TensorRT version

    Kích thước file và SHA256

    Số layer

    Số optimization profile

    Device memory cần dùng

    Input/output name

    Dtype

    Static hoặc dynamic shape

    Min/opt/max shape của từng profile

    Binding format

    Layer information nếu TensorRT hỗ trợ

    Log chi tiết từ trtexec

Mặc định report được lưu tại:

engine_report/
├── twin_v1.1_info.txt
├── twin_v1.1_info.json
├── twin_v1.1_layers.json
└── twin_v1.1_trtexec.log

Chỉ dùng Python:

python3 inspect_engine.py ../model/twin_v1.1.engine

In thêm layer:

python3 inspect_engine.py \
    ../model/twin_v1.1.engine \
    --layers

Xuất JSON:

python3 inspect_engine.py \
    ../model/twin_v1.1.engine \
    --layers \
    --json twin_v1.1_info.json

Engine phải được inspect trên môi trường TensorRT tương thích với môi trường đã build nó; nếu khác phiên bản TensorRT, CUDA hoặc GPU thì deserialize_cuda_engine() có thể thất bại. trtexec cũng hỗ trợ --loadEngine, --dumpLayerInfo và --exportLayerInfo để đọc thông tin engine đã build.

in ra k cần lưu, viết 1 file .sh đi

File .sh chỉ in ra terminal, không lưu gì:

Chạy:

chmod +x inspect_engine.sh
./inspect_engine.sh ../model/twin_v1.1.engine

In thêm thông tin layer:

./inspect_engine.sh ../model/twin_v1.1.engine --layers

Script hỗ trợ TensorRT 8.2 trên Jetson Nano và sẽ in:

    TensorRT version

    Kích thước file, SHA256

    Số layer

    Device memory

    Input/output name

    Dtype

    Shape

    Dynamic shape

    Optimization profile min/opt/max

    Binding format

    Layer information khi truyền --layers


Library
/inspect_engine.sh

#!/usr/bin/env bash
set -euo pipefail

# Inspect TensorRT .engine and print important information to terminal only.
#
# Usage:
#   ./inspect_engine.sh model.engine
#   ./inspect_engine.sh model.engine --layers

ENGINE_PATH="${1:-}"
SHOW_LAYERS="${2:-}"

if [[ -z "${ENGINE_PATH}" ]]; then
  echo "Usage: $0 <model.engine> [--layers]" >&2
  exit 1
fi

if [[ ! -f "${ENGINE_PATH}" ]]; then
  echo "Error: engine file not found: ${ENGINE_PATH}" >&2
  exit 1
fi

python3 - "${ENGINE_PATH}" "${SHOW_LAYERS}" <<'PY'
import hashlib
import os
import platform
import sys

engine_path = sys.argv[1]
show_layers = len(sys.argv) > 2 and sys.argv[2] == "--layers"

try:
    import tensorrt as trt
except ImportError:
    print("Error: cannot import Python module 'tensorrt'.", file=sys.stderr)
    print("Run this script with the JetPack/TensorRT Python environment.", file=sys.stderr)
    sys.exit(2)


def human_bytes(value):
    units = ("B", "KiB", "MiB", "GiB")
    size = float(value)
    for unit in units:
        if size < 1024 or unit == units[-1]:
            return f"{size:.2f} {unit}"
        size /= 1024


def dims_to_list(dims):
    try:
        return [int(x) for x in dims]
    except Exception:
        return []


def safe_call(func, default=None):
    try:
        return func()
    except Exception:
        return default


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


logger = trt.Logger(trt.Logger.WARNING)

with open(engine_path, "rb") as f:
    engine_data = f.read()

runtime = trt.Runtime(logger)
engine = runtime.deserialize_cuda_engine(engine_data)

if engine is None:
    print("Error: TensorRT cannot deserialize this engine.", file=sys.stderr)
    print(
        "The engine may have been built with a different TensorRT, CUDA, "
        "JetPack, or GPU environment.",
        file=sys.stderr,
    )
    sys.exit(3)

file_size = os.path.getsize(engine_path)
num_profiles = getattr(engine, "num_optimization_profiles", 1) or 1

print("=" * 72)
print("TENSORRT ENGINE INFORMATION")
print("=" * 72)
print(f"File                 : {os.path.abspath(engine_path)}")
print(f"File size            : {human_bytes(file_size)}")
print(f"SHA256               : {sha256_file(engine_path)}")
print(f"TensorRT version     : {getattr(trt, '__version__', 'unknown')}")
print(f"Python version       : {platform.python_version()}")
print(f"Platform             : {platform.platform()}")
print(f"Engine name          : {getattr(engine, 'name', '') or '(empty)'}")
print(f"Layers               : {getattr(engine, 'num_layers', 'unknown')}")
print(f"Optimization profiles: {num_profiles}")

device_memory = getattr(engine, "device_memory_size", None)
if device_memory is not None:
    print(f"Device memory        : {human_bytes(device_memory)}")

if hasattr(engine, "has_implicit_batch_dimension"):
    print(f"Implicit batch       : {engine.has_implicit_batch_dimension}")

if hasattr(engine, "max_batch_size"):
    print(f"Max batch size       : {engine.max_batch_size}")

if hasattr(engine, "refittable"):
    print(f"Refittable           : {engine.refittable}")

print()
print("=" * 72)
print("INPUT / OUTPUT")
print("=" * 72)

# TensorRT 10.x API
if hasattr(engine, "num_io_tensors"):
    for index in range(engine.num_io_tensors):
        name = engine.get_tensor_name(index)
        mode = str(engine.get_tensor_mode(name))
        dtype = str(engine.get_tensor_dtype(name))
        shape = dims_to_list(engine.get_tensor_shape(name))

        print(f"[{index}] {mode}  {name}")
        print(f"    dtype        : {dtype}")
        print(f"    engine shape : {shape}")
        print(f"    dynamic      : {any(dim < 0 for dim in shape)}")

        for profile_index in range(num_profiles):
            profile = safe_call(
                lambda n=name, p=profile_index:
                    engine.get_tensor_profile_shape(n, p)
            )
            if profile:
                print(
                    f"    profile {profile_index}  : "
                    f"min={dims_to_list(profile[0])}  "
                    f"opt={dims_to_list(profile[1])}  "
                    f"max={dims_to_list(profile[2])}"
                )

# TensorRT 8.x API, used by Jetson Nano TensorRT 8.2
else:
    num_bindings = engine.num_bindings
    bindings_per_profile = num_bindings // num_profiles

    for index in range(bindings_per_profile):
        name = engine.get_binding_name(index)
        is_input = engine.binding_is_input(index)
        mode = "INPUT" if is_input else "OUTPUT"
        dtype = str(engine.get_binding_dtype(index))
        shape = dims_to_list(engine.get_binding_shape(index))

        print(f"[{index}] {mode}  {name}")
        print(f"    dtype        : {dtype}")
        print(f"    engine shape : {shape}")
        print(f"    dynamic      : {any(dim < 0 for dim in shape)}")

        binding_format = safe_call(
            lambda i=index: str(engine.get_binding_format(i))
        )
        format_desc = safe_call(
            lambda i=index: engine.get_binding_format_desc(i)
        )
        is_shape = safe_call(
            lambda i=index: bool(engine.is_shape_binding(i)), False
        )
        is_execution = safe_call(
            lambda i=index: bool(engine.is_execution_binding(i)), True
        )

        print(f"    shape binding: {is_shape}")
        print(f"    execution    : {is_execution}")

        if binding_format:
            print(f"    format       : {binding_format}")
        if format_desc:
            print(f"    format detail: {format_desc}")

        if is_input:
            for profile_index in range(num_profiles):
                profile = safe_call(
                    lambda p=profile_index, i=index:
                        engine.get_profile_shape(p, i)
                )
                if profile:
                    print(
                        f"    profile {profile_index}  : "
                        f"min={dims_to_list(profile[0])}  "
                        f"opt={dims_to_list(profile[1])}  "
                        f"max={dims_to_list(profile[2])}"
                    )

if show_layers:
    print()
    print("=" * 72)
    print("LAYER INFORMATION")
    print("=" * 72)

    if not hasattr(engine, "create_engine_inspector"):
        print("EngineInspector is not supported by this TensorRT version.")
    else:
        try:
            inspector = engine.create_engine_inspector()

            if hasattr(trt.LayerInformationFormat, "ONELINE"):
                info_format = trt.LayerInformationFormat.ONELINE
            else:
                info_format = trt.LayerInformationFormat.JSON

            print(inspector.get_engine_information(info_format))
        except Exception as exc:
            print(f"Cannot read layer information: {exc}")
PY

