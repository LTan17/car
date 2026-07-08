import tensorrt as trt
import json
import sys
import os

# 1. Kiểm tra xem người dùng có truyền tham số vào không
if len(sys.argv) < 2:
    print("Cách dùng:")
    print(f"  python3 {sys.argv[0]} <duong_dan_file.engine>")
    sys.exit(1)

# 2. Lấy đường dẫn file từ tham số đầu tiên
engine_path = sys.argv[1]

# Kiểm tra xem file có tồn tại thật không
if not os.path.exists(engine_path):
    print(f"Lỗi: Không tìm thấy file engine tại đường dẫn: {engine_path}")
    sys.exit(1)

TRT_LOGGER = trt.Logger(trt.Logger.WARNING)
runtime = trt.Runtime(TRT_LOGGER)

print(f"Đang đọc và kiểm tra file: {engine_path} ...")

with open(engine_path, "rb") as f:
    engine = runtime.deserialize_cuda_engine(f.read())
    if engine is None:
        print("Không thể mở hoặc parse file engine!")
        sys.exit(1)

    inspector = engine.create_engine_inspector()
    # Lấy thông tin chi tiết các layer dưới dạng JSON string
    engine_info = inspector.get_engine_information(trt.LayerInformationFormat.JSON)
    
    # Parse thành mảng để duyệt
    data = json.loads(engine_info)
    
    print("\n" + "="*50)
    print(f"=== KIỂM TRA THÔNG SỐ ENGINE ===")
    print(f"File: {os.path.basename(engine_path)}")
    print(f"Tổng số layers: {len(data['Layers'])}")
    print("-" * 50)
    
    # Đếm số lượng layer chạy FP16 và FP32
    fp16_count = 0
    fp32_count = 0
    
    for layer in data['Layers']:
        # Tìm thuộc tính Precision hoặc DataType trong thông tin layer
        layer_str = json.dumps(layer).lower()
        
        if "khalf" in layer_str or "half" in layer_str:
            fp16_count += 1
        else:
            fp32_count += 1

    print(f"Số layer chạy FP16 (Half):  {fp16_count}")
    print(f"Số layer chạy FP32 (Float): {fp32_count}")
    print("-" * 50)
    
    if fp16_count > fp32_count:
        print("Kết luận: Mô hình chạy chủ yếu ở chế độ FP16!")
    else:
        print("Kết luận: Mô hình chạy chủ yếu ở chế độ FP32!")
    print("="*50 + "\n")
