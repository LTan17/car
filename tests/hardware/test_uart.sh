#!/usr/bin/env bash

PORT="/dev/ttyTHS1"
BAUD="115200"

# Cấu hình UART: 115200 baud, 8 data bits, no parity, 1 stop bit.
# raw: đọc dữ liệu nguyên bản, không tự biến đổi ký tự.
stty -F "$PORT" "$BAUD" cs8 -cstopb -parenb raw -echo

# Xóa dữ liệu cũ còn trong bộ đệm.
timeout 0.1 cat "$PORT" >/dev/null 2>&1 || true

# Gửi chuỗi N0 ? kèm ký tự xuống dòng.
printf 'N0 ?\n' > "$PORT"

# Đọc phản hồi trong tối đa 2 giây.
echo "Response:"
timeout 2 cat "$PORT"