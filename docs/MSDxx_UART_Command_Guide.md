
# MSD_XX UART Command Feature 

## Thông số UART

- Baudrate
  - C7=0 → 115200
  - C7=1 → 57600
  - C7=2 → 19200
- Data bits: 8
- Stop bits: 1
- Parity: None

## Cấu hình

- C5=1 → UART Network
- C6 → Address
- C7 → Baudrate
- Reset sau khi thay đổi.

# Help

```text
N0 ?
```

Hiển thị trợ giúp.

# Ghi tham số

```text
Nx $xxx=value
```

|Mã|Ý nghĩa|
|---|---|
|$001|Địa chỉ Driver|
|$002|Encoder Line|
|$003|Pulse/Rev|
|$004|Control Mode (0=Tuning,2=PID Position,3=PI Velocity,4=Smart Position,6=H-Bridge)|
|$005|Communication (0=Pulse/Dir,1=UART,3=Analog)|
|$006|Current Limit|
|$007|Follow Error|
|$008|Protection Enable|
|$009|UART Baudrate|
|$010|TEST Position|
|$011|TEST Velocity|
|$012|TEST Acceleration|
|$020-$028|PID Gains|
|$101|MCU Control (1=Save+Reset,2=Reset,3=Factory Reset)|

Ví dụ:

```text
N1 $006=3000
```

# Điều khiển chuyển động

```text
Nx pPos vVel aAcc
```

- p: vị trí tuyệt đối
- P: vị trí tương đối
- v: tốc độ
- a: gia tốc

Ví dụ:

```text
N1 p100 v50 a600
```

# H-Bridge

```text
Nx dDuty
```

Duty: -900..900.

# Operation Group

```text
Nx O [options]
```

|Option|Chức năng|
|---|---|
|K1/K0|Bật/Tắt ACK|
|T|Auto tuning|
|Mx|Đổi Control Mode|
|Dx|Đổi Communication Mode|
|S|Save|
|L|Lock/Pause|
|U|Unlock|
|r|Reset Position=0|
|R101|Reset Driver|
|C|Clear Error|
|G1|Đọc trạng thái 1 lần|
|G3|Stream 5Hz|
|G255|Đọc trạng thái 1 lần (random delay)|

# Địa chỉ

- N0 = Broadcast
- N1..N99 = Unicast

# Quy trình

1. C5=1
2. C6=Address
3. C7=Baudrate
4. Reset
5. Gửi lệnh ASCII kết thúc bằng `\n`
6. Nhận ACK nếu K1 bật.
