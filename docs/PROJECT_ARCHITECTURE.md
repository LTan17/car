# PROJECT_ARCHITECTURE_FINAL_V4.md

## 1. Phạm vi và quyết định đã chốt

Project xe tự hành chạy C++ trên Jetson Nano, sử dụng:

- Camera CSI.
- TensorRT Lane model.
- TensorRT Sign model.
- BNO055.
- Motor qua UART.
- Servo qua PCA9685/I²C.
- OLED SH1106/I²C.

Các quyết định cố định:

```text
CameraThread:        50 Hz
SensorThread/BNO:    50 Hz
ControlThread:       50 Hz
LaneThread:          chạy liên tục trên frame mới nhất
SignThread:          infer xong, nghỉ 20 ms rồi lấy frame mới nhất
ActuatorThread:      event-driven, không có watchdog
SystemMonitorThread: mỗi 5 giây
UIThread:            5–10 Hz
```

Ưu tiên điều khiển:

```text
EmergencyStop > Sign/Maneuver > LaneFollowing
```

Chỉ `VehicleController` được tạo lệnh cuối cùng.

---

## 2. Cấu trúc thư mục

```text
project/
├── src/
│   ├── hardware/
│   │   ├── Camera.h/.cpp
│   │   ├── I2CBus.h/.cpp
│   │   ├── Motor.h/.cpp
│   │   ├── Servo.h/.cpp
│   │   └── SH1106.h/.cpp
│   │
│   ├── sensor/
│   │   └── BNO055.h/.cpp
│   │
│   ├── perception/
│   │   ├── LanePerception.h/.cpp
│   │   └── SignPerception.h/.cpp
│   │
│   ├── control/
│   │   ├── VehicleController.h/.cpp
│   │   ├── LaneController.h/.cpp
│   │   ├── ManeuverController.h/.cpp
│   │   └── ControlTypes.h
│   │
│   ├── app/
│   │   ├── App.h/.cpp
│   │   ├── UI.h/.cpp
│   │   └── SystemMonitor.h/.cpp
│   │
│   ├── common/
│   │   ├── Config.h
│   │   ├── Logger.h/.cpp
│   │   ├── SharedChannels.h
│   │   └── Types.h
│   │
│   └── main.cpp
│
├── model/
│   ├── twin_v1.1.engine
│   └── sign-yolov5n_v1.1.engine
│
├── docs/
│   └── PROJECT_ARCHITECTURE_FINAL_V4.md
│
└── CMakeLists.txt
```

Không cần `Perception` base class vì Lane và Sign không có chung kiểu output và không cần gọi đa hình.

Không tạo `CommonPreprocess` class riêng. Camera chỉ chuẩn bị frame chung; preprocess tensor nằm trong từng model.

---

## 3. Trách nhiệm chính

| Thành phần | Trách nhiệm |
|---|---|
| `App` | Init, kiểm tra dependency, tạo thread, shutdown |
| `Camera` | Mở pipeline và đọc frame |
| `I2CBus` | Sở hữu bus I²C và mutex chung |
| `LanePerception` | Lane preprocess, TensorRT inference, postprocess |
| `SignPerception` | Sign preprocess, TensorRT inference, postprocess |
| `VehicleController` | Giữ behavior state và chọn controller |
| `LaneController` | Sinh command bám lane |
| `ManeuverController` | Sinh command maneuver theo time/yaw |
| `ActuatorThread` | Thực thi Motor + Servo từ cùng một command |
| `Logger` | Lọc theo `SetLevel()`, format và xuất log |
| `SystemMonitor` | Đọc tegrastats mỗi 5 giây |
| `UI` | Hiển thị trạng thái và SystemStats lên OLED |

---

## 4. Kiểu dữ liệu và đơn vị

### 4.1 Frame

```text
Frame {
    image: BGR uint8, 640×384
    frameId
    timestamp: steady_clock
}
```

Frame đã publish là bất biến.

### 4.2 LaneResult

```text
LaneResult {
    version
    frameId
    timestamp
    valid
    mask/payload
}
```

### 4.3 SignResult

```text
SignResult {
    version
    frameId
    timestamp
    detections
}
```

`SignResult` chỉ là output model. Việc có được dùng để chuyển behavior hay không do một hàm xác nhận riêng quyết định.

```text
IsValidSign(SignResult) -> bool
```

Nội dung hàm này được để trống để bổ sung sau.

### 4.4 BNO055Result

```text
BNO055Result {
    version
    timestamp
    valid
    yawDeg
    pitchDeg
    rollDeg
}
```

Quy ước yaw:

```text
0° <= yaw < 360°
```

Khi tính chênh lệch yaw phải xử lý vòng 0°/360°.

### 4.5 ControlCommand

```text
ControlCommand {
    speedCmPerSec
    steeringDeg
    version
    timestamp
}
```

Quy ước:

```text
speed:     cm/s
steering:  độ
steering > 0: rẽ phải
steering < 0: rẽ trái
steering = 0: đi thẳng
```

Mọi timestamp phục vụ timeout và điều khiển dùng `steady_clock`.

### 4.6 So sánh ID/version có wrap-around

`frameId` và các biến `version` dùng `uint32_t` và được phép quay về `0` sau `UINT32_MAX`.

Không so sánh mới/cũ bằng:

```text
a > b
```

Phải dùng phép so sánh wrap-aware tương đương:

```cpp
bool IsNewer(uint32_t a, uint32_t b)
{
    return static_cast<int32_t>(a - b) > 0;
}
```

Quy ước này hợp lệ khi khoảng cách giữa hai giá trị đang so sánh nhỏ hơn `2^31`, điều luôn đúng với pool 4 frame và các latest-result channel.

Khi tìm frame mới nhất hoặc cũ nhất trong pool cũng phải dùng cùng quy tắc wrap-aware, không dùng `std::max`, `std::min` hoặc so sánh số nguyên trực tiếp.

---

## 5. Camera và quyền sở hữu frame

### 5.1 Pipeline đầu vào

Pipeline camera hiện tại đã xuất:

```text
640×384
BGR
appsink drop=true
max-buffers=1
```

`CameraThread` chạy mục tiêu 50 Hz.

Camera chỉ làm:

```text
chọn slot Free cũ nhất
reserve slot cho Camera
capture trực tiếp vào slot
kiểm tra frame hợp lệ
gắn frameId
gắn timestamp
trả slot về Free
notify LaneThread và SignThread
```

Camera không làm BGR→RGB, normalize hoặc chuyển CHW.

Lý do: Camera chạy 50 Hz nhưng model chỉ sử dụng một phần frame. Làm preprocess tensor cho mọi frame camera sẽ lãng phí.

### 5.2 Pool cố định 4 frame

Dùng đúng 4 slot ảnh được cấp phát trước:

```text
FramePool[4]
```

Mỗi slot có một owner duy nhất:

```text
Free
Camera
Lane
Sign
```

Không có trường hợp Lane và Sign cùng giữ một slot.

#### Lane chọn frame

Dưới `framePoolMutex`:

```text
1. Tìm slot Free có frameId mới nhất theo so sánh wrap-aware.
2. Slot đó phải mới hơn lastLaneFrameId.
3. Đổi owner: Free → Lane.
4. Nhả mutex.
5. Preprocess và infer ngoài mutex.
6. Xử lý xong thì đổi owner: Lane → Free.
```

Lane không cần kiểm tra “slot có đang do Lane giữ hay không”, vì chỉ có một LaneThread và nó đã thả slot cũ trước khi chọn lượt tiếp theo.

#### Sign chọn frame

Dưới `framePoolMutex`:

```text
1. Tìm slot Free có frameId mới nhất theo so sánh wrap-aware.
2. Slot đó phải mới hơn lastSignFrameId.
3. Đổi owner: Free → Sign.
4. Nhả mutex.
5. Preprocess và infer ngoài mutex.
6. Xử lý xong thì đổi owner: Sign → Free.
```

Vì Lane hoặc Sign đổi owner ngay trong cùng critical section chọn slot, hai model không thể chọn cùng một frame.

#### Camera chọn slot

Dưới `framePoolMutex`:

```text
1. Chỉ xét slot Free.
2. Trong các slot Free hợp lệ, chọn slot có frameId cũ nhất theo so sánh wrap-aware.
3. Nếu có slot chưa từng ghi (`valid = false`) thì ưu tiên slot đó.
4. Đổi owner: Free → Camera.
5. Nhả mutex.
6. Camera ghi ảnh vào slot.
7. Gắn frameId và timestamp mới.
8. Đổi owner: Camera → Free.
9. Notify frameCv.
```

Camera không giữ mutex trong lúc `VideoCapture::read()`.

Với 4 slot và chỉ hai consumer:

```text
tối đa 1 slot do Lane giữ
tối đa 1 slot do Sign giữ
tối đa 1 slot do Camera đang ghi
```

Do đó theo đúng invariant luôn còn ít nhất một slot `Free`. Pool không phải queue; frame cũ không bắt buộc phải được xử lý.

#### Không xử lý lại cùng frame

Mỗi model giữ ID gần nhất đã xử lý:

```text
lastLaneFrameId
lastSignFrameId
```

Nếu frame mới nhất đang `Free` chính là frame model đó vừa infer xong, hoặc không có frame nào mới hơn:

```text
không infer lại
ngủ 20 ms
sau đó kiểm tra pool lại
```

Riêng Sign vẫn giữ chính sách đã chốt: sau mỗi lần infer phải nghỉ tối thiểu 20 ms trước lần infer tiếp theo.

Mục tiêu:

```text
không clone ảnh cho Lane hoặc Sign
không ghi đè slot đang được sử dụng
Lane và Sign không infer cùng một frame
không infer lặp lại frame cũ
không queue ảnh
không cấp phát cv::Mat liên tục
độ trễ thấp
```

---

## 6. Preprocess chinh xac theo code hien tai

### 6.1 Lane preprocess

Input model:

```text
1x3x384x640
```

Quy trinh hien tai trong `TensorRTSegmentor::Preprocess()`:

```text
1. Kiem tra anh khong rong.
2. Kiem tra anh la CV_8UC3.
3. Neu anh chua phai 640x384:
       resize 640x384 bang INTER_LINEAR.
   Binh thuong buoc nay duoc bo qua vi camera xuat 640x384.
4. BGR -> RGB bang cv::cvtColor().
5. Convert uint8 -> float32 va nhan 1/255.
6. Split RGB HWC vao pinned host_input theo planar RGB/CHW.
```

Lane hien tai van tao buffer RGB float trung gian va co chia 255. Khong dung mean-subtraction trong code hien tai.

### 6.2 Sign preprocess

Input model:

```text
1x3x640x640
```

Quy trinh hien tai trong `SignDetector::detect()`:

```text
1. Kiem tra anh khong rong.
2. Dung cv::dnn::blobFromImage():
       scale = 1/255
       size = 640x640
       mean = none
       swapRB = true
       crop = false
       output = CV_32F
3. blobFromImage tra ve NCHW RGB [1, 3, 640, 640].
4. memcpy blob vao pinned host_input cua Sign.
```

Sign khong duoc sua truc tiep frame trong pool. Neu can ve bbox de debug, ve len anh annotated rieng cho DisplayThread.

### 6.3 Phan dung chung thuc te

Phan dung chung chi la:

```text
camera pipeline dua anh ve 640x384 BGR
validate frame
frameId
timestamp
immutable publication
```

Khong co tensor preprocess chung giua Lane va Sign vi:

- kich thuoc input khac nhau;
- Sign resize ve 640x640;
- ca Lane va Sign hien deu scale 1/255;
- Sign dung `blobFromImage`, Lane dung `cvtColor` + `convertTo` + `split`;
- Sign co the tao anh annotated rieng de debug, nhung khong mutate frame pool.

---

## 7. TensorRT và CUDA

Hai model được load một lần trong `App::Init()`.

Mỗi model có riêng:

```text
engine
execution context
CUDA stream
host input/output
device input/output
preprocess buffer
postprocess buffer
```

TensorRT runtime có thể dùng chung qua `TRTShared`, nhưng:

- không dùng chung context;
- không dùng chung CUDA stream;
- không dùng chung input/output buffer;
- không destroy shared runtime trong destructor của Lane/Sign.

Lane và Sign có thể infer đồng thời. FPS phải được đo lại khi hai model cùng chạy vì chúng dùng chung GPU và memory bandwidth.

---

## 8. Thread architecture

### 8.1 CameraThread — 50 Hz

```text
sleep_until chu kỳ 20 ms
reserve oldest Free slot: owner = Camera
capture trực tiếp vào slot
validate
tăng frameId theo uint32_t, cho phép wrap về 0
gắn timestamp
owner = Free
notify frameCv
```

Camera không tạo queue và không ghi vào slot có owner khác `Free`.

### 8.2 LaneThread

```text
lock framePoolMutex
tìm newest Free frame mới hơn lastLaneFrameId
nếu có:
    owner = Lane
unlock

Lane preprocess
Lane inference
Lane postprocess
publish LaneResult mới

lock framePoolMutex
owner = Free
lastLaneFrameId = frameId vừa xử lý
unlock
```

Nếu không có frame mới hơn `lastLaneFrameId`, Lane ngủ 20 ms rồi kiểm tra lại. Lane không infer lại cùng một frame.

### 8.3 SignThread

```text
lock framePoolMutex
tìm newest Free frame mới hơn lastSignFrameId
nếu có:
    owner = Sign
unlock

Sign preprocess
Sign inference
Sign postprocess
publish SignResult mới

lock framePoolMutex
owner = Free
lastSignFrameId = frameId vừa xử lý
unlock

nghỉ tối thiểu 20 ms
```

Sau thời gian nghỉ, nếu vẫn không có frame mới hơn `lastSignFrameId`, Sign tiếp tục ngủ 20 ms và kiểm tra lại.

Sign không phụ thuộc số lượt Lane. Chu kỳ nhỏ nhất:

```text
sign period >= sign preprocess + inference + postprocess + 20 ms
```

### 8.4 SensorThread — 50 Hz

```text
mỗi 20 ms đọc BNO055
publish BNO055Result
```

### 8.5 ControlThread — cố định 50 Hz

Control chạy mỗi 20 ms bằng `sleep_until()`.

Mỗi tick:

```text
1. kiểm tra emergency
2. snapshot version LaneResult
3. snapshot version SignResult
4. snapshot version BNO055Result
5. kiểm tra timeout/state transition
6. chỉ xử lý result có version mới
7. chỉ publish ControlCommand khi:
       có result mới làm thay đổi/quyết định command;
       hoặc timed state transition làm command thay đổi
8. nếu không có việc thì ngủ đến tick tiếp theo
```

Control không được Lane/Sign đánh thức. Nó polling version ở tần số cố định 50 Hz.

Control không publish heartbeat và không publish lại command cũ chỉ để giữ Actuator sống.

### 8.6 ActuatorThread — event-driven, không watchdog

```text
chờ commandCv
có ControlCommand version mới
snapshot command
Motor.SetSpeed(speedCmPerSec)
Servo.SetAngle(steeringDeg)
chờ tiếp
```

Không có command mới thì giữ trạng thái phần cứng hiện tại và tiếp tục chờ.

Motor và Servo luôn nhận giá trị từ cùng một version command.

### 8.7 SystemMonitorThread — mỗi 5 giây

Khởi động `tegrastats` một lần hoặc đọc nguồn tương đương.

Publish:

```text
EMC percent
GPU percent
RAM used/total
CPU/GPU temperature
version
timestamp
```

Lỗi SystemMonitor được log `ERROR`, tắt monitor và không dừng xe.

### 8.8 UIThread — 5–10 Hz

UI đọc snapshot trạng thái và số liệu monitor mới nhất rồi cập nhật OLED.

Lỗi UI/OLED được log `ERROR`, tắt UI và không dừng xe.

---

## 9. Behavior và Maneuver

Các state:

```text
LaneFollowing
ApproachTurn
ExecuteTurn
RecoverLane
Stop
```

### LaneFollowing

- Chỉ xử lý `LaneResult.version` mới.
- `LaneController` sinh speed và steering.
- Nếu không có LaneResult mới, không publish command mới.

### Sign

- Mỗi `SignResult` mới được đưa qua `IsValidSign()`.
- Chỉ khi hàm trả `true` thì Sign được phép chuyển behavior.
- Nội dung xác nhận sign sẽ được bổ sung sau.
- Sign có ưu tiên cao hơn Lane.

### ApproachTurn

Kết thúc bằng timeout cấu hình.

### ExecuteTurn

Kết thúc khi:

```text
yaw delta đạt mục tiêu
hoặc timeout an toàn
```

### RecoverLane

RecoverLane không kiểm tra lane hợp lệ.

```text
vào RecoverLane
→ chạy command recover
→ chờ recoverTimeoutMs do người dùng cấu hình
→ hết timeout
→ chuyển thẳng về LaneFollowing
```

Không dùng số frame lane hợp lệ để thoát RecoverLane.

---

## 10. Shared channels và mutex

Không dùng một mutex toàn cục cho mọi dữ liệu.

### 10.1 Atomic flags

```text
running
emergencyStop
stopRequested
```

Dùng atomic.

### 10.2 FramePoolChannel

```text
framePoolMutex
frameCv
FrameSlot slots[4]
nextFrameId: uint32_t
```

`framePoolMutex` chỉ bảo vệ việc:

```text
chọn slot
đổi owner
đọc/ghi metadata
```

Không giữ mutex trong camera capture, preprocess, inference hoặc postprocess.

### 10.3 LaneChannel

```text
laneMutex
latestLaneResult
laneVersion
```

### 10.4 SignChannel

```text
signMutex
latestSignResult
signVersion
```

### 10.5 SensorChannel

```text
sensorMutex
latestBNO055Result
sensorVersion
```

### 10.6 CommandChannel

```text
commandMutex
commandCv
latestControlCommand
commandVersion
```

### 10.7 HealthChannel

```text
healthMutex
SystemHealth
fatal component
fatal message
```

### 10.8 MonitorChannel

```text
monitorMutex
latestSystemStats
monitorVersion
```

### 10.9 Control status

`BehaviorState` chỉ do ControlThread sửa.

Nếu UI cần đọc state, Control publish một `ControlStatus` snapshot qua mutex riêng. UI không đọc trực tiếp biến nội bộ của `VehicleController`.

### 10.10 I²C bus

```text
i2cMutex
```

Mutex này nằm trong `I2CBus` và được dùng chung bởi BNO055, PCA9685 và SH1106.

### 10.11 Logger

Logger có mutex riêng để các thread không ghi log xen dòng.

---

## 11. Startup và dependency

### 11.1 Thành phần bắt buộc

Các thành phần sau lỗi thì từ chối startup:

```text
Motor/UART
Servo/PCA9685
BNO055/IMU
Camera và test frame
Lane engine/context/buffer
Sign engine/context/buffer
```

Khi một thành phần bắt buộc lỗi:

```text
log FATAL
motor speed = 0
servo = safe angle
không đặt running = true
không tạo các thread phụ thuộc
App::Init() trả failure
```

Camera phải mở và đọc thử ít nhất một frame hợp lệ. Nếu camera lỗi thì LaneThread và SignThread không được tạo.

OLED/UI và SystemMonitor không bắt buộc:

```text
lỗi -> log ERROR
disable feature
xe vẫn có thể startup
```

### 11.2 Thứ tự init object

```text
1. Logger + Config + SharedChannels
2. I2CBus
3. Motor
4. Servo/PCA9685
5. OLED (optional)
6. BNO055
7. Camera + test frame
8. Lane model
9. Sign model
10. VehicleController
```

### 11.3 Thứ tự tạo thread

```text
1. SystemMonitorThread (optional)
2. UIThread (optional)
3. SensorThread
4. CameraThread
5. LaneThread
6. SignThread
7. ActuatorThread
8. ControlThread
```

Actuator được tạo trước Control để sẵn sàng nhận command đầu tiên.

Nếu tạo một thread thất bại:

- `App` đặt stopRequested;
- đánh thức các thread đã tạo;
- shutdown an toàn;
- join toàn bộ thread đã tạo thành công;
- từ chối startup.

### 11.4 Chính sách exception thread

Critical thread:

```text
Sensor
Camera
Lane
Sign
Control
Actuator
```

Exception trong critical thread:

```text
log FATAL
request emergency stop
shutdown toàn hệ thống
```

Non-critical thread:

```text
UI
SystemMonitor
```

Exception trong non-critical thread:

```text
log ERROR
disable thread/feature đó
không shutdown xe
```

---

## 12. Logging

Logger chỉ format, lọc và xuất log. Class/thread phát hiện sự kiện là bên gọi Logger.

Format:

```text
timestamp level component operation error-code message
```

Ví dụ:

```text
ERROR Camera read_frame code=-5 message="empty frame"
ERROR Motor uart_write code=EIO message="write failed"
WARN  BNO055 i2c_read code=EREMOTEIO retry=1/3
```

Chỉ dùng runtime level:

```text
Logger::SetLevel(Debug)
Logger::SetLevel(Info)
Logger::SetLevel(Warn)
Logger::SetLevel(Error)
Logger::SetLevel(Fatal)
Logger::SetLevel(Off)
```

Không dùng compile-time switch.

Khuyến nghị chạy xe:

```text
Info hoặc Warn
```

Không nên dùng `Off` khi chạy thật.

---

## 13. I²C dùng chung

```text
/dev/i2c-1
├── BNO055
├── PCA9685/Servo
└── SH1106
```

Địa chỉ phải không trùng.

Một transaction:

```text
lock i2cMutex
select slave address
read/write
unlock i2cMutex
```

Không giữ I²C mutex khi format OLED hoặc tính toán.

Tần số:

```text
BNO055: 50 Hz
Servo:  event-driven
OLED:   5–10 Hz
```

Lỗi:

```text
OLED lỗi:
    ERROR, disable UI, không dừng xe

BNO055 lỗi:
    FATAL, từ chối startup hoặc shutdown nếu đang chạy

PCA9685/Servo lỗi:
    FATAL, dừng xe

bus I²C treo:
    nếu ảnh hưởng BNO hoặc Servo -> FATAL
```

Nguồn servo tách khỏi nguồn 3.3 V Jetson và nối chung GND.

---

## 14. Camera/UART lỗi runtime

### Camera

```text
frame lỗi ngắn:
    WARN, retry

vượt ngưỡng lỗi liên tiếp hoặc pipeline chết:
    FATAL
    stopRequested = true
    motor = 0
    shutdown
```

Lane và Sign không được tiếp tục infer frame cũ vô hạn.

### UART Motor

Mọi write phải kiểm tra đủ số byte.

```text
write lỗi:
    ERROR + retry giới hạn

hết retry:
    FATAL
    stop xe
```

---

## 15. Shutdown an toàn

### 15.1 Bắt đầu shutdown

```text
1. stopRequested = true
2. emergencyStop = true
3. khóa Control không cho publish command bình thường mới
4. publish final stop command:
       speed = 0 cm/s
       steering = safe angle
5. notify commandCv
6. notify frameCv và mọi condition variable khác
```

Actuator xử lý final stop command, xác nhận đã đưa phần cứng về trạng thái an toàn rồi thoát.

### 15.2 Thứ tự join

```text
1. ActuatorThread
2. ControlThread
3. LaneThread
4. SignThread
5. CameraThread
6. SensorThread
7. UIThread
8. SystemMonitorThread
```

Chỉ join thread đã được tạo và `joinable()`.

### 15.3 Release resource

Sau khi join:

```text
TensorRT buffers
CUDA streams
execution contexts
engines
Camera
UART
I²C devices
OLED
```

Shared TensorRT runtime không bị destroy bởi Lane hoặc Sign.

---

## 16. SystemMonitor và OLED

SystemMonitor cập nhật mỗi:

```text
5000 ms
```

Dữ liệu:

```text
EMC_FREQ
GR3D/GPU
RAM
CPU temperature
GPU temperature
```

UI chỉ đọc snapshot đã publish. UI không tự chạy hoặc parse `tegrastats`.

Ví dụ OLED:

```text
GPU 72% T58C
EMC 43%
RAM 2.1/3.9G
LANE19 SIGN12
```

---

## 17. Các giá trị cố ý chưa chốt

Chỉ còn các mục sau được để cấu hình hoặc bổ sung sau:

```text
IsValidSign()
recoverTimeoutMs
ApproachTurn duration
ExecuteTurn target yaw
ExecuteTurn timeout
speed/steering cho từng maneuver state
camera/runtime stale thresholds
retry count cho UART/I²C/camera
safe steering angle
Logger initial level
```

Các giá trị này phải nằm trong `Config`, không hard-code rải rác.

---

## 18. Tóm tắt luồng

```text
Camera 50 Hz
→ ghi vào oldest Free slot trong pool 4 frame
→ Lane lấy newest Free frame mới hơn lastLaneFrameId
→ Sign lấy newest Free frame mới hơn lastSignFrameId
→ Lane và Sign không bao giờ giữ cùng slot
→ không có frame mới thì thread ngủ 20 ms
→ Sign luôn nghỉ tối thiểu 20 ms sau mỗi infer
→ LaneResult / SignResult

BNO055 50 Hz
→ BNO055Result

Control 50 Hz
→ chỉ xử lý version mới hoặc state timeout
→ publish command khi có quyết định mới

Actuator event-driven, không watchdog
→ Motor + Servo thực thi cùng một command

App
→ kiểm tra dependency
→ startup có thứ tự
→ log lỗi
→ shutdown và join an toàn
```

---

## 19. Ghi chu implementation hien tai

Các điểm đã chốt theo code hiện có:

```text
Lane engine: twin_v1.1.engine
Sign engine: sign-yolov5n_v1.1.engine
Lane preprocess: BGR -> RGB, float32, scale 1/255, CHW
Sign preprocess: blobFromImage 640x640, scale 1/255, swapRB=true
```

Runtime hiện tại có thêm `DisplayThread` optional để debug bằng OpenCV:

```text
Raw Camera
Lane Debug
Sign Debug
```

Khi chạy thật có thể tắt bằng `Config::enableDisplayThread = false`.

`ManeuverController` hiện chỉ là scaffold. Logic maneuver theo biển sẽ được hard-code sau khi có thông số cụ thể.
