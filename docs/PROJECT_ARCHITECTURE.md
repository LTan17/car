# PROJECT_ARCHITECTURE_FINAL_V4.md

## 1. Pháº¡m vi vÃ  quyáº¿t Ä‘á»‹nh Ä‘Ã£ chá»‘t

Project xe tá»± hÃ nh cháº¡y C++ trÃªn Jetson Nano, sá»­ dá»¥ng:

- Camera CSI.
- TensorRT Lane model.
- TensorRT Sign model.
- BNO055.
- Motor qua UART.
- Servo qua PCA9685/IÂ²C.
- OLED SH1106/IÂ²C.

CÃ¡c quyáº¿t Ä‘á»‹nh cá»‘ Ä‘á»‹nh:

```text
CameraThread:        50 Hz
SensorThread/BNO:    50 Hz
ControlThread:       50 Hz
LaneThread:          cháº¡y liÃªn tá»¥c trÃªn frame má»›i nháº¥t
SignThread:          infer xong, nghá»‰ 20 ms rá»“i láº¥y frame má»›i nháº¥t
ActuatorThread:      event-driven, khÃ´ng cÃ³ watchdog
SystemMonitorThread: má»—i 5 giÃ¢y
UIThread:            5â€“10 Hz
```

Æ¯u tiÃªn Ä‘iá»u khiá»ƒn:

```text
EmergencyStop > Sign/Maneuver > LaneFollowing
```

Chá»‰ `VehicleController` Ä‘Æ°á»£c táº¡o lá»‡nh cuá»‘i cÃ¹ng.

---

## 2. Cáº¥u trÃºc thÆ° má»¥c

```text
project/
â”œâ”€â”€ src/
â”‚   â”œâ”€â”€ hardware/
â”‚   â”‚   â”œâ”€â”€ Camera.h/.cpp
â”‚   â”‚   â”œâ”€â”€ I2CBus.h/.cpp
â”‚   â”‚   â”œâ”€â”€ Motor.h/.cpp
â”‚   â”‚   â”œâ”€â”€ Servo.h/.cpp
â”‚   â”‚   â””â”€â”€ SH1106.h/.cpp
â”‚   â”‚
â”‚   â”œâ”€â”€ sensor/
â”‚   â”‚   â””â”€â”€ BNO055.h/.cpp
â”‚   â”‚
â”‚   â”œâ”€â”€ perception/
â”‚   â”‚   â”œâ”€â”€ LanePerception.h/.cpp
â”‚   â”‚   â””â”€â”€ SignPerception.h/.cpp
â”‚   â”‚
â”‚   â”œâ”€â”€ control/
â”‚   â”‚   â”œâ”€â”€ VehicleController.h/.cpp
â”‚   â”‚   â”œâ”€â”€ LaneController.h/.cpp
â”‚   â”‚   â”œâ”€â”€ ManeuverController.h/.cpp
â”‚   â”‚   â””â”€â”€ ControlTypes.h
â”‚   â”‚
â”‚   â”œâ”€â”€ app/
â”‚   â”‚   â”œâ”€â”€ App.h/.cpp
â”‚   â”‚   â”œâ”€â”€ UI.h/.cpp
â”‚   â”‚   â””â”€â”€ SystemMonitor.h/.cpp
â”‚   â”‚
â”‚   â”œâ”€â”€ common/
â”‚   â”‚   â”œâ”€â”€ Config.h
â”‚   â”‚   â”œâ”€â”€ Logger.h/.cpp
â”‚   â”‚   â”œâ”€â”€ SharedChannels.h
â”‚   â”‚   â””â”€â”€ Types.h
â”‚   â”‚
â”‚   â””â”€â”€ main.cpp
â”‚
â”œâ”€â”€ model/
â”‚   â”œâ”€â”€ twin_v1.1.engine
â”‚   â””â”€â”€ sign-yolov5n_v1.1.engine
â”‚
â”œâ”€â”€ docs/
â”‚   â””â”€â”€ PROJECT_ARCHITECTURE_FINAL_V4.md
â”‚
â””â”€â”€ CMakeLists.txt
```

KhÃ´ng cáº§n `Perception` base class vÃ¬ Lane vÃ  Sign khÃ´ng cÃ³ chung kiá»ƒu output vÃ  khÃ´ng cáº§n gá»i Ä‘a hÃ¬nh.

KhÃ´ng táº¡o `CommonPreprocess` class riÃªng. Camera chá»‰ chuáº©n bá»‹ frame chung; preprocess tensor náº±m trong tá»«ng model.

---

## 3. TrÃ¡ch nhiá»‡m chÃ­nh

| ThÃ nh pháº§n | TrÃ¡ch nhiá»‡m |
|---|---|
| `App` | Init, kiá»ƒm tra dependency, táº¡o thread, shutdown |
| `Camera` | Má»Ÿ pipeline vÃ  Ä‘á»c frame |
| `I2CBus` | Sá»Ÿ há»¯u bus IÂ²C vÃ  mutex chung |
| `LanePerception` | Lane preprocess, TensorRT inference, postprocess |
| `SignPerception` | Sign preprocess, TensorRT inference, postprocess |
| `VehicleController` | Giá»¯ behavior state vÃ  chá»n controller |
| `LaneController` | Sinh command bÃ¡m lane |
| `ManeuverController` | Sinh command maneuver theo time/yaw |
| `ActuatorThread` | Thá»±c thi Motor + Servo tá»« cÃ¹ng má»™t command |
| `Logger` | Lá»c theo `SetLevel()`, format vÃ  xuáº¥t log |
| `SystemMonitor` | Äá»c tegrastats má»—i 5 giÃ¢y |
| `UI` | Hiá»ƒn thá»‹ tráº¡ng thÃ¡i vÃ  SystemStats lÃªn OLED |

---

## 4. Kiá»ƒu dá»¯ liá»‡u vÃ  Ä‘Æ¡n vá»‹

### 4.1 Frame

```text
Frame {
    image: BGR uint8, 640Ã—384
    frameId
    // no timestamp in current implementation
}
```

Frame Ä‘Ã£ publish lÃ  báº¥t biáº¿n.

### 4.2 LaneResult

```text
LaneResult {
    mask
}
```

LaneResult chi la payload mask. Version nam o LaneChannel de ControlThread biet co mask moi hay khong.
### 4.3 SignResult
### 4.3 SignResult

```text
SignResult {
    detections
    bestClassId
    bestConfidence
    bestBox
}
```

SignResult chi la payload output model. Version nam o SignChannel de ControlThread biet co detection moi hay khong.

```text
IsValidSign(SignResult) -> bool
```

Noi dung ham nay se duoc bo sung/hard-code sau.

### 4.4 BNO055Result

```text
BNO055Result {
    yawDeg
    pitchDeg
    rollDeg
}
```

BNO055Result chi giu gia tri doc duoc. Version nam o SensorChannel.

Quy uoc yaw:

```text
0 <= yaw < 360
```

Khi tinh chenh lech yaw phai xu ly vong 0/360.

### 4.5 ControlCommand

```text
ControlCommand {
    speedCmPerSec
    steeringDeg
}
```

Quy Æ°á»›c:

```text
speed:     cm/s
steering:  Ä‘á»™
steering > 0: ráº½ pháº£i
steering < 0: ráº½ trÃ¡i
steering = 0: Ä‘i tháº³ng
```

Má»i timestamp phá»¥c vá»¥ timeout vÃ  Ä‘iá»u khiá»ƒn dÃ¹ng `steady_clock`.

### 4.6 So sÃ¡nh ID/version cÃ³ wrap-around

`frameId` vÃ  cÃ¡c biáº¿n `version` dÃ¹ng `uint32_t` vÃ  Ä‘Æ°á»£c phÃ©p quay vá» `0` sau `UINT32_MAX`.

KhÃ´ng so sÃ¡nh má»›i/cÅ© báº±ng:

```text
a > b
```

Pháº£i dÃ¹ng phÃ©p so sÃ¡nh wrap-aware tÆ°Æ¡ng Ä‘Æ°Æ¡ng:

```cpp
bool IsNewer(uint32_t a, uint32_t b)
{
    return static_cast<int32_t>(a - b) > 0;
}
```

Quy Æ°á»›c nÃ y há»£p lá»‡ khi khoáº£ng cÃ¡ch giá»¯a hai giÃ¡ trá»‹ Ä‘ang so sÃ¡nh nhá» hÆ¡n `2^31`, Ä‘iá»u luÃ´n Ä‘Ãºng vá»›i pool 4 frame vÃ  cÃ¡c latest-result channel.

Khi tÃ¬m frame má»›i nháº¥t hoáº·c cÅ© nháº¥t trong pool cÅ©ng pháº£i dÃ¹ng cÃ¹ng quy táº¯c wrap-aware, khÃ´ng dÃ¹ng `std::max`, `std::min` hoáº·c so sÃ¡nh sá»‘ nguyÃªn trá»±c tiáº¿p.

---

## 5. Camera vÃ  quyá»n sá»Ÿ há»¯u frame

### 5.1 Pipeline Ä‘áº§u vÃ o

Pipeline camera hiá»‡n táº¡i Ä‘Ã£ xuáº¥t:

```text
640Ã—384
BGR
appsink drop=true
max-buffers=1
```

`CameraThread` cháº¡y má»¥c tiÃªu 50 Hz.

Camera chá»‰ lÃ m:

```text
chá»n slot Free cÅ© nháº¥t
reserve slot cho Camera
capture trá»±c tiáº¿p vÃ o slot
kiá»ƒm tra frame há»£p lá»‡
gáº¯n frameId
gáº¯n timestamp
tráº£ slot vá» Free
notify LaneThread vÃ  SignThread
```

Camera khÃ´ng lÃ m BGRâ†’RGB, normalize hoáº·c chuyá»ƒn CHW.

LÃ½ do: Camera cháº¡y 50 Hz nhÆ°ng model chá»‰ sá»­ dá»¥ng má»™t pháº§n frame. LÃ m preprocess tensor cho má»i frame camera sáº½ lÃ£ng phÃ­.

### 5.2 Pool cá»‘ Ä‘á»‹nh 4 frame

DÃ¹ng Ä‘Ãºng 4 slot áº£nh Ä‘Æ°á»£c cáº¥p phÃ¡t trÆ°á»›c:

```text
FramePool[4]
```

Má»—i slot cÃ³ má»™t owner duy nháº¥t:

```text
Free
Camera
Lane
Sign
```

KhÃ´ng cÃ³ trÆ°á»ng há»£p Lane vÃ  Sign cÃ¹ng giá»¯ má»™t slot.

#### Lane chá»n frame

DÆ°á»›i `framePoolMutex`:

```text
1. TÃ¬m slot Free cÃ³ frameId má»›i nháº¥t theo so sÃ¡nh wrap-aware.
2. Slot Ä‘Ã³ pháº£i má»›i hÆ¡n lastLaneFrameId.
3. Äá»•i owner: Free â†’ Lane.
4. Nháº£ mutex.
5. Preprocess vÃ  infer ngoÃ i mutex.
6. Xá»­ lÃ½ xong thÃ¬ Ä‘á»•i owner: Lane â†’ Free.
```

Lane khÃ´ng cáº§n kiá»ƒm tra â€œslot cÃ³ Ä‘ang do Lane giá»¯ hay khÃ´ngâ€, vÃ¬ chá»‰ cÃ³ má»™t LaneThread vÃ  nÃ³ Ä‘Ã£ tháº£ slot cÅ© trÆ°á»›c khi chá»n lÆ°á»£t tiáº¿p theo.

#### Sign chá»n frame

DÆ°á»›i `framePoolMutex`:

```text
1. TÃ¬m slot Free cÃ³ frameId má»›i nháº¥t theo so sÃ¡nh wrap-aware.
2. Slot Ä‘Ã³ pháº£i má»›i hÆ¡n lastSignFrameId.
3. Äá»•i owner: Free â†’ Sign.
4. Nháº£ mutex.
5. Preprocess vÃ  infer ngoÃ i mutex.
6. Xá»­ lÃ½ xong thÃ¬ Ä‘á»•i owner: Sign â†’ Free.
```

VÃ¬ Lane hoáº·c Sign Ä‘á»•i owner ngay trong cÃ¹ng critical section chá»n slot, hai model khÃ´ng thá»ƒ chá»n cÃ¹ng má»™t frame.

#### Camera chá»n slot

DÆ°á»›i `framePoolMutex`:

```text
1. Chá»‰ xÃ©t slot Free.
2. Trong cÃ¡c slot Free há»£p lá»‡, chá»n slot cÃ³ frameId cÅ© nháº¥t theo so sÃ¡nh wrap-aware.
3. Náº¿u cÃ³ slot chÆ°a tá»«ng ghi (`valid = false`) thÃ¬ Æ°u tiÃªn slot Ä‘Ã³.
4. Äá»•i owner: Free â†’ Camera.
5. Nháº£ mutex.
6. Camera ghi áº£nh vÃ o slot.
7. Gáº¯n frameId vÃ  timestamp má»›i.
8. Äá»•i owner: Camera â†’ Free.
9. Notify frameCv.
```

Camera khÃ´ng giá»¯ mutex trong lÃºc `VideoCapture::read()`.

Vá»›i 4 slot vÃ  chá»‰ hai consumer:

```text
tá»‘i Ä‘a 1 slot do Lane giá»¯
tá»‘i Ä‘a 1 slot do Sign giá»¯
tá»‘i Ä‘a 1 slot do Camera Ä‘ang ghi
```

Do Ä‘Ã³ theo Ä‘Ãºng invariant luÃ´n cÃ²n Ã­t nháº¥t má»™t slot `Free`. Pool khÃ´ng pháº£i queue; frame cÅ© khÃ´ng báº¯t buá»™c pháº£i Ä‘Æ°á»£c xá»­ lÃ½.

#### KhÃ´ng xá»­ lÃ½ láº¡i cÃ¹ng frame

Má»—i model giá»¯ ID gáº§n nháº¥t Ä‘Ã£ xá»­ lÃ½:

```text
lastLaneFrameId
lastSignFrameId
```

Náº¿u frame má»›i nháº¥t Ä‘ang `Free` chÃ­nh lÃ  frame model Ä‘Ã³ vá»«a infer xong, hoáº·c khÃ´ng cÃ³ frame nÃ o má»›i hÆ¡n:

```text
khÃ´ng infer láº¡i
ngá»§ 20 ms
sau Ä‘Ã³ kiá»ƒm tra pool láº¡i
```

RiÃªng Sign váº«n giá»¯ chÃ­nh sÃ¡ch Ä‘Ã£ chá»‘t: sau má»—i láº§n infer pháº£i nghá»‰ tá»‘i thiá»ƒu 20 ms trÆ°á»›c láº§n infer tiáº¿p theo.

Má»¥c tiÃªu:

```text
khÃ´ng clone áº£nh cho Lane hoáº·c Sign
khÃ´ng ghi Ä‘Ã¨ slot Ä‘ang Ä‘Æ°á»£c sá»­ dá»¥ng
Lane vÃ  Sign khÃ´ng infer cÃ¹ng má»™t frame
khÃ´ng infer láº·p láº¡i frame cÅ©
khÃ´ng queue áº£nh
khÃ´ng cáº¥p phÃ¡t cv::Mat liÃªn tá»¥c
Ä‘á»™ trá»… tháº¥p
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

immutable publication
```

Khong co tensor preprocess chung giua Lane va Sign vi:

- kich thuoc input khac nhau;
- Sign resize ve 640x640;
- ca Lane va Sign hien deu scale 1/255;
- Sign dung `blobFromImage`, Lane dung `cvtColor` + `convertTo` + `split`;
- Sign co the tao anh annotated rieng de debug, nhung khong mutate frame pool.

---

## 7. TensorRT vÃ  CUDA

Hai model Ä‘Æ°á»£c load má»™t láº§n trong `App::Init()`.

Má»—i model cÃ³ riÃªng:

```text
engine
execution context
CUDA stream
host input/output
device input/output
preprocess buffer
postprocess buffer
```

TensorRT runtime cÃ³ thá»ƒ dÃ¹ng chung qua `TRTShared`, nhÆ°ng:

- khÃ´ng dÃ¹ng chung context;
- khÃ´ng dÃ¹ng chung CUDA stream;
- khÃ´ng dÃ¹ng chung input/output buffer;
- khÃ´ng destroy shared runtime trong destructor cá»§a Lane/Sign.

Lane vÃ  Sign cÃ³ thá»ƒ infer Ä‘á»“ng thá»i. FPS pháº£i Ä‘Æ°á»£c Ä‘o láº¡i khi hai model cÃ¹ng cháº¡y vÃ¬ chÃºng dÃ¹ng chung GPU vÃ  memory bandwidth.

---

## 8. Thread architecture

### 8.1 CameraThread â€” 50 Hz

```text
sleep_until chu ká»³ 20 ms
reserve oldest Free slot: owner = Camera
capture trá»±c tiáº¿p vÃ o slot
validate
tÄƒng frameId theo uint32_t, cho phÃ©p wrap vá» 0
gáº¯n timestamp
owner = Free
notify frameCv
```

Camera khÃ´ng táº¡o queue vÃ  khÃ´ng ghi vÃ o slot cÃ³ owner khÃ¡c `Free`.

### 8.2 LaneThread

```text
lock framePoolMutex
tÃ¬m newest Free frame má»›i hÆ¡n lastLaneFrameId
náº¿u cÃ³:
    owner = Lane
unlock

Lane preprocess
Lane inference
Lane postprocess
publish LaneResult má»›i

lock framePoolMutex
owner = Free
lastLaneFrameId = frameId vá»«a xá»­ lÃ½
unlock
```

Náº¿u khÃ´ng cÃ³ frame má»›i hÆ¡n `lastLaneFrameId`, Lane ngá»§ 20 ms rá»“i kiá»ƒm tra láº¡i. Lane khÃ´ng infer láº¡i cÃ¹ng má»™t frame.

### 8.3 SignThread

```text
lock framePoolMutex
tÃ¬m newest Free frame má»›i hÆ¡n lastSignFrameId
náº¿u cÃ³:
    owner = Sign
unlock

Sign preprocess
Sign inference
Sign postprocess
publish SignResult má»›i

lock framePoolMutex
owner = Free
lastSignFrameId = frameId vá»«a xá»­ lÃ½
unlock

nghá»‰ tá»‘i thiá»ƒu 20 ms
```

Sau thá»i gian nghá»‰, náº¿u váº«n khÃ´ng cÃ³ frame má»›i hÆ¡n `lastSignFrameId`, Sign tiáº¿p tá»¥c ngá»§ 20 ms vÃ  kiá»ƒm tra láº¡i.

Sign khÃ´ng phá»¥ thuá»™c sá»‘ lÆ°á»£t Lane. Chu ká»³ nhá» nháº¥t:

```text
sign period >= sign preprocess + inference + postprocess + 20 ms
```

### 8.4 SensorThread â€” 50 Hz

```text
má»—i 20 ms Ä‘á»c BNO055
publish BNO055Result
```

### 8.5 ControlThread â€” cá»‘ Ä‘á»‹nh 50 Hz

Control cháº¡y má»—i 20 ms báº±ng `sleep_until()`.

Má»—i tick:

```text
1. kiá»ƒm tra emergency
2. snapshot LaneChannel.version + LaneResult mask
3. snapshot SignChannel.version + SignResult
4. snapshot SensorChannel.version + BNO055Result
5. kiá»ƒm tra timeout/state transition
6. chá»‰ xá»­ lÃ½ result cÃ³ version má»›i
7. chá»‰ publish ControlCommand khi:
       cÃ³ result má»›i lÃ m thay Ä‘á»•i/quyáº¿t Ä‘á»‹nh command;
       hoáº·c timed state transition lÃ m command thay Ä‘á»•i
8. náº¿u khÃ´ng cÃ³ viá»‡c thÃ¬ ngá»§ Ä‘áº¿n tick tiáº¿p theo
```

Control khÃ´ng Ä‘Æ°á»£c Lane/Sign Ä‘Ã¡nh thá»©c. NÃ³ polling version á»Ÿ táº§n sá»‘ cá»‘ Ä‘á»‹nh 50 Hz.

Control khÃ´ng publish heartbeat vÃ  khÃ´ng publish láº¡i command cÅ© chá»‰ Ä‘á»ƒ giá»¯ Actuator sá»‘ng.

### 8.6 ActuatorThread â€” event-driven, khÃ´ng watchdog

```text
chá» commandCv
cÃ³ ControlCommand version má»›i
snapshot command
Motor.SetSpeed(speedCmPerSec)
Servo.SetAngle(steeringDeg)
chá» tiáº¿p
```

KhÃ´ng cÃ³ command má»›i thÃ¬ giá»¯ tráº¡ng thÃ¡i pháº§n cá»©ng hiá»‡n táº¡i vÃ  tiáº¿p tá»¥c chá».

Motor va Servo luon nhan gia tri tu cung mot ControlCommand snapshot.

### 8.7 SystemMonitorThread â€” má»—i 5 giÃ¢y

Khá»Ÿi Ä‘á»™ng `tegrastats` má»™t láº§n hoáº·c Ä‘á»c nguá»“n tÆ°Æ¡ng Ä‘Æ°Æ¡ng.

Publish:

```text
EMC percent
GPU percent
RAM used/total
CPU/GPU temperature
version
timestamp
```

Lá»—i SystemMonitor Ä‘Æ°á»£c log `ERROR`, táº¯t monitor vÃ  khÃ´ng dá»«ng xe.

### 8.8 UIThread â€” 5â€“10 Hz

UI Ä‘á»c snapshot tráº¡ng thÃ¡i vÃ  sá»‘ liá»‡u monitor má»›i nháº¥t rá»“i cáº­p nháº­t OLED.

Lá»—i UI/OLED Ä‘Æ°á»£c log `ERROR`, táº¯t UI vÃ  khÃ´ng dá»«ng xe.

---

## 9. Behavior vÃ  Maneuver

CÃ¡c state:

```text
LaneFollowing
ApproachTurn
ExecuteTurn
RecoverLane
Stop
```

### LaneFollowing

- Chi xu ly `LaneChannel.version` moi.
- `LaneController` sinh speed vÃ  steering.
- Náº¿u khÃ´ng cÃ³ LaneResult má»›i, khÃ´ng publish command má»›i.

### Sign

- Má»—i `SignResult` má»›i Ä‘Æ°á»£c Ä‘Æ°a qua `IsValidSign()`.
- Chá»‰ khi hÃ m tráº£ `true` thÃ¬ Sign Ä‘Æ°á»£c phÃ©p chuyá»ƒn behavior.
- Ná»™i dung xÃ¡c nháº­n sign sáº½ Ä‘Æ°á»£c bá»• sung sau.
- Sign cÃ³ Æ°u tiÃªn cao hÆ¡n Lane.

### ApproachTurn

Káº¿t thÃºc báº±ng timeout cáº¥u hÃ¬nh.

### ExecuteTurn

Káº¿t thÃºc khi:

```text
yaw delta Ä‘áº¡t má»¥c tiÃªu
hoáº·c timeout an toÃ n
```

### RecoverLane

RecoverLane khÃ´ng kiá»ƒm tra lane há»£p lá»‡.

```text
vÃ o RecoverLane
â†’ cháº¡y command recover
â†’ chá» recoverTimeoutMs do ngÆ°á»i dÃ¹ng cáº¥u hÃ¬nh
â†’ háº¿t timeout
â†’ chuyá»ƒn tháº³ng vá» LaneFollowing
```

KhÃ´ng dÃ¹ng sá»‘ frame lane há»£p lá»‡ Ä‘á»ƒ thoÃ¡t RecoverLane.

---

## 10. Shared channels vÃ  mutex

KhÃ´ng dÃ¹ng má»™t mutex toÃ n cá»¥c cho má»i dá»¯ liá»‡u.

### 10.1 Atomic flags

```text
running
emergencyStop
stopRequested
```

DÃ¹ng atomic.

### 10.2 FramePoolChannel

```text
framePoolMutex
frameCv
FrameSlot slots[4]
nextFrameId: uint32_t
```

`framePoolMutex` chá»‰ báº£o vá»‡ viá»‡c:

```text
chá»n slot
Ä‘á»•i owner
Ä‘á»c/ghi metadata
```

KhÃ´ng giá»¯ mutex trong camera capture, preprocess, inference hoáº·c postprocess.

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

`BehaviorState` chá»‰ do ControlThread sá»­a.


### 10.10 IÂ²C bus

```text
i2cMutex
```

Mutex nÃ y náº±m trong `I2CBus` vÃ  Ä‘Æ°á»£c dÃ¹ng chung bá»Ÿi BNO055, PCA9685 vÃ  SH1106.

### 10.11 Logger

Logger cÃ³ mutex riÃªng Ä‘á»ƒ cÃ¡c thread khÃ´ng ghi log xen dÃ²ng.

---

## 11. Startup vÃ  dependency

### 11.1 ThÃ nh pháº§n báº¯t buá»™c

CÃ¡c thÃ nh pháº§n sau lá»—i thÃ¬ tá»« chá»‘i startup:

```text
Motor/UART
Servo/PCA9685
BNO055/IMU
Camera vÃ  test frame
Lane engine/context/buffer
Sign engine/context/buffer
```

Khi má»™t thÃ nh pháº§n báº¯t buá»™c lá»—i:

```text
log FATAL
motor speed = 0
servo = safe angle
khÃ´ng Ä‘áº·t running = true
khÃ´ng táº¡o cÃ¡c thread phá»¥ thuá»™c
App::Init() tráº£ failure
```

Camera pháº£i má»Ÿ vÃ  Ä‘á»c thá»­ Ã­t nháº¥t má»™t frame há»£p lá»‡. Náº¿u camera lá»—i thÃ¬ LaneThread vÃ  SignThread khÃ´ng Ä‘Æ°á»£c táº¡o.

OLED/UI vÃ  SystemMonitor khÃ´ng báº¯t buá»™c:

```text
lá»—i -> log ERROR
disable feature
xe váº«n cÃ³ thá»ƒ startup
```

### 11.2 Thá»© tá»± init object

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

### 11.3 Thá»© tá»± táº¡o thread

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

Actuator Ä‘Æ°á»£c táº¡o trÆ°á»›c Control Ä‘á»ƒ sáºµn sÃ ng nháº­n command Ä‘áº§u tiÃªn.

Náº¿u táº¡o má»™t thread tháº¥t báº¡i:

- `App` Ä‘áº·t stopRequested;
- Ä‘Ã¡nh thá»©c cÃ¡c thread Ä‘Ã£ táº¡o;
- shutdown an toÃ n;
- join toÃ n bá»™ thread Ä‘Ã£ táº¡o thÃ nh cÃ´ng;
- tá»« chá»‘i startup.

### 11.4 ChÃ­nh sÃ¡ch exception thread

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
shutdown toÃ n há»‡ thá»‘ng
```

Non-critical thread:

```text
UI
SystemMonitor
```

Exception trong non-critical thread:

```text
log ERROR
disable thread/feature Ä‘Ã³
khÃ´ng shutdown xe
```

---

## 12. Logging

Logger chá»‰ format, lá»c vÃ  xuáº¥t log. Class/thread phÃ¡t hiá»‡n sá»± kiá»‡n lÃ  bÃªn gá»i Logger.

Format:

```text
timestamp level component operation error-code message
```

VÃ­ dá»¥:

```text
ERROR Camera read_frame code=-5 message="empty frame"
ERROR Motor uart_write code=EIO message="write failed"
WARN  BNO055 i2c_read code=EREMOTEIO retry=1/3
```

Chá»‰ dÃ¹ng runtime level:

```text
Logger::SetLevel(Debug)
Logger::SetLevel(Info)
Logger::SetLevel(Warn)
Logger::SetLevel(Error)
Logger::SetLevel(Fatal)
Logger::SetLevel(Off)
```

KhÃ´ng dÃ¹ng compile-time switch.

Khuyáº¿n nghá»‹ cháº¡y xe:

```text
Info hoáº·c Warn
```

KhÃ´ng nÃªn dÃ¹ng `Off` khi cháº¡y tháº­t.

---

## 13. IÂ²C dÃ¹ng chung

```text
/dev/i2c-1
â”œâ”€â”€ BNO055
â”œâ”€â”€ PCA9685/Servo
â””â”€â”€ SH1106
```

Äá»‹a chá»‰ pháº£i khÃ´ng trÃ¹ng.

Má»™t transaction:

```text
lock i2cMutex
select slave address
read/write
unlock i2cMutex
```

KhÃ´ng giá»¯ IÂ²C mutex khi format OLED hoáº·c tÃ­nh toÃ¡n.

Táº§n sá»‘:

```text
BNO055: 50 Hz
Servo:  event-driven
OLED:   5â€“10 Hz
```

Lá»—i:

```text
OLED lá»—i:
    ERROR, disable UI, khÃ´ng dá»«ng xe

BNO055 lá»—i:
    FATAL, tá»« chá»‘i startup hoáº·c shutdown náº¿u Ä‘ang cháº¡y

PCA9685/Servo lá»—i:
    FATAL, dá»«ng xe

bus IÂ²C treo:
    náº¿u áº£nh hÆ°á»Ÿng BNO hoáº·c Servo -> FATAL
```

Nguá»“n servo tÃ¡ch khá»i nguá»“n 3.3 V Jetson vÃ  ná»‘i chung GND.

---

## 14. Camera/UART lá»—i runtime

### Camera

```text
frame lá»—i ngáº¯n:
    WARN, retry

vÆ°á»£t ngÆ°á»¡ng lá»—i liÃªn tiáº¿p hoáº·c pipeline cháº¿t:
    FATAL
    stopRequested = true
    motor = 0
    shutdown
```

Lane vÃ  Sign khÃ´ng Ä‘Æ°á»£c tiáº¿p tá»¥c infer frame cÅ© vÃ´ háº¡n.

### UART Motor

Má»i write pháº£i kiá»ƒm tra Ä‘á»§ sá»‘ byte.

```text
write lá»—i:
    ERROR + retry giá»›i háº¡n

háº¿t retry:
    FATAL
    stop xe
```

---

## 15. Shutdown an toÃ n

### 15.1 Báº¯t Ä‘áº§u shutdown

```text
1. stopRequested = true
2. emergencyStop = true
3. khÃ³a Control khÃ´ng cho publish command bÃ¬nh thÆ°á»ng má»›i
4. publish final stop command:
       speed = 0 cm/s
       steering = safe angle
5. notify commandCv
6. notify frameCv vÃ  má»i condition variable khÃ¡c
```

Actuator xá»­ lÃ½ final stop command, xÃ¡c nháº­n Ä‘Ã£ Ä‘Æ°a pháº§n cá»©ng vá» tráº¡ng thÃ¡i an toÃ n rá»“i thoÃ¡t.

### 15.2 Thá»© tá»± join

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

Chá»‰ join thread Ä‘Ã£ Ä‘Æ°á»£c táº¡o vÃ  `joinable()`.

### 15.3 Release resource

Sau khi join:

```text
TensorRT buffers
CUDA streams
execution contexts
engines
Camera
UART
IÂ²C devices
OLED
```

Shared TensorRT runtime khÃ´ng bá»‹ destroy bá»Ÿi Lane hoáº·c Sign.

---

## 16. SystemMonitor vÃ  OLED

SystemMonitor cáº­p nháº­t má»—i:

```text
5000 ms
```

Dá»¯ liá»‡u:

```text
EMC_FREQ
GR3D/GPU
RAM
CPU temperature
GPU temperature
```

UI chá»‰ Ä‘á»c snapshot Ä‘Ã£ publish. UI khÃ´ng tá»± cháº¡y hoáº·c parse `tegrastats`.

VÃ­ dá»¥ OLED:

```text
GPU 72% T58C
EMC 43%
RAM 2.1/3.9G
LANE19 SIGN12
```

---

## 17. CÃ¡c giÃ¡ trá»‹ cá»‘ Ã½ chÆ°a chá»‘t

Chá»‰ cÃ²n cÃ¡c má»¥c sau Ä‘Æ°á»£c Ä‘á»ƒ cáº¥u hÃ¬nh hoáº·c bá»• sung sau:

```text
IsValidSign()
recoverTimeoutMs
ApproachTurn duration
ExecuteTurn target yaw
ExecuteTurn timeout
speed/steering cho tá»«ng maneuver state
camera/runtime stale thresholds
retry count cho UART/IÂ²C/camera
safe steering angle
Logger initial level
```

CÃ¡c giÃ¡ trá»‹ nÃ y pháº£i náº±m trong `Config`, khÃ´ng hard-code ráº£i rÃ¡c.

---

## 18. TÃ³m táº¯t luá»“ng

```text
Camera 50 Hz
â†’ ghi vÃ o oldest Free slot trong pool 4 frame
â†’ Lane láº¥y newest Free frame má»›i hÆ¡n lastLaneFrameId
â†’ Sign láº¥y newest Free frame má»›i hÆ¡n lastSignFrameId
â†’ Lane vÃ  Sign khÃ´ng bao giá» giá»¯ cÃ¹ng slot
â†’ khÃ´ng cÃ³ frame má»›i thÃ¬ thread ngá»§ 20 ms
â†’ Sign luÃ´n nghá»‰ tá»‘i thiá»ƒu 20 ms sau má»—i infer
â†’ LaneResult / SignResult

BNO055 50 Hz
â†’ BNO055Result

Control 50 Hz
â†’ chá»‰ xá»­ lÃ½ version má»›i hoáº·c state timeout
â†’ publish command khi cÃ³ quyáº¿t Ä‘á»‹nh má»›i

Actuator event-driven, khÃ´ng watchdog
â†’ Motor + Servo thá»±c thi cÃ¹ng má»™t command

App
â†’ kiá»ƒm tra dependency
â†’ startup cÃ³ thá»© tá»±
â†’ log lá»—i
â†’ shutdown vÃ  join an toÃ n
```

---

## 19. Ghi chu implementation hien tai

CÃ¡c Ä‘iá»ƒm Ä‘Ã£ chá»‘t theo code hiá»‡n cÃ³:

```text
Lane engine: twin_v1.1.engine
Sign engine: sign-yolov5n_v1.1.engine
Lane preprocess: BGR -> RGB, float32, scale 1/255, CHW
Sign preprocess: blobFromImage 640x640, scale 1/255, swapRB=true
```

Runtime hiá»‡n táº¡i cÃ³ thÃªm `DisplayThread` optional Ä‘á»ƒ debug báº±ng OpenCV:

```text
Lane Debug
Sign Debug
```

Khi cháº¡y tháº­t cÃ³ thá»ƒ táº¯t báº±ng `Config::enableDisplayThread = false`.

`ManeuverController` hiá»‡n chá»‰ lÃ  scaffold. Logic maneuver theo biá»ƒn sáº½ Ä‘Æ°á»£c hard-code sau khi cÃ³ thÃ´ng sá»‘ cá»¥ thá»ƒ.
