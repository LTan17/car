# UCR2026 — Autonomous Vehicle on Jetson Nano

**A C++17 embedded vision and control project for a small autonomous vehicle, combining TensorRT perception, lane following, and traffic light response.**

The application captures CSI camera frames, runs road segmentation and traffic sign detection in separate threads, and converts perception results into motor speed and steering commands. The repository also contains standalone localization experiments using an IMU, optical flow, encoder feedback, and UWB.

**Stack:** C++17 · NVIDIA Jetson Nano · TensorRT · CUDA · OpenCV · GStreamer · CMake · Linux UART / I²C / SPI

> **Status:** Development prototype. The main application integrates vision and actuator control; localization remains in standalone test tools. Loop frequencies below are configuration targets, not measured inference throughput. See [current limitations](#current-limitations) for integration gaps.

## Contents

- [Features](#features)
- [System architecture](#system-architecture)
- [Hardware and dependencies](#hardware-and-dependencies)
- [Build and run](#build-and-run)
- [Configuration](#configuration)
- [Test tools](#test-tools)
- [Repository structure](#repository-structure)
- [Current limitations](#current-limitations)
- [Roadmap](#roadmap)
- [References and licensing](#references-and-licensing)

## Features

### Vision and vehicle control

- **Road segmentation:** TensorRT inference with a `1 × 3 × 384 × 640` input, producing a binary road mask.
- **Traffic sign detection:** a YOLOv5-style TensorRT detector with a `1 × 3 × 640 × 640` input, confidence filtering, and non-maximum suppression.
- **Lane following:** morphological mask cleanup, road component selection, row-wise center extraction, and a quadratic centerline fit using SVD. Target and steering smoothing reduce abrupt command changes.
- **Traffic light response:** the highest-confidence detection is considered at a controller threshold of `0.70`. Red and yellow request a stop; green releases the traffic stop. Other detected classes do not currently trigger maneuvers.
- **Actuator interfaces:** motor commands over UART and steering through a PCA9685 PWM controller over I²C.
- **Diagnostics:** OpenCV debug windows, console logging, and optional SH1106 OLED output with system statistics parsed from `tegrastats`.
- **Stop handling:** shutdown requests on `SIGINT`, `SIGTERM`, repeated camera capture failures, or worker exceptions publish a final stop command.

The detector labels are `left`, `no-left`, `no-right`, `no-straight`, `parking`, `straight`, `traffic-light-green`, `traffic-light-red`, and `traffic-light-yellow`.

### Localization experiments

The [`position`](src/position/) module and [`tests/position`](tests/position/) provide a separate development path:

- A position/velocity Kalman filter and a six-state Extended Kalman Filter: `x`, `y`, yaw, `vx`, `vy`, and yaw rate.
- Sensor interfaces for BNO055 orientation, PMW3901 optical flow, and UWB position measurements.
- An EKF experiment combining heading, yaw rate, encoder-derived motion, optical flow, and UWB updates.
- A lookup table for velocity and steering dependent slip compensation.

These experiments are not connected to the main application's driving decisions.

## System architecture

```mermaid
flowchart LR
    Camera[CSI Camera / GStreamer] --> Pool[Four-slot frame pool]
    Pool --> Lane[Lane thread / TensorRT]
    Pool --> Sign[Sign thread / TensorRT]
    Lane --> LaneResult[Latest lane result]
    Sign --> SignResult[Latest sign result]
    LaneResult --> Control[VehicleController]
    SignResult --> Control
    Control --> Command[Latest control command]
    Command --> Actuator[Actuator thread]
    Actuator --> Motor[UART motor driver]
    Actuator --> Servo[I2C / PCA9685 steering]
    Lane --> Display[OpenCV debug display]
    Sign --> Display
    Command --> OLED[SH1106 OLED]
    Monitor[tegrastats monitor] --> OLED
```

`App` owns initialization, thread startup, shared channels, and shutdown. `VehicleController` selects the driving command, with emergency stop taking priority over traffic light state and lane following.

The camera and perception workers exchange images through four frame slots with explicit ownership. Each perception worker selects the newest available frame that it has not processed, rather than building a queue of old images. Lane and sign results use mutex-protected channels with version counters; the actuator worker wakes when a new command is published.

Each perception model owns its TensorRT execution context, CUDA stream, and inference buffers. The TensorRT runtime is shared through `TRTShared`.

| Worker | Default scheduling |
| --- | --- |
| Camera | 50 Hz target |
| Lane perception | Processes new available frames; waits when none are available |
| Sign perception | Processes new available frames; sleeps 20 ms after inference |
| Control | 50 Hz target; uses result versions to detect updates |
| Actuator | Wakes on command publication |
| OLED UI | 10 Hz target, when enabled and initialized |
| System monitor | Reads `tegrastats --interval 5000` |

The BNO055 sensor worker exists in source, but its initialization and startup are currently commented out in `App.cpp`.

## Hardware and dependencies

The main build targets **Linux on Jetson Nano / aarch64**. Its CMake configuration includes CUDA 10.2 and aarch64 library paths; it is not configured as a native Windows application.

| Component | Interface / source defaults | Role |
| --- | --- | --- |
| NVIDIA Jetson Nano | CUDA, TensorRT, Linux | Application host |
| CSI camera | `nvarguscamerasrc` GStreamer pipeline | Vision input; converted to 640 × 384 BGR |
| UART motor driver | `/dev/ttyTHS1`, 115200 baud | Motor speed commands and feedback |
| Steering servo + PCA9685 | `/dev/i2c-1`, address `0x40` | Steering PWM |
| SH1106 OLED | `/dev/i2c-1`, address `0x3C` | Optional status display |
| BNO055 | `/dev/i2c-1` | Orientation; standalone tests |
| PMW3901 | `/dev/spidev0.0` | Optical flow; localization experiments |
| UWB device | `/dev/ttyACM0` | Position updates; localization experiments |

Required software:

- A C++17 compiler, CMake 3.10 or newer, and POSIX threads.
- CUDA Toolkit and TensorRT development libraries (`nvinfer`, `nvinfer_plugin`).
- OpenCV with GStreamer support; GUI support is needed for debug windows.
- Linux I²C development headers/library (`libi2c-dev`).
- `trtexec` for rebuilding engines and `tegrastats` for optional monitoring.

The exact JetPack/TensorRT version combination and a complete wiring diagram are not yet recorded. Match the installed SDK, camera mode, device permissions, and hardware configuration before running.

## Build and run

### 1. Get the source

```bash
git clone https://github.com/LTan17/car.git
cd car
```

On the Jetson, install basic build and I²C dependencies. CUDA, TensorRT, and OpenCV must also be available in the target environment.

```bash
sudo apt-get update
sudo apt-get install build-essential cmake libi2c-dev i2c-tools
```

### 2. Check model assets

The repository includes ONNX files and serialized TensorRT engines in [`model/`](model/). The application defaults to:

```text
model/twin_v1.1.engine
model/sign-yolov5n_v1.1.engine
```

If an engine cannot be deserialized on the target, rebuild it from the corresponding ONNX file with the target's TensorRT toolchain. The export helper enables FP16 and requests a 2048 MiB workspace:

```bash
bash export/export_engine.sh model/twin_v1.onnx model/twin_v1.1.engine
bash export/export_engine.sh model/sign-yolov5n_v1.onnx model/sign-yolov5n_v1.1.engine
```

These commands replace the named engine files. Model training, dataset provenance, and accuracy evaluation are not documented in this repository.

### 3. Configure and build

From the repository root, use a fresh build directory on the Jetson:

```bash
mkdir -p build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_TEST_TOOLS=ON
cmake --build . -- -j2
```

**Current build caveat:** `app_core` references BNO055 methods, but its link dependencies in [`src/CMakeLists.txt`](src/CMakeLists.txt) currently omit `sensor`. A clean build of `main` may therefore report undefined BNO055 references. Add `sensor` to `target_link_libraries(app_core PUBLIC ...)` before building the full application. This remains a source integration task; the commands above have not been verified in a clean target build.

Use `-DBUILD_TEST_TOOLS=OFF` to omit the standalone tools. This option does not remove the main application's CUDA, TensorRT, or hardware dependencies.

### 4. Run on the vehicle

Run from **inside `build/`** so the default `../model/...` paths resolve correctly:

```bash
./main
```

The application initializes motor and steering hardware before starting perception, and can issue motion commands automatically. Check device permissions and steering calibration with the vehicle secured before a driving trial. Press `q` in a debug window or `Ctrl+C` in the terminal to request shutdown.

For a headless session, set `enableDisplayThread = false` in [`Config.h`](include/common/Config.h) and rebuild.

## Configuration

Configuration is compiled into the application; `main` does not currently expose command-line options or load a configuration file.

| File | Settings |
| --- | --- |
| [`include/common/Config.h`](include/common/Config.h) | Camera pipeline, engine paths, worker frequencies, display/OLED flags, stop command |
| [`src/control/VehicleController.cpp`](src/control/VehicleController.cpp) | Cruise speed, lane-loss behavior, steering limits, traffic light confidence threshold |
| [`include/control/LaneController.h`](include/control/LaneController.h) | Mask processing, sampling, lookahead, and smoothing defaults |
| [`include/perception/SignPerception.h`](include/perception/SignPerception.h) | Detection labels, tensor dimensions, confidence and NMS thresholds |
| [`include/hardware/Motor.h`](include/hardware/Motor.h) | Default motor UART device |
| [`src/hardware/Servo.cpp`](src/hardware/Servo.cpp) | Servo bus and steering conversion |

Current main-controller defaults include a cruise speed of `7.0 cm/s`, a lane-loss fallback speed of `3.5 cm/s`, and a steering limit of `±50°`. These are source settings, not measured vehicle performance. Calibrate them for the actual chassis.

## Test tools

The root project's `tests/` directory contains standalone diagnostic and experiment executables. They require the corresponding hardware and are not registered as an automated CTest suite.

Run the following individually from `build/` after building the relevant targets:

```bash
./tests/test_camera
./tests/test_lane_infer ../model/twin_v1.1.engine
./tests/test_sign_infer ../model/sign-yolov5n_v1.1.engine
./tests/test_lane_sign_infer
```

The combined perception tool displays detections and calculated lane commands without constructing motor or servo objects.

| Area | Executables |
| --- | --- |
| Hardware | `test_camera`, `test_motor`, `test_servo`, `test_oled` |
| Sensors | `test_bno055`, `test_pmw3901`, `test_uwb` |
| Perception | `test_lane_infer`, `test_sign_infer`, `test_lane_sign_infer` |
| Localization | `test_position`, `test_ekf` |

Both localization tools accept `<servo_angle_deg> <motor_speed_cm_s> <run_time_s> [log_interval_ms]` and operate the actuators. Review their source and calibration constants before running an experiment.

## Repository structure

```text
car/
├── main.cpp                 # Entry point and signal handling
├── CMakeLists.txt           # Main application and optional diagnostic targets
├── include/                # Public headers, shared types, configuration
├── src/
│   ├── app/                # Lifecycle, threads, UI, system monitoring
│   ├── common/             # Logging
│   ├── control/            # Lane following and behavior selection
│   ├── hardware/           # Camera, motor, servo, OLED
│   ├── perception/         # TensorRT segmentation and detection
│   ├── position/           # Kalman filters and slip compensation
│   └── sensor/             # BNO055, PMW3901, UWB interfaces
├── tests/                  # Standalone hardware and perception experiments
├── model/                  # ONNX models and TensorRT engines
├── export/                 # Engine conversion and inspection scripts
└── docs/                   # Architecture notes and UART command reference
```

See the [architecture notes](docs/PROJECT_ARCHITECTURE.md) for design context and the [motor UART command guide](docs/MSDxx_UART_Command_Guide.md) for driver commands. Some architecture notes describe planned behavior; source code defines the current implementation.

## Current limitations

- Localization and the BNO055 worker are not active in the main application.
- Turning, parking, and route planning are not implemented in the main behavior controller. `ManeuverController` currently provides a stop command.
- There is no actuator watchdog or perception-result age timeout. Lane-loss handling depends on receiving processed masks; it does not cover every case of stalled perception.
- The main build needs the `sensor` link dependency noted above, and deployment paths assume the Jetson environment.
- No measured inference FPS, end-to-end latency, detection accuracy, localization error, or driving success rate is reported here.

## Roadmap

- [ ] Verify a clean build and document exact JetPack, TensorRT, CUDA, and OpenCV versions.
- [ ] Add a vehicle photo, wiring diagram, and a short driving demo.
- [ ] Benchmark lane/sign inference and camera-to-actuator latency on the target.
- [ ] Document model origins, training data, and evaluation results.
- [ ] Add replayable perception inputs and automated controller/filter checks.
- [ ] Add result timestamps, stale-data handling, and an actuator watchdog.
- [ ] Integrate localization into the application after validating sensor calibration.
- [ ] Extend behavior control for turns and parking.

## References and licensing

README organization was informed by [Best-README-Template](https://github.com/othneildrew/Best-README-Template), [readme-best-practices](https://github.com/jehna/readme-best-practices), and the deployment documentation in [jetson-inference](https://github.com/dusty-nv/jetson-inference). These are documentation references, not claims that their code is used by this project.

**Maintainer:** [LTan17](https://github.com/LTan17) · **Repository:** [LTan17/car](https://github.com/LTan17/car)

A project-level license has not yet been added. Third-party source files and model assets may have separate terms; retain their existing notices.
