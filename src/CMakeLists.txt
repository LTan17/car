add_library(common STATIC
    common/Logger.cpp
)

add_library(hardware STATIC
    hardware/Camera.cpp
    hardware/Motor.cpp
    hardware/Servo.cpp
    hardware/SH1106.cpp
)

add_library(sensor STATIC
    sensor/Encoder.cpp
    sensor/BNO055.cpp
    sensor/pmw3901.cpp
    sensor/UWB.cpp
)

add_library(perception STATIC
    perception/LanePerception.cpp
    perception/SignPerception.cpp
)

add_library(control STATIC
    control/LaneController.cpp
    control/ManeuverController.cpp
    control/VehicleController.cpp
)

add_library(position STATIC
    position/ExtendedKalmanFilter.cpp
    position/PositionKalmanFilter.cpp
    position/SlipCompensationMap.cpp
)

add_library(app_core STATIC
    app/App.cpp
    app/UI.cpp
    app/SystemMonitor.cpp
)

target_include_directories(common PUBLIC ../include)
target_include_directories(hardware PUBLIC ../include ${OpenCV_INCLUDE_DIRS})
target_include_directories(sensor PUBLIC ../include)
target_include_directories(perception PUBLIC ../include ${OpenCV_INCLUDE_DIRS} ${CUDA_INCLUDE_DIRS})
target_include_directories(control PUBLIC ../include ${OpenCV_INCLUDE_DIRS} ${CUDA_INCLUDE_DIRS})
target_include_directories(position PUBLIC ../include ${OpenCV_INCLUDE_DIRS})
target_include_directories(app_core PUBLIC ../include ${OpenCV_INCLUDE_DIRS})

target_link_libraries(hardware PUBLIC common ${OpenCV_LIBS} i2c)
target_link_libraries(sensor PUBLIC common Threads::Threads)
target_link_libraries(perception PUBLIC common ${OpenCV_LIBS} ${CUDA_LIBRARIES} nvinfer nvinfer_plugin)
target_link_libraries(control PUBLIC common ${OpenCV_LIBS})
target_link_libraries(position PUBLIC common ${OpenCV_LIBS})
target_link_libraries(app_core PUBLIC
    common
    hardware
    sensor
    perception
    control
    ${OpenCV_LIBS}
)
