#pragma once

#include <chrono>
#include <cstdint>
#include <string>

namespace common
{
    struct Config
    {
        std::string cameraPipeline =
            "nvarguscamerasrc sensor-mode=5 wbmode=0 ! "
            "video/x-raw(memory:NVMM),width=1080,height=720,framerate=60/1 ! "
            "nvvidconv ! "
            "video/x-raw,format=BGRx ! "
            "videoconvert ! "
            "video/x-raw,width=640,height=384,format=BGR ! "
            "appsink drop=true max-buffers=1";

        std::string laneEnginePath = "../model/twin_v1.1.engine";
        std::string signEnginePath = "../model/sign-yolov5n_v1.1.engine";

        bool enableOled = true;
        bool enableSystemMonitor = true;
        bool enableDisplayThread = true;

        int cameraHz = 50;
        int sensorHz = 50;
        int controlHz = 50;
        int uiHz = 10;

        std::chrono::milliseconds laneIdleSleep{20};
        std::chrono::milliseconds signIdleSleep{20};
        std::chrono::milliseconds signPostInferSleep{20};
        std::chrono::milliseconds systemMonitorPeriod{5000};

        int cameraMaxConsecutiveFailures = 10;
        int actuatorMaxRetries = 3;

        float safeSpeedCms = 0.0f;
        int safeSteeringDeg = 0;
    };
} // namespace common
