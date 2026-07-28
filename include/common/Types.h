#pragma once

#include "perception/SignPerception.h"

#include <cstdint>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

namespace common
{
    inline bool IsNewer(std::uint32_t a, std::uint32_t b)
    {
        return static_cast<std::int32_t>(a - b) > 0;
    }

    struct Frame
    {
        cv::Mat image;
        std::uint32_t frameId{0};
        bool valid{false}; // true if the frame contains image data, false if the frame is empty
    };

    struct LaneResult
    {
        cv::Mat mask;
    };

    struct SignResult
    {
        std::vector<Detection> detections;
        int bestClassId{-1};
        float bestConfidence{0.0f};
        cv::Rect bestBox{};
    };

    struct BNO055Result
    {
        double yawDeg{0.0};
        double pitchDeg{0.0};
        double rollDeg{0.0};
    };

    struct ControlCommand
    {
        float speedCmPerSec{0.0f};
        int steeringDeg{0};
    };

    struct SystemStats
    {
        int gpuPercent{-1};
        int emcPercent{-1};
        std::string ramText;
        std::string cpuTempText;
        std::string gpuTempText;
    };
} // namespace common
