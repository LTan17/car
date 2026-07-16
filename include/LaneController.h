#pragma once

#include <opencv2/opencv.hpp>
#include <cstdint>
#include <vector>

class LaneController
{
public:
    struct Config
    {
        int expectedWidth = 640;
        int expectedHeight = 384;

        // Chỉ xử lý phần đường từ horizonRatio xuống đáy ảnh.
        float horizonRatio = 80.0f / 240.0f;
        float checkpointRatio = 115.0f / 240.0f;

        float cruiseSpeedCms = 7.0f;
        float lostLaneSpeedCms = 3.5f;
        int maxSteeringDeg = 50;

        // Giữ đúng độ nhạy của Python: raw_angle / 2.3.
        float steeringDivisor = 2.3f;
        float steeringOffsetDeg = 0.0f;

        // EMA: càng lớn càng mượt nhưng phản ứng càng chậm.
        float angleEmaAlpha = 0.70f;
        float centerEmaAlpha = 0.55f;

        // Không cho góc đổi quá nhanh giữa hai frame.
        float maxAngleStepDeg = 7.0f;

        // Mất làn ngắn hạn: giữ góc cũ và chạy chậm; sau đó dừng.
        int lostFramesBeforeStop = 3;

        // Lọc mask.
        int morphologyKernel = 5;
        int minRoadComponentArea = 1500;
        int minRoadWidthPixels = 30;
        int rowStep = 2;

        bool makeDebugImage = true;
    };

    struct Result
    {
        float speedCms = 0.0f;
        int8_t angleDeg = 0;       // Dương: trái, âm: phải.
        bool stop = true;
        bool valid = false;
        int lostFrames = 0;
        cv::Point targetPoint{-1, -1};
        cv::Mat debugImage;
    };

    LaneController();
    explicit LaneController(const Config& config);

    Result Process(const cv::Mat& mask);
    void Reset();

private:
    struct RowMeasurement
    {
        int y = 0;
        float left = 0.0f;
        float right = 0.0f;
        float center = 0.0f;
    };

    Config config_;
    float filteredAngleDeg_ = 0.0f;
    float filteredTargetX_ = 0.0f;
    float lastValidAngleDeg_ = 0.0f;
    bool hasFilteredTarget_ = false;
    bool hasFilteredAngle_ = false;
    int lostFrames_ = 0;

    cv::Mat PrepareMask(const cv::Mat& input) const;
    cv::Mat KeepLargestRoadComponent(const cv::Mat& binary) const;
    std::vector<RowMeasurement> ExtractRows(const cv::Mat& roadMask,
                                            int horizonY) const;

    bool FitCenterCurve(const std::vector<RowMeasurement>& rows,
                        cv::Vec3d& coefficients) const;

    static double EvaluateQuadratic(const cv::Vec3d& coefficients, double y);
    static float ClampFloat(float value, float low, float high);
    float SmoothAngle(float requestedAngleDeg);
};
