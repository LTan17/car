#include "control/LaneController.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace
{
constexpr double kRadToDeg = 180.0 / CV_PI;
}

LaneController::LaneController()
    : config_()
{
}

LaneController::LaneController(const Config& config)
    : config_(config)
{
}

void LaneController::Reset()
{
    filteredAngleDeg_ = 0.0f;
    filteredTargetX_ = 0.0f;
    lastValidAngleDeg_ = 0.0f;
    hasFilteredTarget_ = false;
    hasFilteredAngle_ = false;
    lostFrames_ = 0;
}

float LaneController::ClampFloat(float value, float low, float high)
{
    return std::max(low, std::min(value, high));
}

cv::Mat LaneController::PrepareMask(const cv::Mat& input) const
{
    if (input.empty())
        return {};

    cv::Mat gray;
    if (input.channels() == 1)
        gray = input;
    else
        cv::cvtColor(input, gray, cv::COLOR_BGR2GRAY);

    if (gray.depth() != CV_8U)
        gray.convertTo(gray, CV_8U);

    cv::Mat binary;
    // Chịu được cả mask chính xác 0/255 và mask có giá trị lưng chừng.
    cv::threshold(gray, binary, 127, 255, cv::THRESH_BINARY);

    int kernelSize = std::max(1, config_.morphologyKernel);
    if ((kernelSize & 1) == 0)
        ++kernelSize;

    const cv::Mat kernel = cv::getStructuringElement(
        cv::MORPH_ELLIPSE, cv::Size(kernelSize, kernelSize));

    // OPEN xóa đốm trắng; CLOSE lấp lỗ đen nhỏ trong mặt đường.
    cv::morphologyEx(binary, binary, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(binary, binary, cv::MORPH_CLOSE, kernel,
                     cv::Point(-1, -1), 2);

    return binary;
}

cv::Mat LaneController::KeepLargestRoadComponent(const cv::Mat& binary) const
{
    if (binary.empty())
        return {};

    cv::Mat labels, stats, centroids;
    const int count = cv::connectedComponentsWithStats(
        binary, labels, stats, centroids, 8, CV_32S);

    int bestLabel = -1;
    int bestScore = -1;
    const int imageBottom = binary.rows - 1;

    for (int label = 1; label < count; ++label)
    {
        const int area = stats.at<int>(label, cv::CC_STAT_AREA);
        if (area < config_.minRoadComponentArea)
            continue;

        const int top = stats.at<int>(label, cv::CC_STAT_TOP);
        const int height = stats.at<int>(label, cv::CC_STAT_HEIGHT);
        const int bottom = top + height - 1;

        // Ưu tiên vùng lớn và chạm/gần đáy ảnh vì mặt đường phải đi vào xe.
        const int bottomBonus = std::max(0, 2000 - 20 * (imageBottom - bottom));
        const int score = area + bottomBonus;

        if (score > bestScore)
        {
            bestScore = score;
            bestLabel = label;
        }
    }

    if (bestLabel < 0)
        return cv::Mat::zeros(binary.size(), CV_8UC1);

    cv::Mat roadMask = (labels == bestLabel);
    roadMask.convertTo(roadMask, CV_8U, 255.0);
    return roadMask;
}

std::vector<LaneController::RowMeasurement>
LaneController::ExtractRows(const cv::Mat& roadMask, int horizonY) const
{
    std::vector<RowMeasurement> rows;
    if (roadMask.empty())
        return rows;

    const int step = std::max(1, config_.rowStep);

    for (int y = roadMask.rows - 1; y >= horizonY; y -= step)
    {
        const uchar* row = roadMask.ptr<uchar>(y);

        // Lấy đoạn trắng liên tục dài nhất, thay vì pixel trắng đầu/cuối toàn hàng.
        // Nhờ vậy đốm nhiễu ở hai mép ảnh không kéo sai biên làn.
        int bestStart = -1;
        int bestEnd = -1;
        int runStart = -1;

        for (int x = 0; x <= roadMask.cols; ++x)
        {
            const bool white = x < roadMask.cols && row[x] != 0;

            if (white && runStart < 0)
                runStart = x;

            if ((!white || x == roadMask.cols) && runStart >= 0)
            {
                const int runEnd = x - 1;
                if (bestStart < 0 || runEnd - runStart > bestEnd - bestStart)
                {
                    bestStart = runStart;
                    bestEnd = runEnd;
                }
                runStart = -1;
            }
        }

        if (bestStart < 0)
            continue;

        const int width = bestEnd - bestStart + 1;
        if (width < config_.minRoadWidthPixels)
            continue;

        RowMeasurement measurement;
        measurement.y = y;
        measurement.left = static_cast<float>(bestStart);
        measurement.right = static_cast<float>(bestEnd);
        measurement.center = 0.5f * (measurement.left + measurement.right);
        rows.push_back(measurement);
    }

    return rows;
}

bool LaneController::FitCenterCurve(const std::vector<RowMeasurement>& rows,
                                    cv::Vec3d& coefficients) const
{
    if (rows.size() < 8)
        return false;

    cv::Mat A(static_cast<int>(rows.size()), 3, CV_64F);
    cv::Mat b(static_cast<int>(rows.size()), 1, CV_64F);

    for (int i = 0; i < static_cast<int>(rows.size()); ++i)
    {
        const double y = static_cast<double>(rows[i].y);
        A.at<double>(i, 0) = y * y;
        A.at<double>(i, 1) = y;
        A.at<double>(i, 2) = 1.0;
        b.at<double>(i, 0) = static_cast<double>(rows[i].center);
    }

    cv::Mat solution;
    if (!cv::solve(A, b, solution, cv::DECOMP_SVD))
        return false;

    coefficients[0] = solution.at<double>(0, 0);
    coefficients[1] = solution.at<double>(1, 0);
    coefficients[2] = solution.at<double>(2, 0);
    return true;
}

double LaneController::EvaluateQuadratic(const cv::Vec3d& coefficients,
                                         double y)
{
    return coefficients[0] * y * y + coefficients[1] * y + coefficients[2];
}

float LaneController::SmoothAngle(float requestedAngleDeg)
{
    requestedAngleDeg = ClampFloat(
        requestedAngleDeg,
        -static_cast<float>(config_.maxSteeringDeg),
        static_cast<float>(config_.maxSteeringDeg));

    if (!hasFilteredAngle_)
    {
        filteredAngleDeg_ = requestedAngleDeg;
        hasFilteredAngle_ = true;
        return filteredAngleDeg_;
    }

    const float ema = config_.angleEmaAlpha * filteredAngleDeg_ +
                      (1.0f - config_.angleEmaAlpha) * requestedAngleDeg;

    const float delta = ClampFloat(
        ema - filteredAngleDeg_,
        -config_.maxAngleStepDeg,
        config_.maxAngleStepDeg);

    filteredAngleDeg_ += delta;
    filteredAngleDeg_ = ClampFloat(
        filteredAngleDeg_,
        -static_cast<float>(config_.maxSteeringDeg),
        static_cast<float>(config_.maxSteeringDeg));

    return filteredAngleDeg_;
}

LaneController::Result LaneController::Process(const cv::Mat& mask)
{
    Result result;

    cv::Mat binary = PrepareMask(mask);
    if (binary.empty())
    {
        ++lostFrames_;
        result.lostFrames = lostFrames_;
        return result;
    }

    const int width = binary.cols;
    const int height = binary.rows;
    const int horizonY = std::max(0, std::min(
        height - 1,
        static_cast<int>(std::lround(config_.horizonRatio * height))));
    const int checkpointY = std::max(horizonY, std::min(
        height - 2,
        static_cast<int>(std::lround(config_.checkpointRatio * height))));

    cv::Mat roadMask = KeepLargestRoadComponent(binary);
    const std::vector<RowMeasurement> rows = ExtractRows(roadMask, horizonY);

    cv::Vec3d centerCurve;
    const bool curveValid = FitCenterCurve(rows, centerCurve);

    if (!curveValid)
    {
        ++lostFrames_;
        result.lostFrames = lostFrames_;

        if (lostFrames_ < config_.lostFramesBeforeStop && hasFilteredAngle_)
        {
            result.valid = false;
            result.stop = false;
            result.speedCms = config_.lostLaneSpeedCms;
            result.angleDeg = static_cast<int8_t>(std::lround(lastValidAngleDeg_));
        }
        else
        {
            result.stop = true;
            result.speedCms = 0.0f;
            result.angleDeg = 0;
        }

        if (config_.makeDebugImage)
        {
            cv::cvtColor(binary, result.debugImage, cv::COLOR_GRAY2BGR);
            cv::putText(result.debugImage, "LANE LOST",
                        cv::Point(15, 30), cv::FONT_HERSHEY_SIMPLEX,
                        0.8, cv::Scalar(0, 0, 255), 2);
        }
        return result;
    }

    lostFrames_ = 0;

    float targetX = static_cast<float>(EvaluateQuadratic(centerCurve, checkpointY));
    targetX = ClampFloat(targetX, 0.0f, static_cast<float>(width - 1));

    if (!hasFilteredTarget_)
    {
        filteredTargetX_ = targetX;
        hasFilteredTarget_ = true;
    }
    else
    {
        filteredTargetX_ = config_.centerEmaAlpha * filteredTargetX_ +
                           (1.0f - config_.centerEmaAlpha) * targetX;
    }

    const float vehicleX = 0.5f * static_cast<float>(width - 1);
    const float vehicleY = static_cast<float>(height - 1);
    const float forwardDistance = std::max(1.0f, vehicleY - checkpointY);

    // target ở bên trái => vehicleX-targetX > 0 => góc dương (quay trái).
    const float geometricAngleDeg = static_cast<float>(
        std::atan2(vehicleX - filteredTargetX_, forwardDistance) * kRadToDeg);

    float requestedAngleDeg = geometricAngleDeg / config_.steeringDivisor;
    requestedAngleDeg += config_.steeringOffsetDeg;

    const float smoothAngleDeg = SmoothAngle(requestedAngleDeg);
    lastValidAngleDeg_ = smoothAngleDeg;

    result.valid = true;
    result.stop = false;
    result.speedCms = config_.cruiseSpeedCms;
    result.angleDeg = static_cast<int8_t>(std::lround(smoothAngleDeg));
    result.lostFrames = 0;
    result.targetPoint = cv::Point(
        static_cast<int>(std::lround(filteredTargetX_)), checkpointY);

    if (config_.makeDebugImage)
    {
        cv::cvtColor(roadMask, result.debugImage, cv::COLOR_GRAY2BGR);

        for (const RowMeasurement& row : rows)
        {
            cv::circle(result.debugImage,
                       cv::Point(static_cast<int>(row.left), row.y),
                       1, cv::Scalar(255, 0, 0), -1);
            cv::circle(result.debugImage,
                       cv::Point(static_cast<int>(row.right), row.y),
                       1, cv::Scalar(0, 0, 255), -1);
        }

        for (int y = height - 1; y >= horizonY; y -= 3)
        {
            const int x = static_cast<int>(std::lround(
                EvaluateQuadratic(centerCurve, y)));
            if (x >= 0 && x < width)
                cv::circle(result.debugImage, cv::Point(x, y),
                           2, cv::Scalar(0, 255, 0), -1);
        }

        cv::circle(result.debugImage, result.targetPoint,
                   6, cv::Scalar(0, 255, 255), -1);
        cv::line(result.debugImage,
                 cv::Point(static_cast<int>(vehicleX), height - 1),
                 result.targetPoint, cv::Scalar(255, 255, 0), 2);

        const std::string text = "angle=" +
            std::to_string(static_cast<int>(result.angleDeg)) +
            " speed=" + std::to_string(result.speedCms);
        cv::putText(result.debugImage, text,
                    cv::Point(15, 30), cv::FONT_HERSHEY_SIMPLEX,
                    0.7, cv::Scalar(0, 255, 255), 2);
    }

    return result;
}
