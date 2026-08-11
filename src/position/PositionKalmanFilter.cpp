#include "position/PositionKalmanFilter.h"

#include <cmath>
#include <stdexcept>
#include <string>

namespace
{
    constexpr int STATE_X = 0;
    constexpr int STATE_Y = 1;
    constexpr int STATE_VX = 2;
    constexpr int STATE_VY = 3;

    void RequireFinite(float value, const char *name)
    {
        if (!std::isfinite(value))
        {
            throw std::invalid_argument(std::string(name) + " must be finite");
        }
    }
} // namespace

PositionKalmanFilter::PositionKalmanFilter(
    float accelerationNoiseStdDevCmS2)
    : filter_(4, 2, 0, CV_32F),
      measurement_(cv::Mat::zeros(2, 1, CV_32F)),
      accelerationNoiseVarianceCmS4_(accelerationNoiseStdDevCmS2 * accelerationNoiseStdDevCmS2)
{
    if (!std::isfinite(accelerationNoiseStdDevCmS2) || accelerationNoiseStdDevCmS2 <= 0.0f)
    {
        throw std::invalid_argument("acceleration noise standard deviation must be greater than 0");
    }

    filter_.transitionMatrix = cv::Mat::eye(4, 4, CV_32F);
    filter_.measurementMatrix = cv::Mat::zeros(2, 4, CV_32F);
    filter_.processNoiseCov = cv::Mat::zeros(4, 4, CV_32F);
    filter_.measurementNoiseCov = cv::Mat::eye(2, 2, CV_32F);
    filter_.errorCovPost = cv::Mat::eye(4, 4, CV_32F);

    Reset();
}

void PositionKalmanFilter::Reset(float xCm, float yCm, float velocityXCmS, float velocityYCmS)
{
    RequireFinite(xCm, "x");
    RequireFinite(yCm, "y");
    RequireFinite(velocityXCmS, "velocity x");
    RequireFinite(velocityYCmS, "velocity y");

    filter_.statePost = cv::Mat::zeros(4, 1, CV_32F);
    filter_.statePost.at<float>(STATE_X) = xCm;
    filter_.statePost.at<float>(STATE_Y) = yCm;
    filter_.statePost.at<float>(STATE_VX) = velocityXCmS;
    filter_.statePost.at<float>(STATE_VY) = velocityYCmS;
    filter_.statePost.copyTo(filter_.statePre);

    filter_.errorCovPost = cv::Mat::eye(4, 4, CV_32F);
    filter_.errorCovPost.at<float>(STATE_VX, STATE_VX) = 25.0f;
    filter_.errorCovPost.at<float>(STATE_VY, STATE_VY) = 25.0f;
    filter_.errorCovPost.copyTo(filter_.errorCovPre);
}

void PositionKalmanFilter::Predict(float deltaTimeS)
{
    if (!std::isfinite(deltaTimeS) || deltaTimeS <= 0.0f)
    {
        throw std::invalid_argument("delta time must be greater than 0");
    }

    const float dt2 = deltaTimeS * deltaTimeS;
    const float dt3 = dt2 * deltaTimeS;
    const float dt4 = dt2 * dt2;
    const float q = accelerationNoiseVarianceCmS4_;

    filter_.transitionMatrix = (cv::Mat_<float>(4, 4) << 1.0f, 0.0f, deltaTimeS, 0.0f,
                                0.0f, 1.0f, 0.0f, deltaTimeS,
                                0.0f, 0.0f, 1.0f, 0.0f,
                                0.0f, 0.0f, 0.0f, 1.0f);

    filter_.processNoiseCov = (cv::Mat_<float>(4, 4) << 0.25f * dt4 * q, 0.0f, 0.5f * dt3 * q, 0.0f,
                               0.0f, 0.25f * dt4 * q, 0.0f, 0.5f * dt3 * q,
                               0.5f * dt3 * q, 0.0f, dt2 * q, 0.0f,
                               0.0f, 0.5f * dt3 * q, 0.0f, dt2 * q);

    filter_.predict();
}

void PositionKalmanFilter::UpdateVelocity(float velocityXCmS, float velocityYCmS, float measurementNoiseStdDevCmS)
{
    Correct(velocityXCmS, velocityYCmS, STATE_VX, STATE_VY, measurementNoiseStdDevCmS);
}

void PositionKalmanFilter::UpdatePosition(float xCm, float yCm, float measurementNoiseStdDevCm)
{
    Correct(xCm, yCm, STATE_X, STATE_Y, measurementNoiseStdDevCm);
}

float PositionKalmanFilter::X() const
{
    return filter_.statePost.at<float>(STATE_X);
}

float PositionKalmanFilter::Y() const
{
    return filter_.statePost.at<float>(STATE_Y);
}

float PositionKalmanFilter::VelocityX() const
{
    return filter_.statePost.at<float>(STATE_VX);
}

float PositionKalmanFilter::VelocityY() const
{
    return filter_.statePost.at<float>(STATE_VY);
}

void PositionKalmanFilter::Correct(float firstValue, float secondValue, int firstStateIndex,
                                   int secondStateIndex, float measurementNoiseStdDev)
{
    RequireFinite(firstValue, "measurement first value");
    RequireFinite(secondValue, "measurement second value");

    if (!std::isfinite(measurementNoiseStdDev) ||
        measurementNoiseStdDev <= 0.0f)
    {
        throw std::invalid_argument("measurement noise standard deviation must be greater than 0");
    }

    filter_.measurementMatrix.setTo(0.0f);
    filter_.measurementMatrix.at<float>(0, firstStateIndex) = 1.0f;
    filter_.measurementMatrix.at<float>(1, secondStateIndex) = 1.0f;

    const float variance = measurementNoiseStdDev * measurementNoiseStdDev;
    filter_.measurementNoiseCov = cv::Mat::eye(2, 2, CV_32F) * variance;

    measurement_.at<float>(0) = firstValue;
    measurement_.at<float>(1) = secondValue;
    filter_.correct(measurement_);

    filter_.statePost.copyTo(filter_.statePre);
    filter_.errorCovPost.copyTo(filter_.errorCovPre);
}
