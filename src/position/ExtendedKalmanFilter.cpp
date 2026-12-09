#include "position/ExtendedKalmanFilter.h"

#include <cmath>
#include <stdexcept>
#include <string>

namespace
{
    constexpr float PI = 3.14159265358979323846f;

    void RequireMatrixShape(const cv::Mat &matrix, int rows, int columns, const char *name)
    {
        if (matrix.rows != rows || matrix.cols != columns || matrix.type() != CV_32F)
        {
            throw std::invalid_argument(
                std::string(name) + " must be a " + std::to_string(rows) + "x" +
                std::to_string(columns) + " CV_32F matrix");
        }
    }
} // namespace

ExtendedKalmanFilter::ExtendedKalmanFilter(const cv::Mat &initialState, const cv::Mat &initialCovariance, const cv::Mat &processNoise)
{
    SetProcessNoise(processNoise);
    Reset(initialState, initialCovariance);
}

void ExtendedKalmanFilter::Reset(const cv::Mat &state, const cv::Mat &covariance)
{
    ValidateState(state);
    ValidateCovariance(covariance, "initial covariance");

    state_ = state.clone();
    state_.at<float>(STATE_YAW) = NormalizeAngle(state_.at<float>(STATE_YAW));
    covariance_ = 0.5f * (covariance + covariance.t());
}

void ExtendedKalmanFilter::SetProcessNoise(const cv::Mat &processNoise)
{
    ValidateCovariance(processNoise, "process noise");
    processNoise_ = 0.5f * (processNoise + processNoise.t());
}

void ExtendedKalmanFilter::SetPosition(float xCm, float yCm)
{
    if (!std::isfinite(xCm) || !std::isfinite(yCm))
    {
        throw std::invalid_argument("position must be finite");
    }

    state_.at<float>(STATE_X) = xCm;
    state_.at<float>(STATE_Y) = yCm;
}

void ExtendedKalmanFilter::Predict(float deltaTimeS)
{
    if (!std::isfinite(deltaTimeS) || deltaTimeS <= 0.0f)
    {
        throw std::invalid_argument("delta time must be greater than 0");
    }

    const float yaw = state_.at<float>(STATE_YAW);
    const float velocityX = state_.at<float>(STATE_VELOCITY_X);
    const float velocityY = state_.at<float>(STATE_VELOCITY_Y);
    const float yawRate = state_.at<float>(STATE_YAW_RATE);
    const float sinYaw = std::sin(yaw);
    const float cosYaw = std::cos(yaw);

    cv::Mat transition = cv::Mat::eye(STATE_SIZE, STATE_SIZE, CV_32F);
    transition.at<float>(STATE_X, STATE_YAW) = (-velocityX * sinYaw + velocityY * cosYaw) * deltaTimeS;
    transition.at<float>(STATE_X, STATE_VELOCITY_X) = cosYaw * deltaTimeS;
    transition.at<float>(STATE_X, STATE_VELOCITY_Y) = sinYaw * deltaTimeS;
    transition.at<float>(STATE_Y, STATE_YAW) = (-velocityX * cosYaw - velocityY * sinYaw) * deltaTimeS;
    transition.at<float>(STATE_Y, STATE_VELOCITY_X) = -sinYaw * deltaTimeS;
    transition.at<float>(STATE_Y, STATE_VELOCITY_Y) = cosYaw * deltaTimeS;
    transition.at<float>(STATE_YAW, STATE_YAW_RATE) = deltaTimeS;

    state_.at<float>(STATE_X) += (velocityX * cosYaw + velocityY * sinYaw) * deltaTimeS;
    state_.at<float>(STATE_Y) += (-velocityX * sinYaw + velocityY * cosYaw) * deltaTimeS;
    state_.at<float>(STATE_YAW) = NormalizeAngle(yaw + yawRate * deltaTimeS);

    covariance_ = transition * covariance_ * transition.t() + processNoise_;
    covariance_ = 0.5f * (covariance_ + covariance_.t());
}

void ExtendedKalmanFilter::Update(const cv::Mat &measurement, const cv::Mat &measurementMatrix, const cv::Mat &measurementCovariance)
{
    if (measurement.empty() || measurement.cols != 1 || measurement.type() != CV_32F)
    {
        throw std::invalid_argument("measurement must be a non-empty CV_32F column vector");
    }

    const int measurementSize = measurement.rows;
    RequireMatrixShape(measurementMatrix, measurementSize, STATE_SIZE, "measurement matrix");
    RequireMatrixShape(measurementCovariance, measurementSize, measurementSize, "measurement covariance");
    ValidateFiniteMatrix(measurement, "measurement");
    ValidateFiniteMatrix(measurementMatrix, "measurement matrix");
    ValidateFiniteMatrix(measurementCovariance, "measurement covariance");

    if (cv::norm(measurementCovariance - measurementCovariance.t(), cv::NORM_INF) > 1.0e-5)
    {
        throw std::invalid_argument("measurement covariance must be symmetric");
    }
    for (int index = 0; index < measurementSize; ++index)
    {
        if (measurementCovariance.at<float>(index, index) <= 0.0f)
        {
            throw std::invalid_argument("measurement covariance diagonal must be greater than 0");
        }
    }

    ApplyUpdate(measurement - measurementMatrix * state_, measurementMatrix, measurementCovariance);
}

void ExtendedKalmanFilter::UpdateYaw(float yawRad, float yawVariance)
{
    if (!std::isfinite(yawRad))
    {
        throw std::invalid_argument("yaw measurement must be finite");
    }
    if (!std::isfinite(yawVariance) || yawVariance <= 0.0f)
    {
        throw std::invalid_argument("yaw variance must be greater than 0");
    }

    cv::Mat measurementMatrix = cv::Mat::zeros(1, STATE_SIZE, CV_32F);
    measurementMatrix.at<float>(0, STATE_YAW) = 1.0f;
    const cv::Mat innovation = (cv::Mat_<float>(1, 1) << NormalizeAngle(yawRad - state_.at<float>(STATE_YAW)));
    const cv::Mat measurementCovariance = (cv::Mat_<float>(1, 1) << yawVariance);

    ApplyUpdate(innovation, measurementMatrix, measurementCovariance);
    state_.at<float>(STATE_YAW) = NormalizeAngle(state_.at<float>(STATE_YAW));
}

const cv::Mat &ExtendedKalmanFilter::State() const
{
    return state_;
}

const cv::Mat &ExtendedKalmanFilter::Covariance() const
{
    return covariance_;
}

float ExtendedKalmanFilter::X() const
{
    return state_.at<float>(STATE_X);
}

float ExtendedKalmanFilter::Y() const
{
    return state_.at<float>(STATE_Y);
}

float ExtendedKalmanFilter::Yaw() const
{
    return state_.at<float>(STATE_YAW);
}

float ExtendedKalmanFilter::VelocityX() const
{
    return state_.at<float>(STATE_VELOCITY_X);
}

float ExtendedKalmanFilter::VelocityY() const
{
    return state_.at<float>(STATE_VELOCITY_Y);
}

float ExtendedKalmanFilter::YawRate() const
{
    return state_.at<float>(STATE_YAW_RATE);
}

float ExtendedKalmanFilter::NormalizeAngle(float angleRad)
{
    return std::remainder(angleRad, 2.0f * PI);
}

void ExtendedKalmanFilter::ValidateState(const cv::Mat &state)
{
    RequireMatrixShape(state, STATE_SIZE, 1, "state");
    ValidateFiniteMatrix(state, "state");
}

void ExtendedKalmanFilter::ValidateCovariance(const cv::Mat &matrix, const char *name)
{
    RequireMatrixShape(matrix, STATE_SIZE, STATE_SIZE, name);
    ValidateFiniteMatrix(matrix, name);

    for (int index = 0; index < STATE_SIZE; ++index)
    {
        if (matrix.at<float>(index, index) < 0.0f)
        {
            throw std::invalid_argument(std::string(name) + " diagonal must not be negative");
        }
    }
}

void ExtendedKalmanFilter::ValidateFiniteMatrix(const cv::Mat &matrix, const char *name)
{
    if (!cv::checkRange(matrix))
    {
        throw std::invalid_argument(std::string(name) + " must contain only finite values");
    }
}

void ExtendedKalmanFilter::ApplyUpdate(const cv::Mat &innovation, const cv::Mat &measurementMatrix, const cv::Mat &measurementCovariance)
{
    const cv::Mat innovationCovariance = measurementMatrix * covariance_ * measurementMatrix.t() + measurementCovariance;
    const cv::Mat covarianceMeasurementTranspose = covariance_ * measurementMatrix.t();

    cv::Mat kalmanGainTranspose;
    bool solved = cv::solve(innovationCovariance, covarianceMeasurementTranspose.t(), kalmanGainTranspose, cv::DECOMP_CHOLESKY);
    if (!solved)
    {
        solved = cv::solve(innovationCovariance, covarianceMeasurementTranspose.t(), kalmanGainTranspose, cv::DECOMP_SVD);
    }
    if (!solved)
    {
        throw std::runtime_error("cannot solve EKF innovation covariance");
    }

    const cv::Mat kalmanGain = kalmanGainTranspose.t();
    state_ += kalmanGain * innovation;
    state_.at<float>(STATE_YAW) = NormalizeAngle(state_.at<float>(STATE_YAW));

    const cv::Mat identity = cv::Mat::eye(STATE_SIZE, STATE_SIZE, CV_32F);
    const cv::Mat correction = identity - kalmanGain * measurementMatrix;
    covariance_ = correction * covariance_ * correction.t() + kalmanGain * measurementCovariance * kalmanGain.t();
    covariance_ = 0.5f * (covariance_ + covariance_.t());
}
