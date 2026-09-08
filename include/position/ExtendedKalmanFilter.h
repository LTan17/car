#pragma once

#include <opencv2/core.hpp>

class ExtendedKalmanFilter
{
public:
    static constexpr int STATE_SIZE = 6;

    enum StateIndex
    {
        STATE_X = 0,
        STATE_Y,
        STATE_YAW,
        STATE_VELOCITY_X,
        STATE_VELOCITY_Y,
        STATE_YAW_RATE
    };

    ExtendedKalmanFilter(const cv::Mat &initialState,
                         const cv::Mat &initialCovariance,
                         const cv::Mat &processNoise);

    void Reset(const cv::Mat &state, const cv::Mat &covariance);
    void SetProcessNoise(const cv::Mat &processNoise);
    void SetPosition(float xCm, float yCm);

    void Predict(float deltaTimeS);

    void Update(const cv::Mat &measurement,
                const cv::Mat &measurementMatrix,
                const cv::Mat &measurementCovariance);

    void UpdateYaw(float yawRad, float yawVariance);

    const cv::Mat &State() const;
    const cv::Mat &Covariance() const;

    float X() const;
    float Y() const;
    float Yaw() const;
    float VelocityX() const;
    float VelocityY() const;
    float YawRate() const;

private:
    static float NormalizeAngle(float angleRad);
    static void ValidateState(const cv::Mat &state);
    static void ValidateCovariance(const cv::Mat &matrix, const char *name);
    static void ValidateFiniteMatrix(const cv::Mat &matrix, const char *name);

    void ApplyUpdate(const cv::Mat &innovation,
                     const cv::Mat &measurementMatrix,
                     const cv::Mat &measurementCovariance);

    cv::Mat state_;
    cv::Mat covariance_;
    cv::Mat processNoise_;
};
