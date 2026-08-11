#pragma once

#include <opencv2/video/tracking.hpp>

class PositionKalmanFilter
{
public:
    explicit PositionKalmanFilter(float accelerationNoiseStdDevCmS2 = 20.0f);

    void Reset(float xCm = 0.0f,
               float yCm = 0.0f,
               float velocityXCmS = 0.0f,
               float velocityYCmS = 0.0f);

    void Predict(float deltaTimeS);

    void UpdateVelocity(float velocityXCmS,
                        float velocityYCmS,
                        float measurementNoiseStdDevCmS);

    void UpdatePosition(float xCm,
                        float yCm,
                        float measurementNoiseStdDevCm);

    float X() const;
    float Y() const;
    float VelocityX() const;
    float VelocityY() const;

private:
    void Correct(float firstValue,
                 float secondValue,
                 int firstStateIndex,
                 int secondStateIndex,
                 float measurementNoiseStdDev);

    cv::KalmanFilter filter_;
    cv::Mat measurement_;
    float accelerationNoiseVarianceCmS4_;
};
