#include "hardware/Motor.h"
#include "hardware/Servo.h"
#include "position/ExtendedKalmanFilter.h"
#include "sensor/BNO055.h"
#include "sensor/UWB.h"
#include "sensor/pmw3901.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace
{
    volatile std::sig_atomic_t stopRequested = 0;

    constexpr float PI = 3.14159265358979323846f;
    constexpr float BNO_YAW_NOISE_STD_DEV_DEG = 0.1f;
    constexpr float BNO_YAW_RATE_NOISE_STD_DEV_DEG_S = 0.1f;
    constexpr float ENCODER_VELOCITY_NOISE_STD_DEV_CM_S = 0.39f;
    constexpr float ENCODER_POSE_VARIANCE_X_CM2 = 0.6f;
    constexpr float ENCODER_POSE_VARIANCE_Y_CM2 = 0.6f;
    constexpr float OPTICAL_LOW_PASS_ALPHA = 0.386f;
    constexpr float UWB_POSITION_OFFSET_X_CM = 150.0f;
    constexpr float UWB_POSITION_OFFSET_Y_CM = 70.0f;
    constexpr float UWB_POSITION_OFFSET_Z_CM = 190.0f;
    constexpr float UWB_FORWARD_FROM_REAR_AXLE_CM = 0.0f;
    constexpr float UWB_LEFT_FROM_REAR_AXLE_CM = 0.0f;
    constexpr float UWB_LOW_PASS_CUTOFF_HZ = 1.0f;
    constexpr float UWB_MILLIMETERS_TO_CENTIMETERS = 0.1f;
    constexpr int UWB_READ_INTERVAL_MS = 120;
    constexpr int UWB_READ_TIMEOUT_MS = 100;

    struct OpticalVariance
    {
        float x;
        float y;
    };

    OpticalVariance LookupOpticalVariance(int steeringAngleDeg)
    {
        const int absoluteAngleDeg = std::abs(steeringAngleDeg);
        if (absoluteAngleDeg <= 10)
        {
            return {1.8f, 1.0f};
        }
        if (absoluteAngleDeg <= 20)
        {
            return {0.9f, 0.9f};
        }
        return {0.6f, 0.7f};
    }

    float LookupUwbPositionNoise(int qualityFactor)
    {
        if (qualityFactor < 20)
        {
            return 2.0f;
        }
        if (qualityFactor < 50)
        {
            return 1.2f;
        }
        if (qualityFactor < 70)
        {
            return 0.7f;
        }
        return 0.3f;
    }

    class TerminalInput
    {
    public:
        ~TerminalInput()
        {
            Restore();
        }

        TerminalInput(const TerminalInput &) = delete;
        TerminalInput &operator=(const TerminalInput &) = delete;

        TerminalInput() = default;

        bool Enable()
        {
            if (!isatty(STDIN_FILENO) || tcgetattr(STDIN_FILENO, &originalSettings_) != 0)
            {
                return false;
            }

            termios settings = originalSettings_;
            settings.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
            settings.c_cc[VMIN] = 0;
            settings.c_cc[VTIME] = 0;
            if (tcsetattr(STDIN_FILENO, TCSANOW, &settings) != 0)
            {
                return false;
            }

            enabled_ = true;
            return true;
        }

        bool ReadKey(char *key) const
        {
            return key != nullptr && ::read(STDIN_FILENO, key, 1) == 1;
        }

    private:
        void Restore()
        {
            if (enabled_)
            {
                tcsetattr(STDIN_FILENO, TCSANOW, &originalSettings_);
                enabled_ = false;
            }
        }

        termios originalSettings_{};
        bool enabled_ = false;
    };

    void HandleSignal(int signal)
    {
        if (signal == SIGINT)
        {
            stopRequested = 1;
        }
    }

    float DegreeToRadian(float degree)
    {
        return degree * PI / 180.0f;
    }

    float RadianToDegree(float radian)
    {
        return radian * 180.0f / PI;
    }

    float NormalizeAngleDeg(float angleDeg)
    {
        return std::remainder(angleDeg, 360.0f);
    }

    float GetVehicleYawDeg(const BNO055::Data &data)
    {
        float yawDeg = 360.0f - static_cast<float>(data.eulerDeg.x);
        if (yawDeg >= 360.0f)
        {
            yawDeg -= 360.0f;
        }
        return yawDeg;
    }

    bool ReadBnoMotion(BNO055 &bno, float *yawDeg, float *yawRateDegS)
    {
        BNO055::Data data;
        if (!bno.read(data))
        {
            std::cerr << "BNO055 read failed: " << bno.lastError() << '\n';
            return false;
        }

        *yawDeg = GetVehicleYawDeg(data);
        *yawRateDegS = static_cast<float>(data.gyroscopeDegPerSec.z - bno.yawRateBiasDegPerSec());
        return true;
    }

    bool IsValidOpticalVelocity(const PMW3901::Velocity &velocity)
    {
        return velocity.delta_time_s > 0.0 &&
               velocity.motion_detected &&
               !velocity.rejected_as_false_motion &&
               std::isfinite(velocity.vx_cm_s) &&
               std::isfinite(velocity.vy_cm_s);
    }

    cv::Mat MakeDiagonal(float x, float y, float yaw, float velocityX, float velocityY, float yawRate)
    {
        cv::Mat matrix = cv::Mat::zeros(ExtendedKalmanFilter::STATE_SIZE, ExtendedKalmanFilter::STATE_SIZE, CV_32F);
        matrix.at<float>(ExtendedKalmanFilter::STATE_X,
                         ExtendedKalmanFilter::STATE_X) = x;
        matrix.at<float>(ExtendedKalmanFilter::STATE_Y,
                         ExtendedKalmanFilter::STATE_Y) = y;
        matrix.at<float>(ExtendedKalmanFilter::STATE_YAW,
                         ExtendedKalmanFilter::STATE_YAW) = yaw;
        matrix.at<float>(ExtendedKalmanFilter::STATE_VELOCITY_X,
                         ExtendedKalmanFilter::STATE_VELOCITY_X) = velocityX;
        matrix.at<float>(ExtendedKalmanFilter::STATE_VELOCITY_Y,
                         ExtendedKalmanFilter::STATE_VELOCITY_Y) = velocityY;
        matrix.at<float>(ExtendedKalmanFilter::STATE_YAW_RATE,
                         ExtendedKalmanFilter::STATE_YAW_RATE) = yawRate;
        return matrix;
    }

    ExtendedKalmanFilter MakeFilter()
    {
        const cv::Mat initialState = cv::Mat::zeros(ExtendedKalmanFilter::STATE_SIZE, 1, CV_32F);
        const cv::Mat initialCovariance = MakeDiagonal(25.0f, 25.0f, DegreeToRadian(10.0f) * DegreeToRadian(10.0f),
                                                       25.0f, 25.0f, DegreeToRadian(5.0f) * DegreeToRadian(5.0f));
        const cv::Mat processNoise = MakeDiagonal(0.01f, 0.01f, 0.0001f, 1.0f, 1.0f, 0.001f);
        return ExtendedKalmanFilter(initialState, initialCovariance, processNoise);
    }

    void UpdateEncoder(ExtendedKalmanFilter &filter, float velocityCmS, float variance)
    {
        cv::Mat measurementMatrix = cv::Mat::zeros(1, ExtendedKalmanFilter::STATE_SIZE, CV_32F);
        measurementMatrix.at<float>(0, ExtendedKalmanFilter::STATE_VELOCITY_Y) = 1.0f;
        filter.Update((cv::Mat_<float>(1, 1) << velocityCmS), measurementMatrix, (cv::Mat_<float>(1, 1) << variance));
    }

    void UpdateYawRate(ExtendedKalmanFilter &filter, float yawRateRadS, float variance)
    {
        cv::Mat measurementMatrix = cv::Mat::zeros(1, ExtendedKalmanFilter::STATE_SIZE, CV_32F);
        measurementMatrix.at<float>(0, ExtendedKalmanFilter::STATE_YAW_RATE) = 1.0f;
        filter.Update((cv::Mat_<float>(1, 1) << yawRateRadS), measurementMatrix, (cv::Mat_<float>(1, 1) << variance));
    }

    void UpdateOptical(ExtendedKalmanFilter &filter, float velocityXCmS, float velocityYCmS, float varianceX, float varianceY)
    {
        cv::Mat measurementMatrix = cv::Mat::zeros(2, ExtendedKalmanFilter::STATE_SIZE, CV_32F);
        measurementMatrix.at<float>(0, ExtendedKalmanFilter::STATE_VELOCITY_X) = 1.0f;
        measurementMatrix.at<float>(1, ExtendedKalmanFilter::STATE_VELOCITY_Y) = 1.0f;
        const cv::Mat measurementCovariance = (cv::Mat_<float>(2, 2) << varianceX, 0.0f, 0.0f, varianceY);
        filter.Update((cv::Mat_<float>(2, 1) << velocityXCmS, velocityYCmS), measurementMatrix, measurementCovariance);
    }

    void UpdateEncoderPose(ExtendedKalmanFilter &filter, float positionXCm, float positionYCm)
    {
        cv::Mat measurementMatrix = cv::Mat::zeros(2, ExtendedKalmanFilter::STATE_SIZE, CV_32F);
        measurementMatrix.at<float>(0, ExtendedKalmanFilter::STATE_X) = 1.0f;
        measurementMatrix.at<float>(1, ExtendedKalmanFilter::STATE_Y) = 1.0f;
        const cv::Mat measurementCovariance = (cv::Mat_<float>(2, 2) << ENCODER_POSE_VARIANCE_X_CM2, 0.0f, 0.0f, ENCODER_POSE_VARIANCE_Y_CM2);
        filter.Update((cv::Mat_<float>(2, 1) << positionXCm, positionYCm), measurementMatrix, measurementCovariance);
    }

    void UpdateUwbPosition(ExtendedKalmanFilter &filter, float positionXCm, float positionYCm, float noise)
    {
        cv::Mat measurementMatrix = cv::Mat::zeros(2, ExtendedKalmanFilter::STATE_SIZE, CV_32F);
        measurementMatrix.at<float>(0, ExtendedKalmanFilter::STATE_X) = 1.0f;
        measurementMatrix.at<float>(1, ExtendedKalmanFilter::STATE_Y) = 1.0f;
        const cv::Mat measurementCovariance = (cv::Mat_<float>(2, 2) << noise, 0.0f, 0.0f, noise);
        filter.Update((cv::Mat_<float>(2, 1) << positionXCm, positionYCm), measurementMatrix, measurementCovariance);
    }

    using SteadyClock = std::chrono::steady_clock;

    struct UwbMeasurement
    {
        float positionXCm = 0.0f;
        float positionYCm = 0.0f;
        float positionZCm = 0.0f;
        float noise = 2.0f;
        int qualityFactor = 0;
        std::uint64_t version = 0;
    };

    struct ThreadSharedState
    {
        std::atomic<bool> running{true};
        std::atomic<bool> encoderVelocityReady{false};
        std::atomic<bool> settling{false};
        std::atomic<int> steeringAngleDeg{0};
        std::atomic<float> encoderVelocityCmS{0.0f};
        std::atomic<float> encoderReadTimeMs{0.0f};
        std::atomic<std::uint64_t> encoderVersion{0};
        std::mutex motorMutex;
        std::mutex uwbMutex;
        UwbMeasurement uwbMeasurement;
        std::exception_ptr positionThreadException;
        std::exception_ptr uwbThreadException;
        std::exception_ptr ekfThreadException;
    };

    struct PositionThreadContext
    {
        Motor &motor;
        ThreadSharedState &shared;
        float initialEncoderPositionCm;
        SteadyClock::time_point startTime;
        int logIntervalMs;
    };

    struct EkfThreadContext
    {
        BNO055 &bno;
        PMW3901 &opticalSensor;
        ExtendedKalmanFilter &filter;
        ThreadSharedState &shared;
        float initialYawDeg;
        float yawVariance;
        float yawRateVariance;
        float encoderVariance;
        SteadyClock::time_point startTime;
        int logIntervalMs;
    };

    struct UwbThreadContext
    {
        UWB &uwb;
        ThreadSharedState &shared;
    };

    struct OpticalLowPassState
    {
        bool initialized = false;
        float velocityXCmS = 0.0f;
        float velocityYCmS = 0.0f;
    };

    struct UwbLowPassState
    {
        bool initialized = false;
        float positionXCm = 0.0f;
        float positionYCm = 0.0f;
        float positionZCm = 0.0f;
        SteadyClock::time_point previousSampleTime{};
    };

    void ApplyOpticalLowPass(const PMW3901::Velocity &measurement, OpticalLowPassState *state)
    {
        if (!state->initialized)
        {
            state->velocityXCmS = measurement.vx_cm_s;
            state->velocityYCmS = measurement.vy_cm_s;
            state->initialized = true;
            return;
        }

        state->velocityXCmS = OPTICAL_LOW_PASS_ALPHA * measurement.vx_cm_s + (1.0f - OPTICAL_LOW_PASS_ALPHA) * state->velocityXCmS;
        state->velocityYCmS = OPTICAL_LOW_PASS_ALPHA * measurement.vy_cm_s + (1.0f - OPTICAL_LOW_PASS_ALPHA) * state->velocityYCmS;
    }

    void ApplyUwbLowPass(float positionXCm, float positionYCm, float positionZCm, SteadyClock::time_point sampleTime, UwbLowPassState *state)
    {
        if (!state->initialized)
        {
            state->positionXCm = positionXCm;
            state->positionYCm = positionYCm;
            state->positionZCm = positionZCm;
            state->previousSampleTime = sampleTime;
            state->initialized = true;
            return;
        }

        const float deltaTimeS = std::chrono::duration<float>(sampleTime - state->previousSampleTime).count();
        state->previousSampleTime = sampleTime;

        if (deltaTimeS <= 0.0f)
        {
            return;
        }

        const float rcSeconds = 1.0f / (2.0f * PI * UWB_LOW_PASS_CUTOFF_HZ);
        const float alpha = deltaTimeS / (rcSeconds + deltaTimeS);
        state->positionXCm += alpha * (positionXCm - state->positionXCm);
        state->positionYCm += alpha * (positionYCm - state->positionYCm);
        state->positionZCm += alpha * (positionZCm - state->positionZCm);
    }

    void RunPositionThread(PositionThreadContext context)
    {
        try
        {
            float previousPositionCm = context.initialEncoderPositionCm;
            auto previousReadTime = context.startTime;

            while (context.shared.running.load(std::memory_order_acquire))
            {
                const auto readStartTime = SteadyClock::now();
                float currentPositionCm = 0.0f;
                bool readOk = false;
                {
                    std::lock_guard<std::mutex> lock(context.shared.motorMutex);
                    readOk = context.motor.GetPositionCm(&currentPositionCm);
                }
                const auto readEndTime = SteadyClock::now();

                context.shared.encoderReadTimeMs.store(std::chrono::duration<float, std::milli>(readEndTime - readStartTime).count(), std::memory_order_relaxed);

                if (readOk)
                {
                    const float deltaTimeS =
                        std::chrono::duration<float>(readEndTime - previousReadTime).count();
                    if (deltaTimeS > 0.0f)
                    {
                        const float velocityCmS = (currentPositionCm - previousPositionCm) / deltaTimeS;
                        context.shared.encoderVelocityCmS.store(velocityCmS, std::memory_order_relaxed);
                        context.shared.encoderVelocityReady.store(true, std::memory_order_release);
                        context.shared.encoderVersion.fetch_add(1, std::memory_order_release);
                    }

                    previousPositionCm = currentPositionCm;
                    previousReadTime = readEndTime;
                }
                else
                {
                    std::cerr << "Encoder position read failed\n";
                }

                std::this_thread::sleep_for(std::chrono::milliseconds(context.logIntervalMs));
            }
        }
        catch (...)
        {
            context.shared.positionThreadException = std::current_exception();
            context.shared.running.store(false, std::memory_order_release);
        }
    }

    void RunUwbThread(UwbThreadContext context)
    {
        try
        {
            UwbLowPassState lowPass;
            auto nextReadTime = SteadyClock::now();

            while (context.shared.running.load(std::memory_order_acquire))
            {
                nextReadTime += std::chrono::milliseconds(UWB_READ_INTERVAL_MS);

                UWB::Position rawPosition;
                if (context.uwb.getPosition(rawPosition, std::chrono::milliseconds(UWB_READ_TIMEOUT_MS)))
                {
                    const auto sampleTime = SteadyClock::now();
                    // Move the global UWB origin to the configured (0, 0).
                    const float positionXCm = static_cast<float>(rawPosition.x) * UWB_MILLIMETERS_TO_CENTIMETERS - UWB_POSITION_OFFSET_X_CM;
                    const float positionYCm = static_cast<float>(rawPosition.y) * UWB_MILLIMETERS_TO_CENTIMETERS - UWB_POSITION_OFFSET_Y_CM;
                    const float positionZCm = -static_cast<float>(rawPosition.z) * UWB_MILLIMETERS_TO_CENTIMETERS + UWB_POSITION_OFFSET_Z_CM;
                    if (std::isfinite(positionXCm) && std::isfinite(positionYCm) && std::isfinite(positionZCm))
                    {
                        ApplyUwbLowPass(positionXCm, positionYCm, positionZCm, sampleTime, &lowPass);
                        std::lock_guard<std::mutex> lock(context.shared.uwbMutex);
                        context.shared.uwbMeasurement.positionXCm = lowPass.positionXCm;
                        context.shared.uwbMeasurement.positionYCm = lowPass.positionYCm;
                        context.shared.uwbMeasurement.positionZCm = lowPass.positionZCm;
                        context.shared.uwbMeasurement.noise = LookupUwbPositionNoise(rawPosition.qf);
                        context.shared.uwbMeasurement.qualityFactor = rawPosition.qf;
                        ++context.shared.uwbMeasurement.version;
                    }
                }
                else
                {
                    std::cerr << "UWB position read failed: " << context.uwb.lastError() << '\n';
                }

                const auto now = SteadyClock::now();
                if (nextReadTime < now)
                {
                    nextReadTime = now;
                }
                std::this_thread::sleep_until(nextReadTime);
            }
        }
        catch (...)
        {
            context.shared.uwbThreadException = std::current_exception();
            context.shared.running.store(false, std::memory_order_release);
        }
    }

    void RunEkfThread(EkfThreadContext context)
    {
        try
        {
            auto lastPredictTime = context.startTime;
            std::uint64_t lastEncoderVersion = 0;
            std::uint64_t lastUwbVersion = 0;
            UwbMeasurement uwbMeasurement;
            float uwbRearAxleXCm = 0.0f;
            float uwbRearAxleYCm = 0.0f;
            bool haveUwbRearAxlePosition = false;
            OpticalLowPassState opticalLowPass;
            float opticalPoseXCm = 0.0f;
            float opticalPoseYCm = 0.0f;
            float encoderPoseXCm = 0.0f;
            float encoderPoseYCm = 0.0f;

            while (context.shared.running.load(std::memory_order_acquire))
            {
                const auto now = SteadyClock::now();
                const float deltaTimeS = std::chrono::duration<float>(now - lastPredictTime).count();

                float currentYawDeg = 0.0f;
                float yawRateDegS = 0.0f;
                const auto bnoReadStartTime = SteadyClock::now();
                const bool bnoReadOk = ReadBnoMotion(context.bno, &currentYawDeg, &yawRateDegS);
                const auto bnoReadEndTime = SteadyClock::now();
                const float bnoReadTimeMs = std::chrono::duration<float, std::milli>(bnoReadEndTime - bnoReadStartTime).count();

                if (!bnoReadOk)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(context.logIntervalMs));
                    continue;
                }
                lastPredictTime = now;

                const float relativeYawRad = DegreeToRadian(NormalizeAngleDeg(currentYawDeg - context.initialYawDeg));
                // std::cout << "initialYaw=" << context.initialYawDeg << " currentYaw=" << currentYawDeg;
                // std::cout << " Yaw=" << NormalizeAngleDeg(currentYawDeg - context.initialYawDeg) << std::endl;
                const float yawRateRadS = DegreeToRadian(yawRateDegS);
                const float sinYaw = std::sin(relativeYawRad);
                const float cosYaw = std::cos(relativeYawRad);
                const std::uint64_t encoderVersion = context.shared.encoderVersion.load(std::memory_order_acquire);
                const float encoderVelocityCmS = context.shared.encoderVelocityCmS.load(std::memory_order_relaxed);
                const bool encoderFresh = encoderVersion != lastEncoderVersion;
                lastEncoderVersion = encoderVersion;
                const bool encoderValid = context.shared.encoderVelocityReady.load(std::memory_order_acquire) && std::isfinite(encoderVelocityCmS) && encoderVelocityCmS > -100.0f && encoderVelocityCmS < 100.0f;
                const float encoderVelocityXCmS = encoderValid ? encoderVelocityCmS * sinYaw : 0.0f;
                const float encoderVelocityYCmS = encoderValid ? encoderVelocityCmS * cosYaw : 0.0f;
                const OpticalVariance opticalVariance = LookupOpticalVariance(context.shared.steeringAngleDeg.load(std::memory_order_relaxed));

                bool uwbFresh = false;
                {
        UpdateUwbPosition(context.filter, uwbRearAxleXCm, uwbRearAxleYCm, uwbMeasurement.noise);            std::lock_guard<std::mutex> lock(context.shared.uwbMutex);
                    if (context.shared.uwbMeasurement.version != lastUwbVersion)
                    {
                        uwbMeasurement = context.shared.uwbMeasurement;
                        lastUwbVersion = uwbMeasurement.version;
                        uwbFresh = true;
                    }
                }

                if (encoderValid)
                {
                    encoderPoseXCm += encoderVelocityXCmS * deltaTimeS;
                    encoderPoseYCm += encoderVelocityYCmS * deltaTimeS;
                }

                context.filter.Predict(deltaTimeS);
                context.filter.UpdateYaw(relativeYawRad, context.yawVariance);
                UpdateYawRate(context.filter, yawRateRadS, context.yawRateVariance);
                if (uwbFresh)
                {
                    // At yaw=0: +Y is forward and +X is left. The UWB is
                    // mounted 15 cm forward and 2 cm left of the rear axle.
                    uwbRearAxleXCm = uwbMeasurement.positionXCm - UWB_FORWARD_FROM_REAR_AXLE_CM * sinYaw - UWB_LEFT_FROM_REAR_AXLE_CM * cosYaw;
                    uwbRearAxleYCm = uwbMeasurement.positionYCm - UWB_FORWARD_FROM_REAR_AXLE_CM * cosYaw + UWB_LEFT_FROM_REAR_AXLE_CM * sinYaw;
                    haveUwbRearAxlePosition = true;
                    if (uwbMeasurement.positionZCm > 50.0f && encoderValid && encoderVelocityCmS < 0.5f)
                    {
                        encoderPoseXCm = uwbRearAxleXCm;
                        encoderPoseYCm = uwbRearAxleYCm;
                        //UpdateUwbPosition(context.filter, uwbRearAxleXCm, uwbRearAxleYCm, 0.01f);
                    }
                    else
                        
			UpdateUwbPosition(context.filter, uwbRearAxleXCm, uwbRearAxleYCm, uwbMeasurement.noise);
                }
                if (encoderValid)
                {
                    UpdateEncoderPose(context.filter, encoderPoseXCm, encoderPoseYCm);
                }

                const auto opticalReadStartTime = SteadyClock::now();
                const PMW3901::Velocity opticalVelocity = context.opticalSensor.readVelocity(yawRateDegS);
                const auto opticalReadEndTime = SteadyClock::now();
                const float opticalReadTimeMs = std::chrono::duration<float, std::milli>(opticalReadEndTime - opticalReadStartTime).count();
                const bool opticalValid = IsValidOpticalVelocity(opticalVelocity);
                if (opticalValid)
                {
                    ApplyOpticalLowPass(opticalVelocity, &opticalLowPass);
                    UpdateOptical(context.filter, opticalLowPass.velocityXCmS, opticalLowPass.velocityYCmS, opticalVariance.x, opticalVariance.y);

                    const float opticalDeltaTimeS = static_cast<float>(opticalVelocity.delta_time_s);
                    opticalPoseXCm += (opticalLowPass.velocityXCmS * cosYaw + opticalLowPass.velocityYCmS * sinYaw) * opticalDeltaTimeS;
                    opticalPoseYCm += (-opticalLowPass.velocityXCmS * sinYaw + opticalLowPass.velocityYCmS * cosYaw) * opticalDeltaTimeS;
                }

                std::cout << (context.shared.settling.load(std::memory_order_acquire) ? "settling_" : "") << "t=" << std::chrono::duration<float>(now - context.startTime).count();
                std::cout << " encoder_v=(" << encoderVelocityXCmS << ", " << encoderVelocityYCmS << ")";
                if (opticalValid)
                {
                    std::cout << " op_lpf=(" << opticalLowPass.velocityXCmS << ", " << opticalLowPass.velocityYCmS << ")";
                }
                std::cout << " ekf_v=(" << context.filter.VelocityX() << ", " << context.filter.VelocityY() << ")"
                          << " encoder_pose=(" << encoderPoseXCm << ", " << encoderPoseYCm << ")"
                          << " of_pose=(" << opticalPoseXCm << ", " << opticalPoseYCm << ")"
                          << " ekf_pose=(" << context.filter.X() << ", " << context.filter.Y() << ", " << RadianToDegree(context.filter.Yaw()) << " deg)";
                if (uwbMeasurement.version > 0)
                {
                    std::cout << " uwb_lpf=(" << uwbMeasurement.positionXCm << ", " << uwbMeasurement.positionYCm
                              << ", " << uwbMeasurement.positionZCm
                              << ", qf=" << uwbMeasurement.qualityFactor << ", noise=" << uwbMeasurement.noise << ")";
                }
                if (haveUwbRearAxlePosition)
                {
                    std::cout << " uwb_rear=(" << uwbRearAxleXCm << ", " << uwbRearAxleYCm << ")";
                }
                std::cout << '\n';
                // std::cout << " rate=" << yawRateRadS << "\n";
                std::this_thread::sleep_for(std::chrono::milliseconds(context.logIntervalMs));
            }
        }
        catch (...)
        {
            context.shared.ekfThreadException = std::current_exception();
            context.shared.running.store(false, std::memory_order_release);
        }
    }

    void PrintUsage(const char *programName)
    {
        std::cout
            << "Usage:\n"
            << "  " << programName
            << " <servo_angle_deg> <motor_speed_cm_s> <run_time_s> [log_interval_ms]\n\n"
            << "Example:\n"
            << "  " << programName << " 30 5.0 10 100\n";
    }
}

int main(int argc, char **argv)
{
    if (argc < 4)
    {
        PrintUsage(argv[0]);
        return 1;
    }

    int servoAngleDeg = 0;
    float motorSpeedCmS = 0.0f;
    float runTimeSeconds = 0.0f;
    int logIntervalMs = 20;

    try
    {
        servoAngleDeg = std::stoi(argv[1]);
        motorSpeedCmS = std::stof(argv[2]);
        runTimeSeconds = std::stof(argv[3]);
        if (argc >= 5)
        {
            logIntervalMs = std::stoi(argv[4]);
        }
    }
    catch (const std::exception &error)
    {
        std::cerr << "Invalid argument: " << error.what() << '\n';
        PrintUsage(argv[0]);
        return 1;
    }

    if (runTimeSeconds <= 0.0f || logIntervalMs <= 0)
    {
        std::cerr << "run_time_s and log_interval_ms must be greater than 0\n";
        return 1;
    }

    std::signal(SIGINT, HandleSignal);

    Servo servo;
    if (!servo.Init())
    {
        std::cerr << "Servo init failed\n";
        return 1;
    }

    Motor motor;
    if (!motor.Init())
    {
        std::cerr << "Motor init failed\n";
        return 1;
    }

    BNO055 bno;
    if (!bno.initialize(std::chrono::milliseconds(1000)))
    {
        std::cerr << "BNO055 init failed: " << bno.lastError() << '\n';
        return 1;
    }

    UWB uwb;
    if (!uwb.initialize())
    {
        std::cerr << "UWB init failed: " << uwb.lastError() << '\n';
        // return 1;
    }

    PMW3901 opticalSensor;
    try
    {
        opticalSensor.initialize();
    }
    catch (const std::exception &error)
    {
        std::cerr << "PMW3901 init failed: " << error.what() << '\n';
        return 1;
    }

    servo.SetPWMFreq(50);
    servo.SetAngle(0);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    TerminalInput terminalInput;
    if (!terminalInput.Enable())
    {
        std::cerr << "Cannot configure terminal keyboard input\n";
        return 1;
    }

    float previousEncoderPositionCm = 0.0f;
    if (!motor.GetPositionCm(&previousEncoderPositionCm))
    {
        std::cerr << "Cannot read initial motor position\n";
        return 1;
    }

    float initialYawDeg = 0.0f;
    float initialYawRateDegS = 0.0f;
    if (!ReadBnoMotion(bno, &initialYawDeg, &initialYawRateDegS))
    {
        std::cerr << "Cannot read initial BNO motion\n";
        return 1;
    }

    ExtendedKalmanFilter filter = MakeFilter();
    (void)opticalSensor.readVelocity(initialYawRateDegS);

    const float yawVariance = DegreeToRadian(BNO_YAW_NOISE_STD_DEV_DEG) * DegreeToRadian(BNO_YAW_NOISE_STD_DEV_DEG);
    const float yawRateVariance = DegreeToRadian(BNO_YAW_RATE_NOISE_STD_DEV_DEG_S) * DegreeToRadian(BNO_YAW_RATE_NOISE_STD_DEV_DEG_S);
    const float encoderVariance = ENCODER_VELOCITY_NOISE_STD_DEV_CM_S * ENCODER_VELOCITY_NOISE_STD_DEV_CM_S;

    std::cout << std::fixed << std::setprecision(3)
              << "Initial motor position: " << previousEncoderPositionCm << " cm\n"
              << "Initial BNO yaw: " << initialYawDeg << " deg\n"
              << "Controls: W=forward, S=reverse, A=+" << std::abs(servoAngleDeg)
              << " deg, D=-" << std::abs(servoAngleDeg) << " deg, Space=stop/center, Q=quit\n";

    motor.SetSpeedCms(0.0f);

    const auto startTime = std::chrono::steady_clock::now();
    const auto runDuration = std::chrono::duration<float>(runTimeSeconds);
    int result = 0;

    ThreadSharedState shared;
    const PositionThreadContext positionContext{motor, shared, previousEncoderPositionCm, startTime, logIntervalMs};
    const UwbThreadContext uwbContext{uwb, shared};
    const EkfThreadContext ekfContext{bno, opticalSensor, filter, shared, initialYawDeg, yawVariance,
                                      yawRateVariance, encoderVariance, startTime, logIntervalMs};

    std::thread positionThread(RunPositionThread, positionContext);
    std::thread uwbThread(RunUwbThread, uwbContext);
    std::thread ekfThread(RunEkfThread, ekfContext);

    const float commandedSpeedCmS = std::fabs(motorSpeedCmS);
    const int16_t commandedServoAngleDeg = static_cast<int16_t>(std::abs(servoAngleDeg));

    while (!stopRequested &&
           shared.running.load(std::memory_order_acquire))
    {
        char key = '\0';
        while (!stopRequested && terminalInput.ReadKey(&key))
        {
            switch (key)
            {
            case 'w':
            case 'W':
            {
                std::lock_guard<std::mutex> lock(shared.motorMutex);
                motor.SetSpeedCms(commandedSpeedCmS);
                break;
            }
            case 's':
            case 'S':
            {
                std::lock_guard<std::mutex> lock(shared.motorMutex);
                motor.SetSpeedCms(-commandedSpeedCmS);
                break;
            }
            case 'a':
            case 'A':
                servo.SetAngle(commandedServoAngleDeg);
                shared.steeringAngleDeg.store(commandedServoAngleDeg, std::memory_order_relaxed);
                break;
            case 'd':
            case 'D':
                servo.SetAngle(-commandedServoAngleDeg);
                shared.steeringAngleDeg.store(-commandedServoAngleDeg, std::memory_order_relaxed);
                break;
            case ' ':
            {
                std::lock_guard<std::mutex> lock(shared.motorMutex);
                motor.SetSpeedCms(0.0f);
                servo.SetAngle(0);
                shared.steeringAngleDeg.store(0, std::memory_order_relaxed);
                break;
            }
            case 'q':
            case 'Q':
                stopRequested = 1;
                break;
            default:
                break;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    {
        std::lock_guard<std::mutex> lock(shared.motorMutex);
        motor.SetSpeedCms(0.0f);
    }
    servo.SetAngle(0);
    shared.steeringAngleDeg.store(0, std::memory_order_relaxed);
    shared.settling.store(true, std::memory_order_release);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    shared.running.store(false, std::memory_order_release);
    positionThread.join();
    uwbThread.join();
    ekfThread.join();

    try
    {
        if (shared.positionThreadException)
        {
            std::rethrow_exception(shared.positionThreadException);
        }
        if (shared.uwbThreadException)
        {
            std::rethrow_exception(shared.uwbThreadException);
        }
        if (shared.ekfThreadException)
        {
            std::rethrow_exception(shared.ekfThreadException);
        }
    }
    catch (const std::exception &error)
    {
        std::cerr << "EKF threaded test failed: " << error.what() << '\n';
        result = 1;
    }

    std::cout << "Final EKF state: position=(" << filter.X() << ", " << filter.Y()
              << ") cm, yaw=" << RadianToDegree(filter.Yaw())
              << " deg, body_velocity=(" << filter.VelocityX() << ", "
              << filter.VelocityY() << ") cm/s, yaw_rate="
              << RadianToDegree(filter.YawRate()) << " deg/s\n";

    if (stopRequested)
    {
        std::cout << "Stopped by Ctrl+C\n";
    }

    return result;
}
