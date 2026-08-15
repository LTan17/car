#include "hardware/Motor.h"
#include "hardware/Servo.h"
#include "position/ExtendedKalmanFilter.h"
#include "sensor/BNO055.h"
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
#include <stdexcept>
#include <string>
#include <thread>

namespace
{
    volatile std::sig_atomic_t stopRequested = 0;

    constexpr float PI = 3.14159265358979323846f;
    constexpr float BNO_YAW_NOISE_STD_DEV_DEG = 0.1f;
    constexpr float BNO_YAW_RATE_NOISE_STD_DEV_DEG_S = 0.1f;
    constexpr float ENCODER_VELOCITY_NOISE_STD_DEV_CM_S = 0.39f;
    constexpr float OPTICAL_VELOCITY_NOISE_STD_DEV_CM_S = 0.8f;
    constexpr float OPTICAL_LOW_PASS_ALPHA = 0.5f;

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
        *yawRateDegS = static_cast<float>(
            data.gyroscopeDegPerSec.x - bno.yawRateBiasDegPerSec());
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
        const cv::Mat measurementCovariance =
            (cv::Mat_<float>(2, 2) << varianceX, 0.0f,
             0.0f, varianceY);
        filter.Update((cv::Mat_<float>(2, 1) << velocityXCmS, velocityYCmS),
                      measurementMatrix,
                      measurementCovariance);
    }

    void RequireNear(float actual, float expected, float tolerance, const char *message)
    {
        if (std::fabs(actual - expected) > tolerance)
        {
            throw std::runtime_error(message);
        }
    }

    void RunSelfTests()
    {
        ExtendedKalmanFilter stationary = MakeFilter();
        stationary.Predict(1.0f);
        RequireNear(stationary.X(), 0.0f, 1.0e-5f, "stationary X test failed");
        RequireNear(stationary.Y(), 0.0f, 1.0e-5f, "stationary Y test failed");

        cv::Mat state = cv::Mat::zeros(ExtendedKalmanFilter::STATE_SIZE, 1, CV_32F);
        const cv::Mat covariance = MakeDiagonal(1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f);
        const cv::Mat noise = cv::Mat::zeros(
            ExtendedKalmanFilter::STATE_SIZE,
            ExtendedKalmanFilter::STATE_SIZE,
            CV_32F);

        state.at<float>(ExtendedKalmanFilter::STATE_VELOCITY_Y) = 10.0f;
        ExtendedKalmanFilter straight(state, covariance, noise);
        straight.Predict(1.0f);
        RequireNear(straight.X(), 0.0f, 1.0e-5f, "straight X test failed");
        RequireNear(straight.Y(), 10.0f, 1.0e-5f, "straight Y test failed");

        state.setTo(0.0f);
        state.at<float>(ExtendedKalmanFilter::STATE_VELOCITY_X) = 3.0f;
        ExtendedKalmanFilter lateral(state, covariance, noise);
        lateral.Predict(2.0f);
        RequireNear(lateral.X(), 6.0f, 1.0e-5f, "lateral velocity test failed");

        state.setTo(0.0f);
        state.at<float>(ExtendedKalmanFilter::STATE_YAW_RATE) = 0.5f;
        ExtendedKalmanFilter turning(state, covariance, noise);
        turning.Predict(2.0f);
        RequireNear(turning.Yaw(), 1.0f, 1.0e-5f, "yaw-rate test failed");

        state.at<float>(ExtendedKalmanFilter::STATE_YAW) = PI - 0.05f;
        state.at<float>(ExtendedKalmanFilter::STATE_YAW_RATE) = 0.1f;
        ExtendedKalmanFilter wrapping(state, covariance, noise);
        wrapping.Predict(1.0f);
        RequireNear(wrapping.Yaw(), -PI + 0.05f, 1.0e-5f, "yaw wrap test failed");
        wrapping.UpdateYaw(PI - 0.04f, 0.01f);
        if (wrapping.Yaw() < -PI || wrapping.Yaw() > PI)
        {
            throw std::runtime_error("yaw measurement wrap test failed");
        }
        RequireNear(std::remainder(wrapping.Yaw() - (PI - 0.04f), 2.0f * PI),
                    0.0f,
                    0.02f,
                    "yaw innovation did not use the shortest angular distance");

        ExtendedKalmanFilter fusion = MakeFilter();
        UpdateOptical(fusion, 8.0f, 0.0f, 0.1f, 0.1f);
        if (fusion.VelocityX() <= 0.0f)
        {
            throw std::runtime_error("PMW vx update test failed");
        }

        UpdateEncoder(fusion, 10.0f, 1.0f);
        UpdateOptical(fusion, 8.0f, 2.0f, 1.0f, 1.0f);
        if (!(fusion.VelocityY() > 2.0f && fusion.VelocityY() < 10.0f))
        {
            throw std::runtime_error("encoder/PMW vy fusion test failed");
        }

        for (int iteration = 0; iteration < 100; ++iteration)
        {
            fusion.Predict(0.02f);
            fusion.UpdateYaw(0.01f * iteration, 0.01f);
            UpdateYawRate(fusion, 0.1f, 0.01f);
            UpdateEncoder(fusion, 5.0f, 0.25f);
            UpdateOptical(fusion, 0.5f, 4.5f, 1.0f, 1.0f);
        }

        const cv::Mat covarianceError = fusion.Covariance() - fusion.Covariance().t();
        if (cv::norm(covarianceError, cv::NORM_INF) > 1.0e-5)
        {
            throw std::runtime_error("covariance symmetry test failed");
        }
        for (int index = 0; index < ExtendedKalmanFilter::STATE_SIZE; ++index)
        {
            if (fusion.Covariance().at<float>(index, index) < -1.0e-6f)
            {
                throw std::runtime_error("covariance diagonal test failed");
            }
        }

        bool rejectedInvalidDeltaTime = false;
        try
        {
            fusion.Predict(0.0f);
        }
        catch (const std::invalid_argument &)
        {
            rejectedInvalidDeltaTime = true;
        }
        if (!rejectedInvalidDeltaTime)
        {
            throw std::runtime_error("invalid delta-time test failed");
        }

        rejectedInvalidDeltaTime = false;
        try
        {
            fusion.Predict(-0.01f);
        }
        catch (const std::invalid_argument &)
        {
            rejectedInvalidDeltaTime = true;
        }
        if (!rejectedInvalidDeltaTime)
        {
            throw std::runtime_error("negative delta-time test failed");
        }

        std::cout << "All EKF self-tests passed\n";
    }

    void PrintUsage(const char *programName)
    {
        std::cout
            << "Usage:\n"
            << "  " << programName
            << " <servo_angle_deg> <motor_speed_cm_s> <run_time_s> [log_interval_ms]\n"
            << "  " << programName << " --self-test\n\n"
            << "Example:\n"
            << "  " << programName << " 30 5.0 10 100\n";
    }
}

int main(int argc, char **argv)
{
    if (argc == 2 && std::string(argv[1]) == "--self-test")
    {
        try
        {
            RunSelfTests();
            return 0;
        }
        catch (const std::exception &error)
        {
            std::cerr << "EKF self-test failed: " << error.what() << '\n';
            return 1;
        }
    }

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
    servo.SetAngle(static_cast<int16_t>(servoAngleDeg));
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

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
    (void)opticalSensor.readVelocity(0.0f, initialYawRateDegS);

    const float yawVariance =
        DegreeToRadian(BNO_YAW_NOISE_STD_DEV_DEG) *
        DegreeToRadian(BNO_YAW_NOISE_STD_DEV_DEG);
    const float yawRateVariance =
        DegreeToRadian(BNO_YAW_RATE_NOISE_STD_DEV_DEG_S) *
        DegreeToRadian(BNO_YAW_RATE_NOISE_STD_DEV_DEG_S);
    const float encoderVariance =
        ENCODER_VELOCITY_NOISE_STD_DEV_CM_S *
        ENCODER_VELOCITY_NOISE_STD_DEV_CM_S;
    const float opticalVariance =
        OPTICAL_VELOCITY_NOISE_STD_DEV_CM_S *
        OPTICAL_VELOCITY_NOISE_STD_DEV_CM_S;

    bool opticalLowPassInitialized = false;
    float filteredOpticalVelocityXCmS = 0.0f;
    float filteredOpticalVelocityYCmS = 0.0f;
    const auto ApplyOpticalLowPass = [&](const PMW3901::Velocity &measurement)
    {
        if (!opticalLowPassInitialized)
        {
            filteredOpticalVelocityXCmS = measurement.vx_cm_s;
            filteredOpticalVelocityYCmS = measurement.vy_cm_s;
            opticalLowPassInitialized = true;
            return;
        }

        filteredOpticalVelocityXCmS = OPTICAL_LOW_PASS_ALPHA * measurement.vx_cm_s + (1.0f - OPTICAL_LOW_PASS_ALPHA) * filteredOpticalVelocityXCmS;
        filteredOpticalVelocityYCmS = OPTICAL_LOW_PASS_ALPHA * measurement.vy_cm_s + (1.0f - OPTICAL_LOW_PASS_ALPHA) * filteredOpticalVelocityYCmS;
    };

    std::cout << std::fixed << std::setprecision(3)
              << "Initial motor position: " << previousEncoderPositionCm << " cm\n"
              << "Initial BNO yaw: " << initialYawDeg << " deg\n"
              << "Run motor at " << motorSpeedCmS << " cm/s for "
              << runTimeSeconds << " s\n";

    motor.SetSpeedCms(motorSpeedCmS);

    const auto startTime = std::chrono::steady_clock::now();
    const auto runDuration = std::chrono::duration<float>(runTimeSeconds);
    int result = 0;

    std::atomic<bool> threadsRunning{true};
    std::atomic<bool> encoderVelocityReady{false};
    std::atomic<bool> settling{false};
    std::atomic<float> sharedEncoderVelocityCmS{0.0f};
    std::atomic<float> sharedEncoderReadTimeMs{0.0f};
    std::atomic<std::uint64_t> sharedEncoderVersion{0};
    std::mutex motorMutex;
    std::exception_ptr positionThreadException;
    std::exception_ptr ekfThreadException;

    std::thread positionThread([&]()
                               {
        try
        {
            float previousPositionCm = previousEncoderPositionCm;
            auto previousReadTime = startTime;

            while (threadsRunning.load(std::memory_order_acquire))
            {
                const auto readStartTime = std::chrono::steady_clock::now();
                float currentPositionCm = 0.0f;
                bool readOk = false;
                {
                    std::lock_guard<std::mutex> lock(motorMutex);
                    readOk = motor.GetPositionCm(&currentPositionCm);
                }
                const auto readEndTime = std::chrono::steady_clock::now();

                sharedEncoderReadTimeMs.store(
                    std::chrono::duration<float, std::milli>(
                        readEndTime - readStartTime)
                        .count(),
                    std::memory_order_relaxed);

                if (readOk)
                {
                    const float deltaTimeS =
                        std::chrono::duration<float>(readEndTime - previousReadTime).count();
                    if (deltaTimeS > 0.0f)
                    {
                        const float velocityCmS =
                            (currentPositionCm - previousPositionCm) / deltaTimeS;
                        sharedEncoderVelocityCmS.store(velocityCmS, std::memory_order_relaxed);
                        encoderVelocityReady.store(true, std::memory_order_release);
                        sharedEncoderVersion.fetch_add(1, std::memory_order_release);
                    }

                    previousPositionCm = currentPositionCm;
                    previousReadTime = readEndTime;
                }
                else
                {
                    std::cerr << "Encoder position read failed\n";
                }

                std::this_thread::sleep_for(std::chrono::milliseconds(logIntervalMs));
            }
        }
        catch (...)
        {
            positionThreadException = std::current_exception();
            threadsRunning.store(false, std::memory_order_release);
        } });

    std::thread ekfThread([&]()
                          {
        try
        {
            auto lastPredictTime = startTime;
            std::uint64_t lastEncoderVersion = 0;

            while (threadsRunning.load(std::memory_order_acquire))
            {
                const auto now = std::chrono::steady_clock::now();
                const float deltaTimeS =
                    std::chrono::duration<float>(now - lastPredictTime).count();

                float currentYawDeg = 0.0f;
                float yawRateDegS = 0.0f;
                const auto bnoReadStartTime = std::chrono::steady_clock::now();
                const bool bnoReadOk = ReadBnoMotion(
                    bno, &currentYawDeg, &yawRateDegS);
                const auto bnoReadEndTime = std::chrono::steady_clock::now();
                const float bnoReadTimeMs =
                    std::chrono::duration<float, std::milli>(
                        bnoReadEndTime - bnoReadStartTime)
                        .count();

                if (!bnoReadOk)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(logIntervalMs));
                    continue;
                }
                lastPredictTime = now;

                const float relativeYawRad = DegreeToRadian(
                    NormalizeAngleDeg(currentYawDeg - initialYawDeg));
                const float yawRateRadS = DegreeToRadian(yawRateDegS);
                const std::uint64_t encoderVersion =
                    sharedEncoderVersion.load(std::memory_order_acquire);
                const float encoderVelocityCmS =
                    sharedEncoderVelocityCmS.load(std::memory_order_relaxed);
                const bool encoderFresh = encoderVersion != lastEncoderVersion;
                lastEncoderVersion = encoderVersion;
                const bool encoderValid =
                    encoderVelocityReady.load(std::memory_order_acquire) &&
                    std::isfinite(encoderVelocityCmS) &&
                    encoderVelocityCmS > -100.0f && encoderVelocityCmS < 100.0f;

                filter.Predict(deltaTimeS);
                filter.UpdateYaw(relativeYawRad, yawVariance);
                UpdateYawRate(filter, yawRateRadS, yawRateVariance);
                if (encoderValid && encoderFresh)
                {
                    UpdateEncoder(filter, encoderVelocityCmS, encoderVariance);
                }

                const auto opticalReadStartTime = std::chrono::steady_clock::now();
                const PMW3901::Velocity opticalVelocity =
                    opticalSensor.readVelocity(0.0f, yawRateDegS);
                const auto opticalReadEndTime = std::chrono::steady_clock::now();
                const float opticalReadTimeMs =
                    std::chrono::duration<float, std::milli>(
                        opticalReadEndTime - opticalReadStartTime)
                        .count();
                const bool opticalValid = IsValidOpticalVelocity(opticalVelocity);
                if (opticalValid)
                {
                    ApplyOpticalLowPass(opticalVelocity);
                    UpdateOptical(filter,
                                  filteredOpticalVelocityXCmS,
                                  filteredOpticalVelocityYCmS,
                                  opticalVariance,
                                  opticalVariance);
                }

                std::cout << (settling.load(std::memory_order_acquire) ? "settling_" : "")
                          << "t=" << std::chrono::duration<float>(now - startTime).count()
                          << " sensor_read_ms=(encoder="
                          << sharedEncoderReadTimeMs.load(std::memory_order_relaxed)
                          << ", bno=" << bnoReadTimeMs
                          << ", optical=" << opticalReadTimeMs << ")"
                          << " encoder_vy=";
                if (encoderValid)
                {
                    std::cout << encoderVelocityCmS;
                }
                else
                {
                    std::cout << "invalid";
                }
                std::cout << " encoder_update="
                          << (encoderValid && encoderFresh ? "yes" : "no");

                if (opticalValid)
                {
                    std::cout << " optical_raw_v=(" << opticalVelocity.vx_cm_s
                              << ", " << opticalVelocity.vy_cm_s << ")"
                              << " optical_lpf_v=(" << filteredOpticalVelocityXCmS
                              << ", " << filteredOpticalVelocityYCmS << ")";
                }
                else
                {
                    std::cout << " optical_body_v=invalid";
                }

                std::cout << " ekf_pose=(" << filter.X() << ", " << filter.Y()
                          << ", " << RadianToDegree(filter.Yaw()) << " deg)"
                          << " ekf_body_v=(" << filter.VelocityX() << ", "
                          << filter.VelocityY() << ")"
                          << " ekf_rate=" << RadianToDegree(filter.YawRate())
                          << " deg/s\n";

                std::this_thread::sleep_for(std::chrono::milliseconds(logIntervalMs));
            }
        }
        catch (...)
        {
            ekfThreadException = std::current_exception();
            threadsRunning.store(false, std::memory_order_release);
        } });

    while (!stopRequested &&
           threadsRunning.load(std::memory_order_acquire) &&
           std::chrono::steady_clock::now() - startTime < runDuration)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    {
        std::lock_guard<std::mutex> lock(motorMutex);
        motor.SetSpeedCms(0.0f);
    }
    servo.SetAngle(0);
    settling.store(true, std::memory_order_release);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    threadsRunning.store(false, std::memory_order_release);
    positionThread.join();
    ekfThread.join();

    try
    {
        if (positionThreadException)
        {
            std::rethrow_exception(positionThreadException);
        }
        if (ekfThreadException)
        {
            std::rethrow_exception(ekfThreadException);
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
