#include "hardware/Motor.h"
#include "hardware/Servo.h"
#include "position/PositionKalmanFilter.h"
#include "sensor/BNO055.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <exception>
#include <functional>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

namespace
{
    using SteadyClock = std::chrono::steady_clock;

    volatile std::sig_atomic_t stopRequested = 0;

    constexpr float PI = 3.14159265358979323846f;
    constexpr float KALMAN_ACCELERATION_NOISE_STD_DEV_CM_S2 = 25.0f;
    constexpr float ENCODER_VELOCITY_NOISE_STD_DEV_CM_S = 0.5f;
    constexpr float MAX_ENCODER_VELOCITY_CM_S = 100.0f;

    struct EncoderSample
    {
        float positionCm = 0.0f;
        float velocityCmS = 0.0f;
        SteadyClock::time_point readTime{};
        std::uint64_t version = 0;
        bool valid = false;
    };

    struct SharedState
    {
        std::atomic<bool> running{true};
        std::mutex motorMutex;
        std::mutex encoderMutex;
        EncoderSample encoder;
        std::exception_ptr encoderThreadException;
        std::exception_ptr positionThreadException;
    };

    SharedState gSharedState;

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

    bool ReadBnoHeading(BNO055 &bno, float *yawDeg)
    {
        if (yawDeg == nullptr)
        {
            return false;
        }

        BNO055::Data data;
        if (!bno.read(data))
        {
            std::cerr << "BNO055 read failed: " << bno.lastError() << '\n';
            return false;
        }

        *yawDeg = GetVehicleYawDeg(data);
        return true;
    }

    EncoderSample GetEncoderSnapshot()
    {
        std::lock_guard<std::mutex> lock(gSharedState.encoderMutex);
        return gSharedState.encoder;
    }

    void RunEncoderThread(Motor &motor,
                          float initialPositionCm,
                          SteadyClock::time_point initialReadTime)
    {
        try
        {
            float previousPositionCm = initialPositionCm;
            auto previousReadTime = initialReadTime;
            bool readFailureReported = false;

            while (gSharedState.running.load(std::memory_order_acquire))
            {
                float currentPositionCm = 0.0f;
                bool readOk = false;
                SteadyClock::time_point readStart;
                SteadyClock::time_point readTime;
                {
                    std::lock_guard<std::mutex> lock(gSharedState.motorMutex);
                    readStart = SteadyClock::now();
                    readOk = motor.GetPositionCm(&currentPositionCm);
                    readTime = SteadyClock::now();
                }
                const double readDurationMs =
                    std::chrono::duration<double, std::milli>(readTime - readStart).count();
                std::cout << ("[GetPositionCm] duration=" + std::to_string(readDurationMs) +
                              " ms status=" + (readOk ? "OK\n" : "FAIL\n"));

                if (!readOk || !std::isfinite(currentPositionCm))
                {
                    if (!readFailureReported)
                    {
                        std::cerr << "Encoder position read failed\n";
                        readFailureReported = true;
                    }
                    continue;
                }

                readFailureReported = false;
                const float deltaTimeS =
                    std::chrono::duration<float>(readTime - previousReadTime).count();

                if (deltaTimeS > 0.0f)
                {
                    EncoderSample sample;
                    sample.positionCm = currentPositionCm;
                    sample.velocityCmS =
                        (currentPositionCm - previousPositionCm) / deltaTimeS;
                    sample.readTime = readTime;
                    sample.valid = std::isfinite(sample.velocityCmS);

                    std::lock_guard<std::mutex> lock(gSharedState.encoderMutex);
                    sample.version = gSharedState.encoder.version + 1;
                    gSharedState.encoder = sample;
                }

                previousPositionCm = currentPositionCm;
                previousReadTime = readTime;
            }
        }
        catch (...)
        {
            gSharedState.encoderThreadException = std::current_exception();
            gSharedState.running.store(false, std::memory_order_release);
        }
    }

    void RunPositionThread(BNO055 &bno,
                           PositionKalmanFilter &kalman,
                           float initialYawDeg,
                           SteadyClock::time_point initialEncoderReadTime,
                           SteadyClock::time_point startTime,
                           int logIntervalMs)
    {
        try
        {
            auto lastFilterEncoderTime = initialEncoderReadTime;
            std::uint64_t lastEncoderVersion = 0;

            while (gSharedState.running.load(std::memory_order_acquire))
            {
                const auto iterationStart = SteadyClock::now();

                float currentYawDeg = 0.0f;
                if (!ReadBnoHeading(bno, &currentYawDeg))
                {
                    std::this_thread::sleep_for(
                        std::chrono::milliseconds(logIntervalMs));
                    continue;
                }

                const auto now = SteadyClock::now();
                const EncoderSample encoder = GetEncoderSnapshot();
                const bool encoderFresh = encoder.valid &&
                                          encoder.version != lastEncoderVersion;

                const float relativeYawDeg =
                    NormalizeAngleDeg(currentYawDeg - initialYawDeg);
                const float relativeYawRad = DegreeToRadian(relativeYawDeg);

                float encoderVelocityXCmS = kalman.VelocityX();
                float encoderVelocityYCmS = kalman.VelocityY();
                bool encoderAccepted = false;

                if (encoderFresh)
                {
                    lastEncoderVersion = encoder.version;

                    if (std::fabs(encoder.velocityCmS) < MAX_ENCODER_VELOCITY_CM_S)
                    {
                        const float filterDeltaTimeS =
                            std::chrono::duration<float>(
                                encoder.readTime - lastFilterEncoderTime)
                                .count();

                        if (filterDeltaTimeS <= 0.0f)
                        {
                            continue;
                        }

                        encoderVelocityXCmS =
                            encoder.velocityCmS * std::sin(relativeYawRad);
                        encoderVelocityYCmS =
                            encoder.velocityCmS * std::cos(relativeYawRad);

                        kalman.Predict(filterDeltaTimeS);
                        kalman.UpdateVelocity(
                            encoderVelocityXCmS,
                            encoderVelocityYCmS,
                            ENCODER_VELOCITY_NOISE_STD_DEV_CM_S);
                        lastFilterEncoderTime = encoder.readTime;
                        encoderAccepted = true;
                    }
                }

                std::cout << "t="
                          << std::chrono::duration<float>(now - startTime).count()
                          << " yaw=" << relativeYawDeg << " deg";

                if (encoderAccepted)
                {
                    std::cout << " encoder=" << encoder.velocityCmS
                              << " cm/s encoder_v=("
                              << encoderVelocityXCmS << ", "
                              << encoderVelocityYCmS << ")";
                }
                else
                {
                    std::cout << " encoder=...";
                }

                std::cout << " filtered_v=(" << kalman.VelocityX()
                          << ", " << kalman.VelocityY() << ")"
                          << " position=(" << kalman.X()
                          << ", " << kalman.Y() << ") cm\n";

                const auto nextIteration =
                    iterationStart + std::chrono::milliseconds(logIntervalMs);
                std::this_thread::sleep_until(nextIteration);
            }
        }
        catch (...)
        {
            gSharedState.positionThreadException = std::current_exception();
            gSharedState.running.store(false, std::memory_order_release);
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
} // namespace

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

    servo.SetPWMFreq(50);
    servo.SetAngle(static_cast<int16_t>(servoAngleDeg));
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    float initialEncoderPositionCm = 0.0f;
    const auto initialReadStart = SteadyClock::now();
    const bool initialReadOk = motor.GetPositionCm(&initialEncoderPositionCm);
    const auto initialEncoderReadTime = SteadyClock::now();
    const double initialReadDurationMs =
        std::chrono::duration<double, std::milli>(initialEncoderReadTime - initialReadStart).count();
    std::cout << "[GetPositionCm initial] duration=" << initialReadDurationMs
              << " ms status=" << (initialReadOk ? "OK" : "FAIL") << '\n';
    if (!initialReadOk)
    {
        std::cerr << "Cannot read initial motor position\n";
        return 1;
    }

    float initialYawDeg = 0.0f;
    if (!ReadBnoHeading(bno, &initialYawDeg))
    {
        std::cerr << "Cannot read initial BNO heading\n";
        return 1;
    }

    PositionKalmanFilter kalman(KALMAN_ACCELERATION_NOISE_STD_DEV_CM_S2);
    kalman.Reset();

    {
        std::lock_guard<std::mutex> lock(gSharedState.encoderMutex);
        gSharedState.encoder.positionCm = initialEncoderPositionCm;
        gSharedState.encoder.readTime = initialEncoderReadTime;
    }

    std::cout << std::fixed << std::setprecision(3)
              << "Initial motor position: " << initialEncoderPositionCm << " cm\n"
              << "Initial BNO yaw: " << initialYawDeg << " deg\n"
              << "Run motor at " << motorSpeedCmS << " cm/s for "
              << runTimeSeconds << " s\n";

    motor.SetSpeedCms(motorSpeedCmS);

    const auto startTime = SteadyClock::now();
    const auto runDuration = std::chrono::duration<float>(runTimeSeconds);

    std::thread encoderThread(
        RunEncoderThread,
        std::ref(motor),
        initialEncoderPositionCm,
        initialEncoderReadTime);
    std::thread positionThread(
        RunPositionThread,
        std::ref(bno),
        std::ref(kalman),
        initialYawDeg,
        initialEncoderReadTime,
        startTime,
        logIntervalMs);

    while (!stopRequested &&
           gSharedState.running.load(std::memory_order_acquire) &&
           SteadyClock::now() - startTime < runDuration)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    std::cout << "Stop motor\n";
    {
        std::lock_guard<std::mutex> lock(gSharedState.motorMutex);
        motor.SetSpeedCms(0.0f);
    }
    servo.SetAngle(0);

    if (gSharedState.running.load(std::memory_order_acquire))
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
    }

    gSharedState.running.store(false, std::memory_order_release);
    encoderThread.join();
    positionThread.join();

    int result = 0;
    try
    {
        if (gSharedState.encoderThreadException)
        {
            std::rethrow_exception(gSharedState.encoderThreadException);
        }
        if (gSharedState.positionThreadException)
        {
            std::rethrow_exception(gSharedState.positionThreadException);
        }
    }
    catch (const std::exception &error)
    {
        std::cerr << "Position test thread failed: " << error.what() << '\n';
        result = 1;
    }

    const EncoderSample finalEncoder = GetEncoderSnapshot();
    if (finalEncoder.valid)
    {
        std::cout << "Final motor position: " << finalEncoder.positionCm << " cm\n"
                  << "Encoder distance: "
                  << finalEncoder.positionCm - initialEncoderPositionCm
                  << " cm\n";
    }
    else
    {
        std::cerr << "No valid encoder sample was received\n";
        result = 1;
    }

    std::cout << "Final Kalman coordinate: x=" << kalman.X()
              << " cm, y=" << kalman.Y() << " cm\n";

    if (stopRequested)
    {
        std::cout << "Stopped by Ctrl+C\n";
    }

    return result;
}
