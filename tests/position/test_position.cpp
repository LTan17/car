#include "hardware/Motor.h"
#include "hardware/Servo.h"
#include "position/PositionKalmanFilter.h"
#include "position/SlipCompensationMap.h"
#include "sensor/BNO055.h"
#include "sensor/pmw3901.h"

#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

namespace
{
    volatile std::sig_atomic_t stopRequested = 0;

    constexpr float PI = 3.14159265358979323846f;

    constexpr float KALMAN_ACCELERATION_NOISE_STD_DEV_CM_S2 = 25.0f;
    constexpr float ENCODER_VELOCITY_NOISE_STD_DEV_CM_S = 0.3f;
    constexpr float OPTICAL_VELOCITY_NOISE_STD_DEV_CM_S = 1.648f;
    constexpr float OPTICAL_SENSOR_DISTANCE_BEHIND_CENTER_CM = 9.0f;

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
        while (angleDeg > 180.0f)
        {
            angleDeg -= 360.0f;
        }

        while (angleDeg < -180.0f)
        {
            angleDeg += 360.0f;
        }

        return angleDeg;
    }

    float GetVehicleYawDeg(const BNO055::Data &data)
    {
        float yawDeg = 360.0f - static_cast<float>(data.eulerDeg.x);

        if (yawDeg >= 360.0f)
        {
            yawDeg -= 360.0f;
        }

        if (yawDeg < 0.0f)
        {
            yawDeg += 360.0f;
        }

        return yawDeg;
    }

    bool ReadBnoMotion(BNO055 &bno, float *yawDeg, float *yawRateDegS = nullptr)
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

        if (yawRateDegS != nullptr)
        {
            *yawRateDegS = static_cast<float>(data.gyroscopeDegPerSec.x - bno.yawRateBiasDegPerSec());
        }

        return true;
    }

    bool IsValidOpticalVelocity(const PMW3901::Velocity &velocity)
    {
        return velocity.delta_time_s > 0.0 &&
               velocity.motion_detected &&
               !velocity.rejected_as_false_motion;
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
    float motorSpeedCms = 0.0f;
    float runTimeSeconds = 0.0f;
    int logIntervalMs = 20;

    try
    {
        servoAngleDeg = std::stoi(argv[1]);
        motorSpeedCms = std::stof(argv[2]);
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

    float previousPositionCm = 0.0f;
    if (!motor.GetPositionCm(&previousPositionCm))
    {
        std::cerr << "Cannot read initial motor position\n";
        return 1;
    }

    float initialYawDeg = 0.0f;
    if (!ReadBnoMotion(bno, &initialYawDeg))
    {
        std::cerr << "Cannot read initial BNO yaw\n";
        return 1;
    }

    SlipCompensationMap slipMap;
    PositionKalmanFilter kalman(KALMAN_ACCELERATION_NOISE_STD_DEV_CM_S2);
    kalman.Reset();

    (void)opticalSensor.readVelocity(0.0f);

    std::cout << std::fixed << std::setprecision(3);
    std::cout << "Initial motor position: " << previousPositionCm << " cm\n";
    std::cout << "Initial BNO yaw: " << initialYawDeg << " deg\n";
    std::cout << "Run motor at " << motorSpeedCms << " cm/s for " << runTimeSeconds << " s\n";

    motor.SetSpeedCms(motorSpeedCms);

    const auto startTime = std::chrono::steady_clock::now();
    const auto runDuration = std::chrono::duration<float>(runTimeSeconds);
    auto lastTime = startTime;
    int result = 0;


    float opticalDistanceX = 0.0f;
    float opticalDistanceY = 0.0f;

    float odomDistanceX = 0.0f;
    float odomDistanceY = 0.0f;

    try
    {
        while (!stopRequested)
        {
            const auto now = std::chrono::steady_clock::now();
            const auto elapsed = now - startTime;
            if (elapsed >= runDuration)
            {
                break;
            }

            float currentPositionCm = 0.0f;
            if (!motor.GetPositionCm(&currentPositionCm))
            {
                std::cerr << "GetPositionCm failed\n";
                std::this_thread::sleep_for(std::chrono::milliseconds(logIntervalMs));
                continue;
            }

            float currentYawDeg = 0.0f;
            float yawRateDegS = 0.0f;
            if (!ReadBnoMotion(bno, &currentYawDeg, &yawRateDegS))
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(logIntervalMs));
                continue;
            }

            const float deltaTimeS = std::chrono::duration<float>(now - lastTime).count();
            lastTime = now;

            const float deltaSCm = currentPositionCm - previousPositionCm;
            previousPositionCm = currentPositionCm;
            const float velocityCmS = deltaSCm / deltaTimeS;

            const float deltaYawDeg = NormalizeAngleDeg(currentYawDeg - initialYawDeg);
            const float angleRad = DegreeToRadian(deltaYawDeg);
            const float yawRateRadS = DegreeToRadian(yawRateDegS);
            const float sinAngle = std::sin(angleRad);
            const float cosAngle = std::cos(angleRad);

            const SlipCompensation slip = slipMap.Lookup(motorSpeedCms, static_cast<float>(servoAngleDeg));

            const float encoderVelocityX = velocityCmS * (slip.a * sinAngle + slip.b * cosAngle);
            const float encoderVelocityY = velocityCmS * (slip.a * cosAngle - slip.b * sinAngle);

            odomDistanceX += encoderVelocityX * deltaTimeS;
            odomDistanceY += encoderVelocityY * deltaTimeS;

            kalman.Predict(deltaTimeS);
            if (encoderVelocityY < 100 && encoderVelocityY > -100)
                kalman.UpdateVelocity(encoderVelocityX, encoderVelocityY, ENCODER_VELOCITY_NOISE_STD_DEV_CM_S);

            const PMW3901::Velocity opticalVelocity = opticalSensor.readVelocity(-deltaYawDeg);
            const bool opticalValid = IsValidOpticalVelocity(opticalVelocity);

            // Sensor is behind the center, so positive left yaw moves it to the right.
            const float centerCorrectionCmS = -OPTICAL_SENSOR_DISTANCE_BEHIND_CENTER_CM * yawRateRadS;
            const float opticalCenterVelocityX = opticalVelocity.vx_cm_s + centerCorrectionCmS * cosAngle;
            const float opticalCenterVelocityY = opticalVelocity.vy_cm_s - centerCorrectionCmS * sinAngle;

            // std::cout << "rate = " << yawRateRadS
            //           << " correction: " << centerCorrectionCmS
            //           << " opticalV=(" << opticalCenterVelocityX 
            //           << ", " << opticalCenterVelocityY << ")\n";

            opticalDistanceX += opticalCenterVelocityX * deltaTimeS;
            opticalDistanceY += opticalCenterVelocityY * deltaTimeS;

            if (opticalValid)
            {
                kalman.UpdateVelocity(opticalCenterVelocityX, opticalCenterVelocityY, OPTICAL_VELOCITY_NOISE_STD_DEV_CM_S);
            }

            const float elapsedSeconds = std::chrono::duration<float>(elapsed).count();

            std::cout << "t=" << elapsedSeconds; 
            std::cout << " encoder_v=(" << encoderVelocityX << ", " << encoderVelocityY << ")";
            //           << " distance = (" << opticalDistanceX << ", " << opticalDistanceY << ")\n";
            if (opticalValid)
            {
                std::cout << " optical_sensor_v=(" << opticalVelocity.vx_cm_s
                          << ", " << opticalVelocity.vy_cm_s << ")"
                          << " optical_center_v=(" << opticalCenterVelocityX
                          << ", " << opticalCenterVelocityY << ")"
                          << " yaw_rate=" << yawRateDegS << " deg/s\n";
            }       
            else
            {
                std::cout << " optical_v = invalid";
            }

            // std::cout << " filtered_v=(" << kalman.VelocityX()
            //           << ", " << kalman.VelocityY() << ")"
            //           << " position=(" << kalman.X()
            //           << ", " << kalman.Y() << ")\n";

            std::this_thread::sleep_for(std::chrono::milliseconds(logIntervalMs));
        }
    }
    catch (const std::exception &error)
    {
        std::cerr << "Position test failed: " << error.what() << '\n';
        result = 1;
    }

    std::cout << "Stop motor\n";
    motor.SetSpeedCms(0.0f);
    servo.SetAngle(0);      

    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    float finalAngleRad = 0.0f;
    float finalMotorPositionCm = 0.0f;
    if (motor.GetPositionCm(&finalMotorPositionCm))
    {
        std::cout << "Final motor position: " << finalMotorPositionCm << " cm\n";
        const float finalDeltaSCm = finalMotorPositionCm - previousPositionCm;

        float finalYawDeg = 0.0f;
        float finalYawRateDeg = 0.0f;
        float finalDeltaYawDeg = 0.0f;
        if (ReadBnoMotion(bno, &finalYawDeg, &finalYawRateDeg))
        {
            finalDeltaYawDeg = NormalizeAngleDeg(finalYawDeg - initialYawDeg);
            finalAngleRad = DegreeToRadian(finalDeltaYawDeg);
            const float yawRateRadS = DegreeToRadian(finalYawRateDeg);
            const float finalSinAngle = std::sin(finalAngleRad);
            const float finalCosAngle = std::cos(finalAngleRad);

            const SlipCompensation finalSlip = slipMap.Lookup(motorSpeedCms, static_cast<float>(servoAngleDeg));

            const auto now = std::chrono::steady_clock::now();
            const float deltaTimeS = std::chrono::duration<float>(now - lastTime).count();

            const float velocityCmS = finalDeltaSCm / deltaTimeS;
            const float encoderVelocityX = velocityCmS * (finalSlip.a * finalSinAngle + finalSlip.b * finalCosAngle);
            const float encoderVelocityY = velocityCmS * (finalSlip.a * finalCosAngle - finalSlip.b * finalSinAngle);
            odomDistanceX += encoderVelocityX * deltaTimeS;
            odomDistanceY += encoderVelocityY * deltaTimeS;

            kalman.Predict(deltaTimeS);
            kalman.UpdateVelocity(encoderVelocityX, encoderVelocityY, ENCODER_VELOCITY_NOISE_STD_DEV_CM_S);

            const PMW3901::Velocity opticalVelocity = opticalSensor.readVelocity(-finalDeltaYawDeg);
            const bool opticalValid = IsValidOpticalVelocity(opticalVelocity);

            const float centerCorrectionCmS = -OPTICAL_SENSOR_DISTANCE_BEHIND_CENTER_CM * yawRateRadS;
            const float opticalCenterVelocityX = opticalVelocity.vx_cm_s + centerCorrectionCmS * finalCosAngle;
            const float opticalCenterVelocityY = opticalVelocity.vy_cm_s - centerCorrectionCmS * finalSinAngle;
            opticalDistanceX += opticalCenterVelocityX * deltaTimeS;
            opticalDistanceY += opticalCenterVelocityY * deltaTimeS;

            kalman.UpdateVelocity(opticalCenterVelocityX, opticalCenterVelocityY, OPTICAL_VELOCITY_NOISE_STD_DEV_CM_S);

            std::cout << "Final yaw: " << finalDeltaYawDeg << "deg \n";
            std::cout << "Final encoder delta: " << finalDeltaSCm << " cm\n";
        }
        else
        {
            std::cerr << "Cannot read final BNO yaw\n";
        }
    }
    else
    {
        std::cerr << "Cannot read final motor position\n";
    }


    servo.SetAngle(0);

    std::cout << "Final Kalman coordinate: x="
            << kalman.X()
            << " cm, y="
            << kalman.Y()
            << " cm\n";

    std::cout << "distance: x = "
            << odomDistanceX
            << ", y = "
            << odomDistanceY
            << std::endl;

    std::cout << "PMW3901 sensor integrated distance: x="
            << opticalDistanceX + std::sin(finalAngleRad) * OPTICAL_SENSOR_DISTANCE_BEHIND_CENTER_CM
            << " cm, y="
            << opticalDistanceY + (OPTICAL_SENSOR_DISTANCE_BEHIND_CENTER_CM - std::cos(finalAngleRad) * OPTICAL_SENSOR_DISTANCE_BEHIND_CENTER_CM)
            << " cm\n";

    if (stopRequested)
    {
        std::cout << "Stopped by Ctrl+C\n";
    }

    return result;
}  