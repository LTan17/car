#include "hardware/Motor.h"
#include "hardware/Servo.h"
#include "sensor/BNO055.h"
#include "sensor/pmw3901.h"

#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <thread>
#include <cstddef>
#include <limits>

struct SlipCompensation
{
    float velocityCmS;
    float steeringDeg;
    float a;  // Hệ số vận tốc dọc.
    float b;  // Hệ số vận tốc ngang.
};

constexpr SlipCompensation kSlipTable[] =
{
    {10.0f, 30.0f, 0.981f, 0.043f},
    {20.0f, 30.0f, 0.996f, 0.021f},

    {10.0f, 40.0f, 0.947f, 0.055f},
    {20.0f, 40.0f, 0.973f, 0.016f},
    {30.0f, 40.0f, 0.985f, -0.008f},
};

namespace
{
    volatile std::sig_atomic_t stopRequested = 0;

    constexpr float PI = 3.14159265358979323846f;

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

    float GetVehicleYawDeg(const BNO055::Data& data)
    {
        // Theo quy ước đang dùng trong test_bno:
        // vehicleYaw = 360 - rawYaw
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

    bool ReadBnoYawDeg(BNO055& bno, float* yawDeg)
    {
        if (yawDeg == nullptr)
        {
            return false;
        }

        BNO055::Data data;

        if (!bno.read(data))
        {
            std::cerr << "BNO055 read failed: "
                    << bno.lastError()
                    << '\n';

            return false;
        }

        *yawDeg = GetVehicleYawDeg(data);
        return true;
    }

    void PrintUsage(const char* programName)
    {
        std::cout
            << "Usage:\n"
            << "  " << programName
            << " <servo_angle_deg> <motor_speed_cm_s> <run_time_s> [log_interval_ms]\n\n"
            << "Example:\n"
            << "  " << programName << " 30 5.0 10 100\n";
    }
} // namespace

SlipCompensation getSlipCompensation(float velocityCmS, float servoAngleDeg)
{
    // Bảng hiện tại đang lưu độ lớn góc lái.
    const float steeringMagnitudeDeg = std::fabs(servoAngleDeg);

    std::size_t bestIndex = 0;
    float bestDistance = std::numeric_limits<float>::max();

    for (std::size_t i = 0;
         i < std::size(kSlipTable);
         ++i)
    {
        const float velocityError =
            velocityCmS - kSlipTable[i].velocityCmS;

        const float steeringError =
            steeringMagnitudeDeg -
            kSlipTable[i].steeringDeg;

        // Chuẩn hóa để độ và cm/s có ảnh hưởng gần tương đương.
        const float distance =
            velocityError * velocityError +
            steeringError * steeringError;

        if (distance < bestDistance)
        {
            bestDistance = distance;
            bestIndex = i;
        }
    }

    SlipCompensation result = kSlipTable[bestIndex];

    if (servoAngleDeg < 0.0f)
    {
        result.b = -result.b;
    }

    return result;
}

int main(int argc, char** argv)
{
    if (argc < 4)
    {
        PrintUsage(argv[0]);
        return 1;
    }

    int servoAngleDeg = 0;
    float motorSpeedCms = 0.0f;
    float runTimeSeconds = 0.0f;
    int logIntervalMs = 100;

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
    catch (const std::exception& e)
    {
        std::cerr << "Invalid argument: " << e.what() << '\n';
        PrintUsage(argv[0]);
        return 1;
    }

    if (runTimeSeconds <= 0.0f || logIntervalMs <= 0)
    {
        std::cerr
            << "run_time_s and log_interval_ms must be greater than 0\n";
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
        std::cerr << "BNO055 init failed: "
                  << bno.lastError()
                  << '\n';

        return 1;
    }

    std::cout << "BNO055 initialized at address 0x"
              << std::hex
              << static_cast<unsigned>(bno.address())
              << std::dec
              << "\n";

    servo.SetPWMFreq(50);

    std::cout << "Set servo angle: "
              << servoAngleDeg
              << " deg\n";

    servo.SetAngle(static_cast<int16_t>(servoAngleDeg));

    // Chờ servo quay đến góc đặt trước khi motor bắt đầu chạy.
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    float previousPositionCm = 0.0f;

    if (!motor.GetPositionCm(&previousPositionCm))
    {
        std::cerr << "Cannot read initial motor position\n";
        return 1;
    }

    float initialYawDeg = 0.0f;

    if (!ReadBnoYawDeg(bno, &initialYawDeg))
    {
        std::cerr << "Cannot read initial BNO yaw\n";
        return 1;
    }

    // Tọa độ ban đầu.
    float xCm = 0.0f;
    float yCm = 0.0f;

    // Lưu góc lệch cuối cùng, dùng cho đoạn finalDelta sau khi stop.
    float lastDeltaYawDeg = 0.0f;

    std::cout << std::fixed << std::setprecision(3);

    std::cout << "Initial motor position: "
              << previousPositionCm
              << " cm\n";

    std::cout << "Initial BNO yaw: "
              << initialYawDeg
              << " deg\n";

    std::cout << "Run motor at "
              << motorSpeedCms
              << " cm/s for "
              << runTimeSeconds
              << " s\n";

    motor.SetSpeedCms(motorSpeedCms);

    const auto startTime = std::chrono::steady_clock::now();
    const auto runDuration = std::chrono::duration<float>(runTimeSeconds);


    PMW3901 sensor;
    sensor.initialize();
    float distance_x = 0.0f, distance_y = 0.0f;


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

            std::this_thread::sleep_for(
                std::chrono::milliseconds(logIntervalMs));

            continue;
        }

        float currentYawDeg = 0.0f;

        if (!ReadBnoYawDeg(bno, &currentYawDeg))
        {
            std::this_thread::sleep_for(
                std::chrono::milliseconds(logIntervalMs));

            continue;
        }

        // Quãng đường tăng thêm từ lần đọc trước.
        const float deltaSCm =
            currentPositionCm - previousPositionCm;

        previousPositionCm = currentPositionCm;

        // Góc lệnh/góc lệch so với yaw ban đầu.
        const float deltaYawDeg =
            NormalizeAngleDeg(currentYawDeg - initialYawDeg);

        lastDeltaYawDeg = deltaYawDeg;

        const float angleRad = DegreeToRadian(deltaYawDeg);
        // if(deltaYawDeg > 90)
        // {
        //   break;
        // }
        // Theo hệ trục:
        // y = deltaS * cos(angle)
        // x = deltaS * sin(angle)

        // const float deltaXCm =
        //     deltaSCm * std::sin(angleRad);

        // const float deltaYCm =
        //     deltaSCm * std::cos(angleRad);
        
        const SlipCompensation slip = getSlipCompensation(motorSpeedCms, servoAngleDeg);

        const float sinAngle = std::sin(angleRad);
        const float cosAngle = std::cos(angleRad);

        const float deltaXCm = deltaSCm * (slip.a * sinAngle + slip.b * cosAngle);

        const float deltaYCm = deltaSCm * (slip.a * cosAngle - slip.b * sinAngle);

        // Tích phân rời rạc liên tục.
        xCm += deltaXCm;
        yCm += deltaYCm;

        const float elapsedSeconds =
            std::chrono::duration<float>(elapsed).count();

        std::cout
            << "[t=" << elapsedSeconds << " s]"
            << " pos=" << currentPositionCm << " cm"
            << " dS=" << deltaSCm << " cm"
            << " angle=" << deltaYawDeg << " deg"
            << " x=" << xCm << " cm"
            << " y=" << yCm << " cm\n";

        const PMW3901::Velocity velocity = sensor.readVelocity(-deltaYawDeg);
        sensor.readDistance(&distance_x, &distance_y);
        std::cout 
            << "distance_x = "
            << distance_x   
            << " distance_y = "
            << distance_y
            <<std::endl;  

        std::this_thread::sleep_for(std::chrono::milliseconds(logIntervalMs));
    }

    std::cout << "Stop motor\n";
    motor.SetSpeedCms(0.0f);
    servo.SetAngle(0);

    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    // Đọc lần cuối để cộng nốt đoạn đường trong lúc dừng.
    float finalPositionCm = 0.0f;

    if (motor.GetPositionCm(&finalPositionCm))
    {
        const float finalDeltaSCm = finalPositionCm - previousPositionCm;

        float finalYawDeg = 0.0f;
        float finalDeltaYawDeg = lastDeltaYawDeg;

        if (ReadBnoYawDeg(bno, &finalYawDeg))
        {
            finalDeltaYawDeg = NormalizeAngleDeg(finalYawDeg - initialYawDeg);
        }
        else
        {
            std::cerr << "Cannot read final BNO yaw, using last yaw angle\n";
        }

        const float finalAngleRad = DegreeToRadian(finalDeltaYawDeg);

        xCm += finalDeltaSCm * std::sin(finalAngleRad);
        yCm += finalDeltaSCm * std::cos(finalAngleRad);

        std::cout << "Final motor position: "
                  << finalPositionCm
                  << " cm\n";

        std::cout << "Final angle: "
                  << finalDeltaYawDeg
                  << " deg\n";

        const PMW3901::Velocity velocity = sensor.readVelocity(-finalDeltaYawDeg);
        sensor.readDistance(&distance_x, &distance_y);

    }
    else
    {
        std::cerr << "Cannot read final motor position\n";
    }

    std::cout << "Final coordinate:"
              << " x=" << xCm << " cm,"
              << " y=" << yCm << " cm\n";

    std::cout << "distance_x = " << distance_x   
              << " distance_y = " << distance_y
              <<std::endl;  

    if (stopRequested)
    {
        std::cout << "Stopped by Ctrl+C\n";
    }

    return 0;
}