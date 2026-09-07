#include "hardware/Motor.h"

#include <atomic>
#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

volatile std::sig_atomic_t stopRequested = 0;

void HandleSignal(int signal)
{
    if (signal == SIGINT)
    {
        stopRequested = 1;
    }
}

int main(int argc, char **argv)
{
    float speedCms = 5.0f;

    if (argc > 1)
    {
        speedCms = std::stof(argv[1]);
    }

    std::signal(SIGINT, HandleSignal);

    Motor motor;

    if (!motor.Init())
    {
        std::cerr << "Motor init failed\n";
        return 1;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    if (argc > 2)
    {
        if (std::string(argv[2]) == "tune")
        {
            std::cout << "tune \n";
            motor.AutoTunePid();
            std::this_thread::sleep_for(std::chrono::milliseconds(5000));
        }
    }

    std::cout << "Set motor speed: " << speedCms << " cm/s\n";
    std::cout << "Reading speed every 100 ms; press Ctrl+C to stop\n";
    std::cout << std::fixed << std::setprecision(3);

    float positionCm = 0.0f;
    auto previousSampleTime = std::chrono::steady_clock::time_point{};
    bool havePreviousPosition = false;

    const auto readPosition = [&motor](float *position,
                                       std::chrono::steady_clock::time_point *resultTime,
                                       double *readDurationMs)
    {
        const auto start = std::chrono::steady_clock::now();
        const bool ok = motor.GetPositionCm(position);
        *resultTime = std::chrono::steady_clock::now();
        *readDurationMs =
            std::chrono::duration<double, std::milli>(*resultTime - start).count();
        return ok;
    };

    double initialReadDurationMs = 0.0;
    if (readPosition(&positionCm, &previousSampleTime, &initialReadDurationMs))
    {
        havePreviousPosition = true;
        std::cout << "Position: " << positionCm
                  << " cm, read_time: " << initialReadDurationMs << " ms\n";
    }
    else
    {
        std::cout << "Initial GetPositionCm failed, read_time: "
                  << initialReadDurationMs << " ms\n";
    }

    motor.SetSpeedCms(speedCms);
    auto nextReadTime = std::chrono::steady_clock::now();
    while (!stopRequested)
    {
        std::this_thread::sleep_until(nextReadTime);
        nextReadTime += std::chrono::milliseconds(100);

        const float previousPositionCm = positionCm;
        std::chrono::steady_clock::time_point resultTime;
        double readDurationMs = 0.0;
        if (readPosition(&positionCm, &resultTime, &readDurationMs))
        {
            if (havePreviousPosition)
            {
                const double deltaTimeSeconds =
                    std::chrono::duration<double>(resultTime - previousSampleTime).count();
                const double measuredSpeedCms =
                    deltaTimeSeconds > 0.0
                        ? (positionCm - previousPositionCm) / deltaTimeSeconds
                        : 0.0;
                std::cout << "Position: " << positionCm
                          << " cm, Speed: " << measuredSpeedCms
                          << " cm/s, read_time: " << readDurationMs << " ms\n";
            }
            else
            {
                std::cout << "Position: " << positionCm
                          << " cm, Speed: N/A, read_time: "
                          << readDurationMs << " ms\n";
            }
            previousSampleTime = resultTime;
            havePreviousPosition = true;
        }
        else
        {
            std::cout << "GetPositionCm failed, read_time: "
                      << readDurationMs << " ms\n";
            havePreviousPosition = false;
        }
    }
    std::cout << "\nStopping motor...\n";
    motor.SetSpeedCms(0.0f);

    return 0;
}
