#include "hardware/Motor.h"

#include <atomic>
#include <chrono>
#include <csignal>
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
    // std::cout << "Press Ctrl+C to stop\n";

    float positionCm = 0.0f;
    const auto readPosition = [&motor](float *position)
    {
        const auto start = std::chrono::steady_clock::now();
        const bool ok = motor.GetPositionCm(position);
        const auto end = std::chrono::steady_clock::now();
        const double durationMs =
            std::chrono::duration<double, std::milli>(end - start).count();
        std::cout << "[GetPositionCm] duration=" << durationMs
                  << " ms status=" << (ok ? "OK" : "FAIL") << '\n';
        return ok;
    };
    if (readPosition(&positionCm))
    {
        std::cout << "Position: " << positionCm << " cm\n";
    }

    motor.SetSpeedCms(speedCms);
    std::this_thread::sleep_for(std::chrono::milliseconds(10000));
    std::cout << "Stop\n";
    motor.SetSpeedCms(0.0f);
    while (!stopRequested)
    {
        if (readPosition(&positionCm))
        {
            std::cout << "Position: " << positionCm << " cm\n";
        }
        else
        {
            std::cout << "fail\n";
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::cout << "\nStopping motor...\n";
    motor.SetSpeedCms(0.0f);

    return 0;
}
