#include "hardware/Motor.h"
#include "sensor/Encoder.h"

#include <chrono>
#include <cmath>
#include <csignal>
#include <exception>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

namespace
{
    volatile std::sig_atomic_t stopRequested = 0;
    void HandleSignal(int) { stopRequested = 1; }
    constexpr double countsPerWheelTurn = 11.0 * 30.0 * 2.0;              // 330 pulses, 660 counts
    constexpr double wheelCircumferenceCm = 3.14159265358979323846 * 6.5; // Motor.h
    struct StopMotor
    {
        Motor &motor;
        ~StopMotor() { motor.SetSpeedCms(0.0f); }
    };
    bool WaitWhileReading(Encoder &encoder, std::chrono::milliseconds duration)
    {
        const auto end = std::chrono::steady_clock::now() + duration;
        while (!stopRequested && std::chrono::steady_clock::now() < end)
        {
            if (!encoder.isRunning())
                return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        return encoder.isRunning();
    }
}

int main(int argc, char **argv)
{
    try
    {
        if (argc > 3 || (argc == 3 && std::string(argv[2]) != "tune"))
            throw std::invalid_argument("Usage: test_motor [speed_cm_s] [tune]");
        float speedCms = 5.0f;
        if (argc > 1)
        {
            std::size_t used = 0;
            speedCms = std::stof(argv[1], &used);
            if (used != std::string(argv[1]).size() || !std::isfinite(speedCms))
                throw std::invalid_argument("Speed must be a finite number");
        }
        std::signal(SIGINT, HandleSignal);
        std::signal(SIGTERM, HandleSignal);
        Encoder encoder(149, 200);
        if (!encoder.initialize())
            throw std::runtime_error("Encoder init failed: " + encoder.lastError());
        Motor motor;
        if (!motor.Init())
            throw std::runtime_error("Motor init failed");
        StopMotor stopOnExit{motor};
        if (!WaitWhileReading(encoder, std::chrono::milliseconds(1000)))
            throw std::runtime_error(encoder.lastError());
        if (stopRequested)
            return 0;
        if (argc == 3)
        {
            std::cout << "Auto-tuning motor PID...\n";
            motor.AutoTunePid();
            if (!WaitWhileReading(encoder, std::chrono::milliseconds(5000)))
                throw std::runtime_error(encoder.lastError());
            motor.SetSpeedCms(0.0f);
            if (stopRequested)
                return 0;
        }
        // Position is relative to this test's start, measured at the wheel.
        encoder.reset();
        auto previousTime = std::chrono::steady_clock::now();
        const auto driveEnd = previousTime + std::chrono::seconds(10);
        std::int64_t previousCount = 0;
        bool driving = true;
        std::cout << "GPIO A=149 B=200; x2=660 counts/wheel turn\n"
                  << "Set motor speed: " << speedCms << " cm/s for 10 seconds\n"
                  << "Press Ctrl+C to stop.\n"
                  << std::fixed << std::setprecision(3);
        motor.SetSpeedCms(speedCms);
        while (!stopRequested)
        {
            if (!encoder.isRunning())
                throw std::runtime_error("Encoder read failed: " + encoder.lastError());
            const auto now = std::chrono::steady_clock::now();
            if (driving && now >= driveEnd)
            {
                motor.SetSpeedCms(0.0f);
                driving = false;
                std::cout << "Motor stopped; continuing encoder readings.\n";
            }
            const auto count = encoder.count();
            const double seconds = std::chrono::duration<double>(now - previousTime).count();
            const double turns = static_cast<double>(count) / countsPerWheelTurn;
            const double rpm = seconds > 0.0
                                   ? static_cast<double>(count - previousCount) * 60.0 / (countsPerWheelTurn * seconds)
                                   : 0.0;
            std::cout << "Count: " << count << " Position: " << turns * wheelCircumferenceCm
                      << " cm/s: " << rpm / 60.0 << '\n';
            previousTime = now;
            previousCount = count;
            if (!WaitWhileReading(encoder, std::chrono::milliseconds(100)))
                throw std::runtime_error("Encoder read failed: " + encoder.lastError());
        }
        std::cout << "\nStopping motor...\n";
        return 0;
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
