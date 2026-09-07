#include "hardware/Motor.h"
#include "sensor/Encoder.h"

#include <algorithm>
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
        double previousCount = 0.0;
        double previousMotorPositionCm = 0.0;
        bool havePreviousSample = false;
        constexpr double absoluteToleranceCms = 0.5;
        constexpr double relativeTolerance = 0.10;
        bool driving = true;
        std::cout << "GPIO A=149 B=200; x2=660 counts/wheel turn\n"
                  << "Set motor speed: " << speedCms << " cm/s for 10 seconds\n"
                  << "Compare tolerance: max(0.5 cm/s, 10% of driver speed)\n"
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
            // The UART response has no measurement timestamp. Approximate its
            // sample time by the request midpoint, and interpolate GPIO count
            // across the same request. This is approximate during acceleration.
            const auto readStart = std::chrono::steady_clock::now();
            const auto countBefore = encoder.count();
            float motorPositionCm = 0.0f;
            const bool valid = motor.GetPositionCm(&motorPositionCm) &&
                               std::isfinite(motorPositionCm);
            const auto countAfter = encoder.count();
            const auto readEnd = std::chrono::steady_clock::now();
            if (!encoder.isRunning())
                throw std::runtime_error("Encoder read failed: " + encoder.lastError());
            // The UART call can cross the drive deadline.
            if (driving && (readEnd >= driveEnd || stopRequested))
            {
                motor.SetSpeedCms(0.0f);
                driving = false;
                std::cout << "Motor stopped; continuing encoder readings.\n";
            }
            const auto sampleTime = readStart + (readEnd - readStart) / 2;
            const double sampleCount = (static_cast<double>(countBefore) +
                                        static_cast<double>(countAfter)) / 2.0;
            const double gpioPositionCm = sampleCount * wheelCircumferenceCm / countsPerWheelTurn;
            const double readMs = std::chrono::duration<double, std::milli>(readEnd - readStart).count();
            std::cout << "Count: " << countAfter << " GPIO position: " << gpioPositionCm << " cm";
            if (!valid)
            {
                havePreviousSample = false;
                std::cout << " GetPositionCm failed; comparison=N/A\n";
            }
            else
            {
                std::cout << " Driver position: " << motorPositionCm << " cm";
                const double seconds = std::chrono::duration<double>(sampleTime - previousTime).count();
                if (havePreviousSample && seconds > 0.0)
                {
                    const double gpioSpeedCms = (sampleCount - previousCount) *
                        wheelCircumferenceCm / (countsPerWheelTurn * seconds);
                    const double driverSpeedCms = (motorPositionCm - previousMotorPositionCm) / seconds;
                    const double differenceCms = gpioSpeedCms - driverSpeedCms;
                    const double toleranceCms = std::max(absoluteToleranceCms,
                        relativeTolerance * std::fabs(driverSpeedCms));
                    std::cout << " GPIO speed: " << gpioSpeedCms
                              << " Driver speed: " << driverSpeedCms
                              << " Delta(GPIO-driver): " << differenceCms << " cm/s"
                              << " Compare: " << (std::fabs(differenceCms) <= toleranceCms ? "MATCH" : "DIFFER")
                              << " dt: " << seconds << " s";
                }
                else
                    std::cout << " comparison=N/A (collecting baseline)";
                std::cout << " UART read: " << readMs << " ms\n";
                previousTime = sampleTime;
                previousCount = sampleCount;
                previousMotorPositionCm = motorPositionCm;
                havePreviousSample = true;
            }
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
