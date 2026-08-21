#include "sensor/UWB.h"

#include <chrono>
#include <csignal>
#include <exception>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

namespace
{
    volatile std::sig_atomic_t stopRequested = 0;

    void handleSignal(int signal)
    {
        if (signal == SIGINT || signal == SIGTERM)
        {
            stopRequested = 1;
        }
    }

    void printUsage(const char *programName)
    {
        std::cerr
            << "Usage:\n"
            << "  " << programName
            << " [device] [interval_ms] [timeout_ms]\n\n"
            << "Defaults:\n"
            << "  device      = /dev/ttyUSB0\n"
            << "  interval_ms = 100\n"
            << "  timeout_ms  = 500\n\n"
            << "Example:\n"
            << "  " << programName << " /dev/ttyUSB0 100 500\n";
    }
} // namespace

int main(int argc, char *argv[])
{
    if (argc > 4)
    {
        printUsage(argv[0]);
        return 1;
    }

    std::string device = "/dev/ttyUSB0";
    int intervalMs = 100;
    int timeoutMs = 500;

    try
    {
        if (argc >= 2)
        {
            device = argv[1];
        }
        if (argc >= 3)
        {
            intervalMs = std::stoi(argv[2]);
        }
        if (argc >= 4)
        {
            timeoutMs = std::stoi(argv[3]);
        }
    }
    catch (const std::exception &error)
    {
        std::cerr << "Invalid argument: " << error.what() << '\n';
        printUsage(argv[0]);
        return 1;
    }

    if (device.empty() || intervalMs < 0 || timeoutMs <= 0)
    {
        std::cerr << "Device must not be empty, interval_ms must be >= 0, "
                     "and timeout_ms must be > 0\n";
        printUsage(argv[0]);
        return 1;
    }

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    UWB uwb(device);
    if (!uwb.initialize())
    {
        std::cerr << "UWB init failed: " << uwb.lastError() << '\n';
        return 1;
    }

    std::cout << "UWB initialized on " << device << " (115200 8N1)\n"
              << "Reading position; press Ctrl+C to stop.\n";

    const auto timeout = std::chrono::milliseconds(timeoutMs);
    std::cout << std::fixed << std::setprecision(3);

    while (!stopRequested)
    {
        UWB::Position position;
        if (uwb.getPosition(position, timeout))
        {
            std::cout
                << "x=" << position.x
                << " y=" << position.y
                << " z=" << position.z
                << " qf=" << position.qf
                << '\n';
        }
        else
        {
            std::cerr << "UWB read failed: " << uwb.lastError() << '\n';
        }

        if (intervalMs > 0 && !stopRequested)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(intervalMs));
        }
    }

    std::cout << "Stopping UWB test.\n";
    return 0;
}
