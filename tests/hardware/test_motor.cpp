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

int main(int argc, char** argv)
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

    std::cout << "Set motor speed: " << speedCms << " cm/s\n";
    std::cout << "Press Ctrl+C to stop\n";

    motor.SetSpeedCms(speedCms);

    while (!stopRequested)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    std::cout << "\nStopping motor...\n";
    motor.SetSpeedCms(0.0f);

    return 0;
}