#include "hardware/Motor.h"

#include <chrono>
#include <iostream>
#include <string>
#include <thread>

int main(int argc, char** argv)
{
    float speedCms = 5.0f;
    if (argc > 1)
    {
        speedCms = std::stof(argv[1]);
    }

    Motor motor;
    if (!motor.Init())
    {
        std::cerr << "Motor init failed\n";
        return 1;
    }

    std::cout << "Set motor speed " << speedCms << " cm/s for 2 seconds\n";
    motor.SetSpeedCms(speedCms);
    std::this_thread::sleep_for(std::chrono::seconds(2));

    std::cout << "Stop motor\n";
    motor.SetSpeedCms(0.0f);
    return 0;
}
