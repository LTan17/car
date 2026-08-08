#include "sensor/pmw3901.h"

#include <chrono>
#include <exception>
#include <iostream>
#include <thread>

int main()
{
    try
    {
        PMW3901 sensor;
        sensor.initialize();
        float distance_x = 0.0f, distance_y = 0.0f;
        while (true)
        {
            const PMW3901::Velocity velocity = sensor.readVelocity(45.0f);
            sensor.readDistance(&distance_x, &distance_y);
            std::cout
                << "vx = " << velocity.vx_cm_s << " cm/s, "
                << "vy = " << velocity.vy_cm_s << " cm/s, "
                << "SQUAL = "
                << static_cast<unsigned int>(velocity.surface_quality)
                << '\n';    

            std::cout 
                << "distance_x = "
                << distance_x   
                << " distance_y = "
                << distance_y
                <<std::endl;    

            std::this_thread::sleep_for(
                std::chrono::milliseconds(20));
        }
    }
    catch (const std::exception &error)
    {
        std::cerr << "PMW3901 error: "
                  << error.what() << '\n';
        return 1;
    }

    return 0;
}