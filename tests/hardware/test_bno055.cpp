#include "sensor/BNO055.h"

#include <chrono>
#include <iostream>
#include <thread>

int main()
{
    BNO055 bno;
    if (!bno.initialize())
    {
        std::cerr << "BNO055 init failed: " << bno.lastError() << "\n";
        return 1;
    }

    while (true)
    {
        BNO055::Data data;
        if (!bno.read(data))
        {
            std::cerr << "BNO055 read failed: " << bno.lastError() << "\n";
            return 1;
        }

        std::cout << "yaw=" << data.eulerDeg.x
                  << " roll=" << data.eulerDeg.y
                  << " pitch=" << data.eulerDeg.z
                  << " temp=" << data.temperatureC
                  << "\n";

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}
