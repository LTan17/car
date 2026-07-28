#include "hardware/Servo.h"

#include <chrono>
#include <iostream>
#include <thread>

namespace
{
void SetAndWait(Servo& servo, int angle)
{
    std::cout << "Servo angle " << angle << "\n";
    servo.SetAngle(static_cast<int16_t>(angle));
    std::this_thread::sleep_for(std::chrono::milliseconds(2000));
}
} // namespace

int main()
{
    Servo servo;
    if (!servo.Init())
    {
        std::cerr << "Servo init failed\n";
        return 1;
    }

    servo.SetPWMFreq(50);
    SetAndWait(servo, -30);
    SetAndWait(servo, 0);
    SetAndWait(servo, 30);
    SetAndWait(servo, 0);
    return 0;
}
