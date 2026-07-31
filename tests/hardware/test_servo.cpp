#include "hardware/Servo.h"

#include <cstdint>
#include <iostream>
#include <limits>
#include <string>

int main()
{
    Servo servo;

    if (!servo.Init())
    {
        std::cerr << "Servo init failed\n";
        return 1;
    }

    servo.SetPWMFreq(50);

    while (true)
    {
        std::cout << "Nhap goc quay (hoac q de thoat): ";

        std::string input;
        std::getline(std::cin, input);

        if (input == "q" || input == "Q")
        {
            break;
        }

        try
        {
            std::size_t parsedCharacters = 0;
            int angle = std::stoi(input, &parsedCharacters);

            // Kiểm tra xem người dùng có nhập thêm ký tự không hợp lệ hay không.
            if (parsedCharacters != input.size())
            {
                std::cerr << "Gia tri khong hop le.\n";
                continue;
            }

            // int16_t chỉ chứa giá trị từ -32768 đến 32767.
            if (angle < std::numeric_limits<int16_t>::min() ||
                angle > std::numeric_limits<int16_t>::max())
            {
                std::cerr << "Goc nam ngoai pham vi cho phep.\n";
                continue;
            }

            std::cout << "Dang quay servo den goc " << angle << " do\n";
            servo.SetAngle(static_cast<int16_t>(angle));
        }
        catch (const std::invalid_argument&)
        {
            std::cerr << "Vui long nhap mot so nguyen.\n";
        }
        catch (const std::out_of_range&)
        {
            std::cerr << "Gia tri vua nhap qua lon.\n";
        }
    }

    servo.SetAngle(0);

    return 0;
}