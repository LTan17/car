#include "hardware/Motor.h"
#include "common/Logger.h"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <string>
#include <unistd.h>
#include <poll.h>
#include <unistd.h>
#include <cerrno>

Motor::~Motor()
{
    if (_device != -1)
    {
        close(_device);
    }
}

bool Motor::Init()
{
    _device = open(_device_port, O_RDWR | O_NOCTTY);
    if (_device == -1)
    {
        common::Logger::Error("Motor", "open",
                              std::string("cannot open ") + _device_port +
                                  ": " + std::strerror(errno));
        return false;
    }

    termios tty;
    std::memset(&tty, 0, sizeof(tty));
    if (tcgetattr(_device, &tty) != 0)
    {
        common::Logger::Error("Motor", "tcgetattr", std::strerror(errno));
        return false;
    }

    cfmakeraw(&tty);
    cfsetospeed(&tty, B115200);
    cfsetispeed(&tty, B115200);

    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 1;

    if (tcsetattr(_device, TCSANOW, &tty) != 0)
    {
        common::Logger::Error("Motor", "tcsetattr", std::strerror(errno));
        return false;
    }

    SendInitCommand();
    return true;
}

void Motor::SendCommand(const char *cmd, bool IsReadRes)
{
    if (_device < 0)
    {
        common::Logger::Error("Motor", "uart_write", "device is not open");
        return;
    }
    if (cmd == nullptr)
    {
        common::Logger::Error("Motor", "uart_write", "null command");
        return;
    }

    const size_t length = std::strlen(cmd);
    const ssize_t written = write(_device, cmd, length);
    if (written < 0)
    {
        common::Logger::Error("Motor", "uart_write", std::strerror(errno));
        return;
    }
    if (static_cast<size_t>(written) != length)
    {
        common::Logger::Error("Motor", "uart_write", "short write");
        return;
    }
    if (IsReadRes)
    {
        ReadDriverResponse();
    }
}

void Motor::ReadDriverResponse()
{
    usleep(10000);

    char readBuf[256];
    std::string response;
    int bytesRead = 0;

    while ((bytesRead = read(_device, readBuf, sizeof(readBuf) - 1)) > 0)
    {
        readBuf[bytesRead] = '\0';
        response += readBuf;
    }

    if (bytesRead < 0)
    {
        common::Logger::Error("Motor", "uart_read", std::strerror(errno));
        return;
    }

    if (!response.empty())
    {
        std::cout << "[Driver -> MCU]: " << response;
        if (response.back() != '\n')
        {
            std::cout << '\n';
        }
    }
}

void Motor::SaveAndResetDriver()
{
    SendCommand("N1 $101=1\n");
    usleep(1000000);
}

void Motor::SendInitCommand()
{
    SendCommand("N1 O K1\n");
    usleep(20000);
    SendCommand("N1 O D1\n");
    usleep(20000);
    SendCommand("N1 $008=0\n");
    const std::string cmd = std::string("N1 $002=") + std::to_string(PulsePerRound) + "\n";
    SendCommand(cmd.c_str());

    SetMode(1);
    SaveAndResetDriver();
    SendCommand("N1 O U C r\n");
    usleep(500000);
}

void Motor::SetMode(uint8_t mode)
{
    if (mode != 1 && mode != 2)
    {
        common::Logger::Warn("Motor", "set_mode", "invalid mode");
        return;
    }

    const std::string cmd = "N1 O M" + std::to_string(mode + 2) + "\n";
    SendCommand(cmd.c_str());
}

void Motor::AutoTunePid()
{
    SendCommand("N1 O T\n");
    usleep(5000000);
    SetMode(1);
    SaveAndResetDriver();
}

void Motor::SetSpeedRad(float Rad)
{
    const std::string cmd = "N1 v" + std::to_string(Rad) + "\n";
    SendCommand(cmd.c_str());
}

void Motor::SetSpeedCms(float Cms)
{
    const std::string cmd = "N1 v" + std::to_string((Cms * 2.0f) / D) + "\n";
    SendCommand(cmd.c_str());
}

void Motor::SetSpeedPositionRad(float Position, float Rad)
{
    const std::string cmd =
        "N1 p" + std::to_string(Position) + " v" + std::to_string(Rad) + "\n";
    SendCommand(cmd.c_str());
}

void Motor::SetSpeedPositionCms(float PositionCm, float Cms)
{
    const std::string cmd =
        "N1 p" + std::to_string((PositionCm * 2.0f) / D) +
        " v" + std::to_string((Cms * 2.0f) / D) + "\n";
    SendCommand(cmd.c_str());
}

bool Motor::GetStatus(char *buffer, std::size_t bufferSize)
{
    if (buffer == nullptr || bufferSize < 2 || _device < 0)
    {
        std::cout << "2-1\n";
        return false;
    }

    buffer[0] = '\0';

    // Xóa dữ liệu RX cũ.
    if (::tcflush(_device, TCIFLUSH) != 0)
    {
        common::Logger::Error(
            "Motor",
            "tcflush",
            std::strerror(errno));
        std::cout << "2-2\n";
        return false;
    }

    SendCommand("N1 O G1\n", false);

    char rawBuffer[512];
    std::size_t totalBytes = 0;

    constexpr int idleTimeoutMs = 10;
    while (totalBytes < sizeof(rawBuffer) - 1)
    {
        pollfd uart{_device, POLLIN, 0};
        const int ready = ::poll(&uart, 1, idleTimeoutMs);
        if (ready == 0)
        {
            break;
        }
        if (ready < 0)
        {
            if (errno == EINTR)
                continue;
            common::Logger::Error("Motor", "uart_poll", std::strerror(errno));
            return false;
        }
        if (uart.revents & (POLLERR | POLLHUP | POLLNVAL))
        {
            common::Logger::Error("Motor", "uart_poll", "UART disconnected or unavailable");
            return false;
        }
        if (!(uart.revents & POLLIN))
            continue;

        const ssize_t bytesRead = ::read(_device, rawBuffer + totalBytes, sizeof(rawBuffer) - 1 - totalBytes);

        if (bytesRead > 0)
        {
            totalBytes += static_cast<std::size_t>(bytesRead);
            continue;
        }

        if (bytesRead == 0)
        {
            break;
        }

        if (errno == EINTR)
        {
            continue;
        }

        common::Logger::Error(
            "Motor",
            "uart_read",
            std::strerror(errno));
        std::cout << "2-3\n";
        return false;
    }

    rawBuffer[totalBytes] = '\0';

    // Tìm dòng status thay vì giả định nó luôn là dòng thứ hai.
    const char *statusStart = std::strstr(rawBuffer, "N1 p");

    if (statusStart == nullptr)
    {
        std::cout << "2-4\n";
        return false;
    }

    // Tìm cuối dòng status.
    const char *statusEnd = std::strchr(statusStart, '\n');

    std::size_t statusLength = 0;

    if (statusEnd != nullptr)
    {
        statusLength =
            static_cast<std::size_t>(statusEnd - statusStart);
    }
    else
    {
        statusLength = std::strlen(statusStart);
    }

    // Bỏ CR nếu response kết thúc bằng "\r\n".
    while (statusLength > 0 &&
           (statusStart[statusLength - 1] == '\r' ||
            statusStart[statusLength - 1] == ' '))
    {
        --statusLength;
    }

    if (statusLength >= bufferSize)
    {
        std::cout << "2-5\n";
        return false;
    }

    std::memcpy(buffer, statusStart, statusLength);
    buffer[statusLength] = '\0';
    return true;
}

bool Motor::GetPositionCm(float *positionCm)
{
    if (positionCm == nullptr)
    {
        std::cout << "1\n";
        return false;
    }

    char response[256];

    if (!GetStatus(response, sizeof(response)))
    {
        std::cout << "2\n";
        return false;
    }

    int address = 0;
    float positionRad = 0.0f;

    if (std::sscanf(response, "N%d p%f", &address, &positionRad) != 2)
    {
        std::cout << "3\n";
        return false;
    }

    constexpr float wheelRadiusCm = 6.5f / 2.0f;

    *positionCm = positionRad * wheelRadiusCm;

    return true;
}
