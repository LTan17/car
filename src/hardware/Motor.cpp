#include "hardware/Motor.h"
#include "common/Logger.h"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <string>
#include <unistd.h>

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

void Motor::SendCommand(const char *cmd)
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

    ReadDriverResponse();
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
    usleep(500000);
}

void Motor::SendInitCommand()
{
    SendCommand("N1 O K1\n");
    usleep(20000);
    SendCommand("N1 O D1\n");
    usleep(20000);
    SendCommand("N1 $008=0\n");
    usleep(20000);
    SendCommand("N1 $002=700\n");
    usleep(20000);
    SetMode(1);
    SaveAndResetDriver();
    SendCommand("N1 O U C r\n");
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
    const std::string cmd = "N1 v" + std::to_string((Cms * 2.0f) / 6.5f) + "\n";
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
        "N1 p" + std::to_string((PositionCm * 2.0f) / 6.5f) +
        " v" + std::to_string((Cms * 2.0f) / 6.5f) + "\n";
    SendCommand(cmd.c_str());
}
