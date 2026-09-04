#include "sensor/UWB.h"

#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <regex>
#include <sstream>
#include <termios.h>
#include <unistd.h>
#include <utility>

namespace
{
    std::string errnoMessage(const std::string &action)
    {
        const int error = errno;
        std::ostringstream message;
        message << action << ": " << std::strerror(error);
        return message.str();
    }
} // namespace

UWB::UWB(std::string device)
    : device_(std::move(device))
{
}

UWB::~UWB()
{
    close();
}

bool UWB::initialize()
{
    std::lock_guard<std::mutex> lock(mutex_);
    clearError();
    closeUnlocked();

    fd_ = ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
    if (fd_ < 0)
    {
        setError(errnoMessage("Cannot open " + device_));
        return false;
    }

    if (!configurePort())
    {
        closeUnlocked();
        return false;
    }

    if (::tcflush(fd_, TCIOFLUSH) != 0)
    {
        setError(errnoMessage("Cannot flush " + device_));
        closeUnlocked();
        return false;
    }

    constexpr char enterShell[] = "\r\r";
    if (!writeAll(enterShell, sizeof(enterShell) - 1))
    {
        closeUnlocked();
        return false;
    }

    if (::tcdrain(fd_) != 0)
    {
        setError(errnoMessage("Cannot drain " + device_));
        closeUnlocked();
        return false;
    }

    // Discard the shell prompt/response produced by "\r\r" so the first
    // position request starts with an empty receive buffer.
    if (::tcflush(fd_, TCIFLUSH) != 0)
    {
        setError(errnoMessage("Cannot flush UWB receive buffer after initialization"));
        closeUnlocked();
        return false;
    }

    initialized_ = true;
    return true;
}

void UWB::close() noexcept
{
    std::lock_guard<std::mutex> lock(mutex_);
    closeUnlocked();
}

bool UWB::isInitialized() const noexcept
{
    std::lock_guard<std::mutex> lock(mutex_);
    return initialized_;
}

std::string UWB::lastError() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return lastError_;
}

bool UWB::getPosition(Position &position, std::chrono::milliseconds timeout)
{
    std::lock_guard<std::mutex> lock(mutex_);
    clearError();

    if (!initialized_ || fd_ < 0)
    {
        setError("UWB is not initialized");
        return false;
    }

    if (timeout.count() <= 0)
    {
        setError("UWB position timeout must be greater than zero");
        return false;
    }

    // Discard an old prompt or response so this call cannot return stale data.
    if (::tcflush(fd_, TCIFLUSH) != 0)
    {
        setError(errnoMessage("Cannot flush UWB receive buffer"));
        return false;
    }

    constexpr char command[] = "apg\r";
    if (!writeAll(command, sizeof(command) - 1))
    {
        return false;
    }

    const auto deadline = std::chrono::steady_clock::now() + timeout;
    std::string response;
    response.reserve(256);

    while (std::chrono::steady_clock::now() < deadline)
    {
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
        const int waitMs = static_cast<int>(remaining.count() > 0 ? remaining.count() : 1);

        pollfd descriptor{};
        descriptor.fd = fd_;
        descriptor.events = POLLIN;

        const int pollResult = ::poll(&descriptor, 1, waitMs);
        if (pollResult < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            setError(errnoMessage("UWB poll failed"));
            return false;
        }
        if (pollResult == 0)
        {
            break;
        }
        if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
        {
            setError("UWB serial port reported an error");
            return false;
        }

        char buffer[256];
        const ssize_t bytesRead = ::read(fd_, buffer, sizeof(buffer));
        if (bytesRead < 0)
        {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)
            {
                continue;
            }
            setError(errnoMessage("UWB read failed"));
            return false;
        }
        if (bytesRead == 0)
        {
            continue;
        }

        response.append(buffer, static_cast<std::size_t>(bytesRead));
        if (parsePosition(response, position))
        {
            return true;
        }

        if (response.size() > 4096)
        {
            setError("UWB response is too long or has an invalid format");
            return false;
        }
    }

    setError("Timed out waiting for UWB position response");
    return false;
}

bool UWB::getPosition(double &x, double &y, double &z, int &qf, std::chrono::milliseconds timeout)
{
    Position position;
    if (!getPosition(position, timeout))
    {
        return false;
    }

    x = position.x;
    y = position.y;
    z = position.z;
    qf = position.qf;
    return true;
}

bool UWB::configurePort()
{
    termios settings{};
    if (::tcgetattr(fd_, &settings) != 0)
    {
        setError(errnoMessage("Cannot read UWB serial settings"));
        return false;
    }

    ::cfmakeraw(&settings);

    settings.c_cflag &= static_cast<tcflag_t>(~CSIZE);
    settings.c_cflag |= static_cast<tcflag_t>(CS8 | CLOCAL | CREAD);
    settings.c_cflag &= static_cast<tcflag_t>(~(PARENB | PARODD | CSTOPB));
#ifdef CRTSCTS
    settings.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);
#endif
    settings.c_iflag &= static_cast<tcflag_t>(~(IXON | IXOFF | IXANY));
    settings.c_cc[VMIN] = 0;
    settings.c_cc[VTIME] = 0;

    if (::cfsetispeed(&settings, B115200) != 0 ||
        ::cfsetospeed(&settings, B115200) != 0)
    {
        setError(errnoMessage("Cannot set UWB baud rate"));
        return false;
    }

    if (::tcsetattr(fd_, TCSANOW, &settings) != 0)
    {
        setError(errnoMessage("Cannot apply UWB serial settings"));
        return false;
    }

    return true;
}

bool UWB::writeAll(const char *data, std::size_t size)
{
    std::size_t totalWritten = 0;
    while (totalWritten < size)
    {
        const ssize_t bytesWritten =
            ::write(fd_, data + totalWritten, size - totalWritten);
        if (bytesWritten < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            setError(errnoMessage("UWB write failed"));
            return false;
        }
        if (bytesWritten == 0)
        {
            setError("UWB write returned zero bytes");
            return false;
        }
        totalWritten += static_cast<std::size_t>(bytesWritten);
    }
    return true;
}

bool UWB::parsePosition(const std::string &response, Position &position)
{
    static const std::regex pattern(
        R"(apg\s*:\s*x\s*:\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)\s*[,;]?\s*y\s*:\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)\s*[,;]?\s*z\s*:\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)\s*[,;]?\s*qf\s*:\s*([-+]?\d+))",
        std::regex::icase);

    std::smatch match;
    if (!std::regex_search(response, match, pattern))
    {
        return false;
    }

    try
    {
        Position parsed;
        parsed.x = std::stod(match[1].str());
        parsed.y = std::stod(match[2].str());
        parsed.z = std::stod(match[3].str());
        parsed.qf = std::stoi(match[4].str());

        if (!std::isfinite(parsed.x) ||
            !std::isfinite(parsed.y) ||
            !std::isfinite(parsed.z))
        {
            return false;
        }

        position = parsed;
        return true;
    }
    catch (const std::exception &)
    {
        return false;
    }
}

void UWB::closeUnlocked() noexcept
{
    if (fd_ >= 0)
    {
        ::close(fd_);
    }
    fd_ = -1;
    initialized_ = false;
}

void UWB::setError(std::string message)
{
    lastError_ = std::move(message);
}

void UWB::clearError()
{
    lastError_.clear();
}
