#include "sensor/Encoder.h"
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <linux/gpio.h>
#include <poll.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <unistd.h>
#include <utility>

namespace
{
    void check(int result, const char *operation)
    {
        if (result < 0)
            throw std::runtime_error(std::string(operation) + ": " + std::strerror(errno));
    }
}

Encoder::Encoder(unsigned int gpioA, unsigned int gpioB, bool reverse,
                 std::string chip, unsigned int gpioBase)
    : gpioA_(gpioA), gpioB_(gpioB), gpioBase_(gpioBase),
      reverse_(reverse), chip_(std::move(chip))
{
    if (gpioA == gpioB || gpioA < gpioBase || gpioB < gpioBase)
        throw std::invalid_argument("GPIOs must be distinct and >= gpioBase");
}
Encoder::~Encoder() { close(); }
void Encoder::setError(const std::string &message)
{
    std::lock_guard<std::mutex> lock(errorMutex_);
    error_ = message;
}
std::string Encoder::lastError() const
{
    std::lock_guard<std::mutex> lock(errorMutex_);
    return error_;
}
bool Encoder::initialize()
{
    close();
    setError("");
    int chipFd = -1;
    try
    {
        chipFd = ::open(chip_.c_str(), O_RDONLY | O_CLOEXEC);
        check(chipFd, "Open GPIO chip");
        gpiochip_info info{};
        check(::ioctl(chipFd, GPIO_GET_CHIPINFO_IOCTL, &info), "Get chip info");
        if (gpioA_ - gpioBase_ >= info.lines || gpioB_ - gpioBase_ >= info.lines)
            throw std::runtime_error("GPIO outside selected chip; check chip and gpioBase");
        gpiohandle_request b{};
        b.lineoffsets[0] = gpioB_ - gpioBase_;
        b.flags = GPIOHANDLE_REQUEST_INPUT;
        b.lines = 1;
        std::strcpy(b.consumer_label, "encoder-B");
        check(::ioctl(chipFd, GPIO_GET_LINEHANDLE_IOCTL, &b), "Request encoder B");
        bFd_ = b.fd;
        // ABI v1 is supported by the older Jetson Nano kernel; no libgpiod needed.
        gpioevent_request a{};
        a.lineoffset = gpioA_ - gpioBase_;
        a.handleflags = GPIOHANDLE_REQUEST_INPUT;
        a.eventflags = GPIOEVENT_REQUEST_BOTH_EDGES;
        std::strcpy(a.consumer_label, "encoder-A");
        check(::ioctl(chipFd, GPIO_GET_LINEEVENT_IOCTL, &a), "Request encoder A edges");
        eventFd_ = a.fd;
        const int flags = ::fcntl(eventFd_, F_GETFL);
        check(flags, "Get event flags");
        check(::fcntl(eventFd_, F_SETFL, flags | O_NONBLOCK), "Set event nonblocking");
        ::close(chipFd);
        chipFd = -1;
        reset();
        running_.store(true);
        reader_ = std::thread(&Encoder::readLoop, this);
        return true;
    }
    catch (const std::exception &error)
    {
        if (chipFd >= 0)
            ::close(chipFd);
        close();
        setError(error.what());
        return false;
    }
}
void Encoder::close() noexcept
{
    running_.store(false);
    if (reader_.joinable())
        reader_.join();
    if (eventFd_ >= 0)
        ::close(eventFd_);
    if (bFd_ >= 0)
        ::close(bFd_);
    eventFd_ = bFd_ = -1;
}
void Encoder::readLoop() noexcept
{
    try
    {
        while (running_.load())
        {
            pollfd descriptor{eventFd_, POLLIN, 0};
            const int ready = ::poll(&descriptor, 1, 20);
            if (ready < 0 && errno == EINTR)
                continue;
            check(ready, "Poll encoder");
            if (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL))
                throw std::runtime_error("Encoder event device disconnected");
            if (!(descriptor.revents & POLLIN))
                continue;
            gpioevent_data event{};
            const auto bytes = ::read(eventFd_, &event, sizeof(event));
            if (bytes < 0 && (errno == EINTR || errno == EAGAIN))
                continue;
            check(static_cast<int>(bytes), "Read encoder edge");
            if (bytes != sizeof(event))
                throw std::runtime_error("Incomplete encoder edge event");
            // B is sampled in userspace, not latched at the A edge. Scheduling
            // delays can cause wrong direction or lost counts at high rates.
            gpiohandle_data b{};
            check(::ioctl(bFd_, GPIOHANDLE_GET_LINE_VALUES_IOCTL, &b), "Read encoder B");
            const bool aHigh = event.id == GPIOEVENT_EVENT_RISING_EDGE;
            const int delta = (aHigh != (b.values[0] != 0)) ? 1 : -1;
            count_.fetch_add(reverse_ ? -delta : delta);
        }
    }
    catch (const std::exception &error)
    {
        setError(error.what());
        running_.store(false);
    }
}
