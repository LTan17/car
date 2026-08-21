#pragma once

#include <chrono>
#include <cstddef>
#include <mutex>
#include <string>

class UWB
{
public:
    struct Position
    {
        double x{0.0};
        double y{0.0};
        double z{0.0};
        int qf{0};
    };

    explicit UWB(std::string device = "/dev/ttyUSB0");
    ~UWB();

    UWB(const UWB &) = delete;
    UWB &operator=(const UWB &) = delete;
    UWB(UWB &&) = delete;
    UWB &operator=(UWB &&) = delete;

    // Opens the serial port as 115200 8N1 without flow control and sends
    // "\r\r" to enter the UWB shell.
    bool initialize();
    void close() noexcept;

    [[nodiscard]] bool isInitialized() const noexcept;
    [[nodiscard]] std::string lastError() const;

    // Sends "apg\r", then waits for:
    //   apg: x:<value> y:<value> z:<value> qf:<value>
    bool getPosition(
        Position &position,
        std::chrono::milliseconds timeout = std::chrono::milliseconds(500));

    bool getPosition(
        double &x,
        double &y,
        double &z,
        int &qf,
        std::chrono::milliseconds timeout = std::chrono::milliseconds(500));

private:
    bool configurePort();
    bool writeAll(const char *data, std::size_t size);
    static bool parsePosition(const std::string &response, Position &position);
    void closeUnlocked() noexcept;
    void setError(std::string message);
    void clearError();

    std::string device_;
    int fd_{-1};
    bool initialized_{false};

    mutable std::mutex mutex_;
    std::string lastError_;
};
