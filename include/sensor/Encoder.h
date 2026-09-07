#pragma once
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

// x2: both edges of A; A leading B is positive. GPIO numbers are relative to
// gpioBase on chip. Jetson Nano main controller: /dev/gpiochip0, base 0.
// Call initialize/close from one owner thread; count/reset/lastError are thread safe.
// Initialize with the shaft stationary. Position starts at zero on initialize.
class Encoder
{
public:
    Encoder(unsigned int gpioA, unsigned int gpioB, bool reverse = false,
            std::string chip = "/dev/gpiochip0", unsigned int gpioBase = 0);
    ~Encoder();
    Encoder(const Encoder &) = delete;
    Encoder &operator=(const Encoder &) = delete;
    bool initialize();
    void close() noexcept;
    bool isRunning() const noexcept { return running_.load(); }
    std::int64_t count() const noexcept { return count_.load(); }
    void reset() noexcept { count_.store(0); }
    std::string lastError() const;
private:
    void readLoop() noexcept;
    void setError(const std::string &message);
    unsigned int gpioA_, gpioB_, gpioBase_;
    bool reverse_;
    std::string chip_;
    int eventFd_{-1}, bFd_{-1};
    std::atomic<bool> running_{false};
    std::atomic<std::int64_t> count_{0};
    std::thread reader_;
    mutable std::mutex errorMutex_;
    std::string error_;
};
