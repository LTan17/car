#ifndef PMW3901_H_
#define PMW3901_H_

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>

/**
 * Driver C++ cho cảm biến optical-flow PMW3901 trên Jetson Nano.
 *
 * Pinout mặc định:
 *   - SPI: /dev/spidev0.0
 *   - MOSI: J41 pin 19
 *   - MISO: J41 pin 21
 *   - SCK : J41 pin 23
 *   - CS  : J41 pin 24, điều khiển bằng GPIO sysfs 19
 *   - RST : J41 pin 22, GPIO sysfs 13
 *
 * SPI:
 *   - Mode 3
 *   - 2 MHz
 *   - 8 bit/word
 *   - SPI_NO_CS: SPI controller không tự điều khiển CS.
 *
 * Lý do dùng CS bằng GPIO:
 * Trên Jetson Nano/L4T R32.x đang dùng, SPI_IOC_MESSAGE(2) với hai transfer
 * liên tiếp đã được kiểm tra thực tế và có hiện tượng CS không nhả HIGH.
 * Driver này giữ nguyên chân vật lý CS0 (pin 24), nhưng tự điều khiển pin đó
 * bằng GPIO để có thể:
 *
 *   CS LOW
 *   -> gửi địa chỉ bằng SPI_IOC_MESSAGE(1)
 *   -> chờ 35 us
 *   -> đọc dữ liệu bằng SPI_IOC_MESSAGE(1)
 *   -> CS HIGH
 *
 * GPIO được điều khiển qua /sys/class/gpio.
 */
class PMW3901
{
public:
    struct Velocity
    {
        float vx_cm_s = 0.0f;
        float vy_cm_s = 0.0f;

        bool motion_detected = false;
        bool rejected_as_false_motion = false;
        int16_t delta_x = 0;
        int16_t delta_y = 0;
        uint8_t surface_quality = 0;
        double delta_time_s = 0.0;
    };

    /**
     * @param spi_device      Đường dẫn thiết bị spidev.
     * @param reset_gpio      GPIO sysfs của RST. Mặc định 13 = J41 pin 22.
     * @param height_cm       Khoảng cách cảm biến đến mặt đất, đơn vị cm.
     * @param spi_speed_hz    Tần số SPI, đơn vị Hz.
     * @param init_retries    Số lần thử toàn bộ chuỗi khởi tạo.
     * @param cs_gpio         GPIO sysfs của CS. Mặc định 19 = J41 pin 24 / PC3.
     *
     * Tham số cs_gpio được đặt cuối để các lời gọi constructor cũ với 5 tham số
     * vẫn giữ nguyên cách hoạt động.
     */
    explicit PMW3901(const std::string &spi_device = "/dev/spidev0.0",
                     unsigned int reset_gpio = 13U,
                     float height_cm = 14.4f,
                     uint32_t spi_speed_hz = 2000000U,
                     unsigned int init_retries = 3U,
                     unsigned int cs_gpio = 19U);

    ~PMW3901() noexcept;

    PMW3901(const PMW3901 &) = delete;
    PMW3901 &operator=(const PMW3901 &) = delete;
    PMW3901(PMW3901 &&) = delete;
    PMW3901 &operator=(PMW3901 &&) = delete;

    void initialize();
    Velocity readVelocity(float heading_rad, float rate_deg);
    void readDistance(float *dis_x, float *dis_y);
    void reset();
    bool isInitialized() const noexcept;

private:
    void openSpi();
    void closeSpi() noexcept;
    void configureSpi();

    void setupResetGpio();
    void releaseResetGpio() noexcept;
    void setResetLevel(bool high);

    void setupCsGpio();
    void releaseCsGpio() noexcept;
    void setCsLevel(bool high);

    void writeRegister(uint8_t reg, uint8_t value);
    void readRegisters(uint8_t reg, uint8_t *data, std::size_t length);
    uint8_t readRegister(uint8_t reg);

    void initializeSensorOnce();
    void applyPerformanceOptimization();
    void clearMotionRegisters();

    static void sleepMicroseconds(unsigned int microseconds);
    static std::string errnoMessage(const std::string &operation);

    std::string spi_device_;
    unsigned int reset_gpio_;
    float height_cm_;
    float distance_x_ = 0.0f, distance_y_ = 0.0f;
    uint32_t spi_speed_hz_;
    unsigned int init_retries_;
    unsigned int cs_gpio_;

    int spi_fd_;
    bool initialized_;

    bool reset_gpio_ready_;
    bool reset_gpio_exported_by_this_instance_;

    bool cs_gpio_ready_;
    bool cs_gpio_exported_by_this_instance_;

    bool has_previous_sample_time_;
    std::chrono::steady_clock::time_point previous_sample_time_;
};

#endif // PMW3901_H_
