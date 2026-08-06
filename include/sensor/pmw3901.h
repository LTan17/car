#ifndef PMW3901_H_
#define PMW3901_H_

#include <chrono>
#include <cstdint>
#include <string>

/**
 * Driver C++ cho cảm biến optical-flow PMW3901 trên Jetson Nano.
 *
 * Cấu hình mặc định theo phần cứng đã thống nhất:
 *   - SPI: /dev/spidev0.0
 *   - SPI mode 3, 2 MHz, 8 bit/word
 *   - CS phần cứng
 *   - RST: chân vật lý 22 của J41, tương ứng sysfs GPIO 13
 *   - Độ cao cảm biến: 15 cm
 *   - Vận tốc đầu ra: cm/s
 *
 * GPIO được điều khiển qua /sys/class/gpio, phù hợp với L4T R32.x.
 * Chương trình cần quyền truy cập /dev/spidev0.0 và /sys/class/gpio.
 */
class PMW3901
{
public:
    struct Velocity
    {
        float vx_cm_s = 0.0f;
        float vy_cm_s = 0.0f;

        // Các trường dưới đây phục vụ kiểm tra và ghi log.
        bool motion_detected = false;
        bool rejected_as_false_motion = false;
        int16_t delta_x = 0;
        int16_t delta_y = 0;
        uint8_t surface_quality = 0;
        double delta_time_s = 0.0;
    };

    /**
     * @param spi_device      Đường dẫn thiết bị spidev.
     * @param reset_gpio      Số GPIO theo sysfs; chân vật lý J41 pin  là GPIO 13.
     * @param height_cm       Khoảng cách từ cảm biến đến mặt đất, đơn vị cm.
     * @param spi_speed_hz    Tần số SPI, đơn vị Hz.
     * @param init_retries    Số lần thử toàn bộ chuỗi khởi tạo.
     */
    explicit PMW3901(const std::string &spi_device = "/dev/spidev0.0",
                     unsigned int reset_gpio = 13,
                     float height_cm = 15.0f,
                     uint32_t spi_speed_hz = 2000000U,
                     unsigned int init_retries = 3U);

    ~PMW3901() noexcept;

    PMW3901(const PMW3901 &) = delete;
    PMW3901 &operator=(const PMW3901 &) = delete;
    PMW3901(PMW3901 &&) = delete;
    PMW3901 &operator=(PMW3901 &&) = delete;

    /**
     * Mở SPI, chuẩn bị GPIO RST và chạy chuỗi khởi tạo PMW3901.
     * Ném std::runtime_error nếu thất bại sau init_retries lần.
     */
    void initialize();

    /**
     * Đọc một mẫu motion burst và tính vận tốc theo cm/s.
     *
     * Trục cảm biến được xem là trùng với trục đầu ra, tức góc lệch 0 độ:
     *   vx_cm_s lấy từ delta X;
     *   vy_cm_s lấy từ delta Y.
     *
     * Lần gọi đầu tiên sau initialize() trả vận tốc 0 vì chưa có delta_time.
     * Ném std::runtime_error nếu SPI lỗi hoặc class chưa được khởi tạo.
     */
    Velocity readVelocity();

    /**
     * Tạo xung reset bằng chân RST: HIGH 1 ms, LOW 1 ms, HIGH 5 ms.
     */
    void reset();

    bool isInitialized() const noexcept;

private:
    void openSpi();
    void closeSpi() noexcept;
    void configureSpi();

    void setupResetGpio();
    void releaseResetGpio() noexcept;
    void setResetLevel(bool high);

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
    uint32_t spi_speed_hz_;
    unsigned int init_retries_;

    int spi_fd_;
    bool initialized_;
    bool gpio_ready_;
    bool gpio_exported_by_this_instance_;

    bool has_previous_sample_time_;
    std::chrono::steady_clock::time_point previous_sample_time_;
};

#endif // PMW3901_H_