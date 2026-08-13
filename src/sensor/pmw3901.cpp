#include "sensor/pmw3901.h"

#include <linux/spi/spidev.h>

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>
#include <vector>
#include <cmath>

namespace
{
    constexpr uint8_t REG_PRODUCT_ID = 0x00;
    constexpr uint8_t REG_MOTION = 0x02;
    constexpr uint8_t REG_DELTA_X_L = 0x03;
    constexpr uint8_t REG_DELTA_X_H = 0x04;
    constexpr uint8_t REG_DELTA_Y_L = 0x05;
    constexpr uint8_t REG_DELTA_Y_H = 0x06;
    constexpr uint8_t REG_MOTION_BURST = 0x16;
    constexpr uint8_t REG_POWER_UP_RESET = 0x3A;
    constexpr uint8_t REG_INVERSE_PRODUCT_ID = 0x5F;

    constexpr uint8_t EXPECTED_PRODUCT_ID = 0x49;
    constexpr float VELOCITY_SCALE_K = 1.0f / 500.0f;
    constexpr std::size_t MOTION_BURST_LENGTH = 12U;
    constexpr float PI = 3.14159265358979323846f;
    constexpr float DEFAULT_ANGLE = PI;
    constexpr float OPTICAL_SENSOR_DISTANCE_BEHIND_CENTER_CM = 9.0f;

    struct RegisterValue
    {
        uint8_t reg;
        uint8_t value;
    };

    const RegisterValue PERFORMANCE_OPTIMIZATION_TABLE[] = {
        {0x7F, 0x00}, {0x55, 0x01}, {0x50, 0x07}, {0x7F, 0x0E}, {0x43, 0x10}, {0x47, 0x08}, {0x67, 0xFF}, {0x48, 0xFF}, {0x7F, 0x00}, {0x51, 0x7B}, {0x50, 0x00}, {0x55, 0x00}, {0x7F, 0x0E}, {0x73, 0x00}, {0x70, 0xFF}, {0x71, 0xFF}, {0x7F, 0x00}, {0x61, 0xAD}, {0x51, 0x70}, {0x7F, 0x0E}, {0x70, 0xFF}, {0x71, 0xFF}, {0x7F, 0x00}, {0x61, 0xAD}, {0x7F, 0x03}, {0x40, 0x00}, {0x7F, 0x05}, {0x41, 0xB3}, {0x43, 0xF1}, {0x45, 0x14}, {0x5B, 0x32}, {0x5F, 0x34}, {0x7B, 0x08}, {0x7F, 0x06}, {0x44, 0x1B}, {0x40, 0xBF}, {0x4E, 0x3F}, {0x7F, 0x08}, {0x65, 0x20}, {0x6A, 0x18}, {0x7F, 0x09}, {0x4F, 0xAF}, {0x5F, 0x40}, {0x48, 0x80}, {0x49, 0x80}, {0x57, 0x77}, {0x60, 0x78}, {0x61, 0x78}, {0x62, 0x08}, {0x63, 0x50}, {0x7F, 0x0A}, {0x45, 0x60}, {0x7F, 0x00}, {0x4D, 0x11}, {0x55, 0x80}, {0x74, 0x1F}, {0x75, 0x1F}, {0x4A, 0x78}, {0x4B, 0x78}, {0x44, 0x08}, {0x45, 0x50}, {0x64, 0xFF}, {0x65, 0x1F}, {0x7F, 0x14}, {0x65, 0x67}, {0x66, 0x08}, {0x63, 0x70}, {0x7F, 0x15}, {0x48, 0x48}, {0x7F, 0x07}, {0x41, 0x0D}, {0x43, 0x14}, {0x4B, 0x0E}, {0x45, 0x0F}, {0x44, 0x42}, {0x4C, 0x80}, {0x7F, 0x10}, {0x5B, 0x02}, {0x7F, 0x07}, {0x40, 0x41}, {0x70, 0x00}, {0x32, 0x44}, {0x7F, 0x07}, {0x40, 0x40}, {0x7F, 0x06}, {0x62, 0xF0}, {0x63, 0x00}, {0x7F, 0x0D}, {0x48, 0xC0}, {0x6F, 0xD5}, {0x7F, 0x00}, {0x5B, 0xA0}, {0x4E, 0xA8}, {0x5A, 0x50}, {0x40, 0x80}};

    constexpr std::size_t PERFORMANCE_TABLE_SIZE =
        sizeof(PERFORMANCE_OPTIMIZATION_TABLE) /
        sizeof(PERFORMANCE_OPTIMIZATION_TABLE[0]);

    static_assert(PERFORMANCE_TABLE_SIZE == 95U,
                  "PMW3901 performance table must contain 95 entries");

    std::string hexByte(uint8_t value)
    {
        std::ostringstream stream;
        stream << "0x" << std::uppercase << std::hex
               << std::setw(2) << std::setfill('0')
               << static_cast<unsigned int>(value);
        return stream.str();
    }

    void writeTextFile(const std::string &path, const std::string &value)
    {
        const int fd = ::open(path.c_str(), O_WRONLY);
        if (fd < 0)
        {
            throw std::runtime_error(
                "Không thể mở " + path + ": " + std::strerror(errno));
        }

        const ssize_t written = ::write(fd, value.data(), value.size());
        const int saved_errno = errno;
        ::close(fd);

        if (written != static_cast<ssize_t>(value.size()))
        {
            throw std::runtime_error(
                "Không thể ghi " + path + ": " + std::strerror(saved_errno));
        }
    }

    bool pathExists(const std::string &path)
    {
        return ::access(path.c_str(), F_OK) == 0;
    }

    bool waitForPath(const std::string &path,
                     unsigned int attempts,
                     unsigned int delay_microseconds)
    {
        for (unsigned int i = 0; i < attempts; ++i)
        {
            if (pathExists(path))
            {
                return true;
            }
            std::this_thread::sleep_for(
                std::chrono::microseconds(delay_microseconds));
        }
        return pathExists(path);
    }

    void exportGpioIfNeeded(unsigned int gpio,
                            bool &exported_by_this_instance)
    {
        const std::string gpio_directory =
            "/sys/class/gpio/gpio" + std::to_string(gpio);

        if (pathExists(gpio_directory))
        {
            exported_by_this_instance = false;
            return;
        }

        try
        {
            writeTextFile("/sys/class/gpio/export", std::to_string(gpio));
            exported_by_this_instance = true;
        }
        catch (const std::exception &)
        {
            if (!pathExists(gpio_directory))
            {
                throw;
            }
            exported_by_this_instance = false;
        }

        if (!waitForPath(gpio_directory, 100U, 1000U))
        {
            throw std::runtime_error(
                "GPIO " + std::to_string(gpio) +
                " không xuất hiện trong /sys/class/gpio");
        }
    }

    void configureGpioOutputHigh(unsigned int gpio)
    {
        const std::string gpio_directory =
            "/sys/class/gpio/gpio" + std::to_string(gpio);

        try
        {
            writeTextFile(gpio_directory + "/direction", "high");
        }
        catch (const std::exception &)
        {
            writeTextFile(gpio_directory + "/direction", "out");
            writeTextFile(gpio_directory + "/value", "1");
        }
    }

    void setGpioLevel(unsigned int gpio, bool high)
    {
        const std::string value_path =
            "/sys/class/gpio/gpio" + std::to_string(gpio) + "/value";
        writeTextFile(value_path, high ? "1" : "0");
    }

    void unexportGpioNoThrow(unsigned int gpio)
    {
        try
        {
            writeTextFile("/sys/class/gpio/unexport", std::to_string(gpio));
        }
        catch (...)
        {
        }
    }

    constexpr float degToRad(float degree)
    {
        return degree * PI / 180.0f;
    }
} // namespace

PMW3901::PMW3901(const std::string &spi_device,
                 unsigned int reset_gpio,
                 float height_cm,
                 uint32_t spi_speed_hz,
                 unsigned int init_retries,
                 unsigned int cs_gpio)
    : spi_device_(spi_device),
      reset_gpio_(reset_gpio),
      height_cm_(height_cm),
      spi_speed_hz_(spi_speed_hz),
      init_retries_(init_retries),
      cs_gpio_(cs_gpio),
      spi_fd_(-1),
      initialized_(false),
      reset_gpio_ready_(false),
      reset_gpio_exported_by_this_instance_(false),
      cs_gpio_ready_(false),
      cs_gpio_exported_by_this_instance_(false),
      has_previous_sample_time_(false),
      previous_sample_time_()
{
    if (spi_device_.empty())
    {
        throw std::invalid_argument("Đường dẫn thiết bị SPI không được rỗng");
    }
    if (height_cm_ <= 0.0f)
    {
        throw std::invalid_argument("height_cm phải lớn hơn 0 cm");
    }
    if (spi_speed_hz_ == 0U)
    {
        throw std::invalid_argument("spi_speed_hz phải lớn hơn 0 Hz");
    }
    if (init_retries_ == 0U)
    {
        throw std::invalid_argument("init_retries phải lớn hơn 0");
    }
    if (reset_gpio_ == cs_gpio_)
    {
        throw std::invalid_argument("RST GPIO và CS GPIO không được trùng nhau");
    }
}

PMW3901::~PMW3901() noexcept
{
    initialized_ = false;
    releaseResetGpio();
    releaseCsGpio();
    closeSpi();
}

void PMW3901::initialize()
{
    initialized_ = false;
    has_previous_sample_time_ = false;

    openSpi();
    setupCsGpio();
    setupResetGpio();

    sleepMicroseconds(50000U);

    std::string last_error = "lỗi không xác định";

    for (unsigned int attempt = 1U; attempt <= init_retries_; ++attempt)
    {
        try
        {
            setCsLevel(true);
            initializeSensorOnce();
            initialized_ = true;
            has_previous_sample_time_ = false;
            return;
        }
        catch (const std::exception &error)
        {
            last_error = error.what();
            std::cout << "lỗi: " << last_error << std::endl;
            initialized_ = false;

            try
            {
                if (cs_gpio_ready_)
                {
                    setCsLevel(true);
                }
            }
            catch (...)
            {
            }

            if (attempt < init_retries_)
            {
                sleepMicroseconds(50000U);
            }
        }
    }

    std::ostringstream stream;
    stream << "Khởi tạo PMW3901 thất bại sau " << init_retries_ << " lần thử. Lỗi cuối: " << last_error;
    throw std::runtime_error(stream.str());
}

PMW3901::Velocity PMW3901::readVelocity(float heading_deg, float rate_deg)
{
    if (!initialized_)
    {
        throw std::runtime_error(
            "PMW3901 chưa được khởi tạo; hãy gọi initialize() trước");
    }

    float heading_rad = degToRad(heading_deg);
    float rate_rad = degToRad(rate_deg);

    const auto sample_time = std::chrono::steady_clock::now();

    uint8_t buffer[MOTION_BURST_LENGTH] = {};
    readRegisters(REG_MOTION_BURST, buffer, MOTION_BURST_LENGTH);

    Velocity result;

    result.motion_detected = (buffer[0] & 0x80U) != 0U;
    result.surface_quality = buffer[6];

    if (!has_previous_sample_time_)
    {
        previous_sample_time_ = sample_time;
        has_previous_sample_time_ = true;
        return result;
    }

    result.delta_time_s = std::chrono::duration<double>(sample_time - previous_sample_time_).count();

    previous_sample_time_ = sample_time;

    if (result.delta_time_s <= 0.0)
    {
        return result;
    }

    result.rejected_as_false_motion =
        (buffer[6] < 0x19U) &&
        (buffer[10] == 0x1FU);

    if (!result.motion_detected || result.rejected_as_false_motion)
    {
        return result;
    }

    const int16_t raw_x = static_cast<int16_t>((static_cast<uint16_t>(buffer[3]) << 8U) | static_cast<uint16_t>(buffer[2]));

    const int16_t raw_y = static_cast<int16_t>((static_cast<uint16_t>(buffer[5]) << 8U) | static_cast<uint16_t>(buffer[4]));

    result.delta_x = static_cast<int16_t>(raw_x);
    result.delta_y = static_cast<int16_t>(raw_y);

    const float scale_factor = VELOCITY_SCALE_K * height_cm_ / static_cast<float>(result.delta_time_s);

    /*
     * Vận tốc trong hệ tọa độ robot.
     */
    const float cos_default = std::cos(DEFAULT_ANGLE);
    const float sin_default = std::sin(DEFAULT_ANGLE);

    const float vx_raw = static_cast<float>(result.delta_x) * scale_factor;
    const float vy_raw = static_cast<float>(result.delta_y) * scale_factor;

    std::cout << "(x_raw, y_raw) = (" << static_cast<int>(raw_x) << ", " << static_cast<int>(raw_y) << ")";
    // std::cout << "(v_xraw, v_yraw) = (" << vx_raw << ", " << vy_raw << ")" << std::endl;

    const float vx_robot = vx_raw * cos_default - vy_raw * sin_default;
    const float vy_robot = vx_raw * sin_default + vy_raw * cos_default;

    /*
     * Ma trận xoay:
     *
     * [vx_world]   [ cos(theta)  -sin(theta) ] [vx_robot]
     * [vy_world] = [ sin(theta)   cos(theta) ] [vy_robot]
     *
     * heading_rad có đơn vị radian.
     */
    const float cos_heading = std::cos(heading_rad);
    const float sin_heading = std::sin(heading_rad);

    const float centerCorrectionCmS = OPTICAL_SENSOR_DISTANCE_BEHIND_CENTER_CM * rate_rad;
    const float vx_center_robot = -vx_robot - centerCorrectionCmS;
    const float vy_center_robot = vy_robot;

    result.vx_cm_s = vx_center_robot; // * cos_heading - vy_center_robot * sin_heading;
    result.vy_cm_s = vx_center_robot; // * sin_heading + vy_center_robot * cos_heading;

    // std::cout << "v_robot = (" << vx_robot << ", " << vy_robot << "), t = " << result.delta_time_s;
    //           << "v_center = (" << vx_center_robot << ", " << vy_center_robot << "), "
    //           << "correction: " << centerCorrectionCmS << ", heading: " << heading_deg << std::endl;

    // distance_x_ += result.vx_cm_s * static_cast<float>(result.delta_time_s);
    // distance_y_ += result.vy_cm_s * static_cast<float>(result.delta_time_s);

    return result;
}

void PMW3901::readDistance(float *dis_x, float *dis_y)
{
    // *dis_x = distance_x_;
    // *dis_y = distance_y_;
    return;
}

void PMW3901::reset()
{
    if (!reset_gpio_ready_)
    {
        throw std::runtime_error(
            "GPIO RST chưa sẵn sàng; hãy gọi initialize() trước");
    }

    if (cs_gpio_ready_)
    {
        setCsLevel(true);
    }

    setResetLevel(true);
    sleepMicroseconds(1000U);
    setResetLevel(false);
    sleepMicroseconds(1000U);
    setResetLevel(true);
    sleepMicroseconds(5000U);

    has_previous_sample_time_ = false;
}

bool PMW3901::isInitialized() const noexcept
{
    return initialized_;
}

void PMW3901::openSpi()
{
    if (spi_fd_ >= 0)
    {
        return;
    }

    spi_fd_ = ::open(spi_device_.c_str(), O_RDWR);
    if (spi_fd_ < 0)
    {
        throw std::runtime_error(
            errnoMessage("Không thể mở thiết bị SPI " + spi_device_));
    }

    try
    {
        configureSpi();
    }
    catch (...)
    {
        closeSpi();
        throw;
    }
}

void PMW3901::closeSpi() noexcept
{
    if (spi_fd_ >= 0)
    {
        ::close(spi_fd_);
        spi_fd_ = -1;
    }
}

void PMW3901::configureSpi()
{
    uint8_t mode = static_cast<uint8_t>(SPI_MODE_0);
    uint8_t bits_per_word = 8U;
    uint32_t speed_hz = spi_speed_hz_;

    if (::ioctl(spi_fd_, SPI_IOC_WR_MODE, &mode) < 0)
    {
        throw std::runtime_error(
            errnoMessage("Không thể đặt SPI mode 3 + SPI_NO_CS"));
    }
    if (::ioctl(spi_fd_, SPI_IOC_WR_BITS_PER_WORD, &bits_per_word) < 0)
    {
        throw std::runtime_error(
            errnoMessage("Không thể đặt SPI 8 bit/word"));
    }
    if (::ioctl(spi_fd_, SPI_IOC_WR_MAX_SPEED_HZ, &speed_hz) < 0)
    {
        throw std::runtime_error(errnoMessage("Không thể đặt tốc độ SPI"));
    }
}

void PMW3901::setupResetGpio()
{
    if (reset_gpio_ready_)
    {
        return;
    }

    exportGpioIfNeeded(reset_gpio_, reset_gpio_exported_by_this_instance_);

    try
    {
        configureGpioOutputHigh(reset_gpio_);
    }
    catch (...)
    {
        if (reset_gpio_exported_by_this_instance_)
        {
            unexportGpioNoThrow(reset_gpio_);
            reset_gpio_exported_by_this_instance_ = false;
        }
        throw;
    }

    reset_gpio_ready_ = true;
}

void PMW3901::releaseResetGpio() noexcept
{
    if (reset_gpio_ready_)
    {
        try
        {
            setResetLevel(true);
        }
        catch (...)
        {
        }
    }

    reset_gpio_ready_ = false;

    if (reset_gpio_exported_by_this_instance_)
    {
        unexportGpioNoThrow(reset_gpio_);
    }
    reset_gpio_exported_by_this_instance_ = false;
}

void PMW3901::setResetLevel(bool high)
{
    if (!reset_gpio_ready_)
    {
        throw std::runtime_error("GPIO RST chưa được cấu hình");
    }
    setGpioLevel(reset_gpio_, high);
}

void PMW3901::setupCsGpio()
{
    if (cs_gpio_ready_)
    {
        return;
    }

    exportGpioIfNeeded(cs_gpio_, cs_gpio_exported_by_this_instance_);

    try
    {
        // CS active-low, nên trạng thái nghỉ phải là HIGH.
        configureGpioOutputHigh(cs_gpio_);
    }
    catch (...)
    {
        if (cs_gpio_exported_by_this_instance_)
        {
            unexportGpioNoThrow(cs_gpio_);
            cs_gpio_exported_by_this_instance_ = false;
        }
        throw;
    }

    cs_gpio_ready_ = true;
}

void PMW3901::releaseCsGpio() noexcept
{
    if (cs_gpio_ready_)
    {
        try
        {
            setCsLevel(true);
        }
        catch (...)
        {
        }
    }

    cs_gpio_ready_ = false;

    if (cs_gpio_exported_by_this_instance_)
    {
        unexportGpioNoThrow(cs_gpio_);
    }
    cs_gpio_exported_by_this_instance_ = false;
}

void PMW3901::setCsLevel(bool high)
{
    if (!cs_gpio_ready_)
    {
        throw std::runtime_error("GPIO CS chưa được cấu hình");
    }
    setGpioLevel(cs_gpio_, high);
}

void PMW3901::writeRegister(uint8_t reg, uint8_t value)
{
    if (spi_fd_ < 0)
    {
        throw std::runtime_error("Thiết bị SPI chưa được mở");
    }
    if (!cs_gpio_ready_)
    {
        throw std::runtime_error("GPIO CS chưa được cấu hình");
    }

    uint8_t tx[2] = {
        static_cast<uint8_t>(reg | 0x80U),
        value};

    spi_ioc_transfer transfer = {};
    transfer.tx_buf = reinterpret_cast<unsigned long>(tx);
    transfer.len = sizeof(tx);
    transfer.speed_hz = spi_speed_hz_;
    transfer.bits_per_word = 8U;

    setCsLevel(false);

    try
    {
        const int transferred =
            ::ioctl(spi_fd_, SPI_IOC_MESSAGE(1), &transfer);

        if (transferred < 0)
        {
            throw std::runtime_error(
                errnoMessage("Ghi thanh ghi " + hexByte(reg) + " thất bại"));
        }
        if (transferred != static_cast<int>(sizeof(tx)))
        {
            throw std::runtime_error(
                "Ghi thanh ghi " + hexByte(reg) +
                " thiếu dữ liệu: " + std::to_string(transferred) + "/2 byte");
        }
    }
    catch (...)
    {
        try
        {
            setCsLevel(true);
        }
        catch (...)
        {
        }
        throw;
    }

    setCsLevel(true);
    sleepMicroseconds(45U);
}

void PMW3901::readRegisters(uint8_t reg,
                            uint8_t *data,
                            std::size_t length)
{
    if (spi_fd_ < 0)
    {
        throw std::runtime_error("Thiết bị SPI chưa được mở");
    }
    if (!cs_gpio_ready_)
    {
        throw std::runtime_error("GPIO CS chưa được cấu hình");
    }
    if (data == nullptr)
    {
        throw std::invalid_argument("Con trỏ nhận dữ liệu SPI bằng nullptr");
    }
    if (length == 0U)
    {
        throw std::invalid_argument("Số byte cần đọc phải lớn hơn 0");
    }

    const uint8_t address = static_cast<uint8_t>(reg & 0x7FU);
    std::vector<uint8_t> dummy_tx(length, 0x00U);

    spi_ioc_transfer address_transfer = {};
    address_transfer.tx_buf = reinterpret_cast<unsigned long>(&address);
    address_transfer.len = 1U;
    address_transfer.speed_hz = spi_speed_hz_;
    address_transfer.bits_per_word = 8U;

    spi_ioc_transfer data_transfer = {};
    data_transfer.tx_buf = reinterpret_cast<unsigned long>(dummy_tx.data());
    data_transfer.rx_buf = reinterpret_cast<unsigned long>(data);
    data_transfer.len = static_cast<uint32_t>(length);
    data_transfer.speed_hz = spi_speed_hz_;
    data_transfer.bits_per_word = 8U;

    // Không dùng SPI_IOC_MESSAGE(2):
    // giữ CS LOW bằng GPIO qua hai MESSAGE(1) riêng biệt.
    setCsLevel(false);

    try
    {
        const int address_bytes =
            ::ioctl(spi_fd_, SPI_IOC_MESSAGE(1), &address_transfer);

        if (address_bytes < 0)
        {
            throw std::runtime_error(
                errnoMessage("Gửi địa chỉ thanh ghi " + hexByte(reg) + " thất bại"));
        }
        if (address_bytes != 1)
        {
            throw std::runtime_error(
                "Gửi địa chỉ thanh ghi " + hexByte(reg) +
                " thiếu dữ liệu: " + std::to_string(address_bytes) + "/1 byte");
        }

        // Thời gian từ byte địa chỉ đọc đến dữ liệu, đơn vị microsecond.
        sleepMicroseconds(35U);

        const int data_bytes =
            ::ioctl(spi_fd_, SPI_IOC_MESSAGE(1), &data_transfer);

        if (data_bytes < 0)
        {
            throw std::runtime_error(
                errnoMessage("Đọc dữ liệu thanh ghi " + hexByte(reg) + " thất bại"));
        }
        if (data_bytes != static_cast<int>(length))
        {
            throw std::runtime_error(
                "Đọc thanh ghi " + hexByte(reg) +
                " thiếu dữ liệu: " + std::to_string(data_bytes) + "/" +
                std::to_string(length) + " byte");
        }
    }
    catch (...)
    {
        try
        {
            setCsLevel(true);
        }
        catch (...)
        {
        }
        throw;
    }

    setCsLevel(true);
    sleepMicroseconds(20U);
}

uint8_t PMW3901::readRegister(uint8_t reg)
{
    uint8_t value = 0U;
    readRegisters(reg, &value, 1U);
    return value;
}

void PMW3901::initializeSensorOnce()
{
    reset();

    writeRegister(REG_POWER_UP_RESET, 0x5AU);
    sleepMicroseconds(100U);

    const uint8_t product_id = readRegister(REG_PRODUCT_ID);
    (void)readRegister(REG_INVERSE_PRODUCT_ID);

    if (product_id != EXPECTED_PRODUCT_ID)
    {
        throw std::runtime_error(
            "Sai Product ID: đọc được " + hexByte(product_id) +
            ", mong đợi " + hexByte(EXPECTED_PRODUCT_ID));
    }

    clearMotionRegisters();
    applyPerformanceOptimization();
}

void PMW3901::clearMotionRegisters()
{
    (void)readRegister(REG_MOTION);
    (void)readRegister(REG_DELTA_X_L);
    (void)readRegister(REG_DELTA_X_H);
    (void)readRegister(REG_DELTA_Y_L);
    (void)readRegister(REG_DELTA_Y_H);
    sleepMicroseconds(1000U);
}

void PMW3901::applyPerformanceOptimization()
{
    uint8_t buffer = 0U;

    for (std::size_t i = 0U; i < 4U; ++i)
    {
        writeRegister(PERFORMANCE_OPTIMIZATION_TABLE[i].reg,
                      PERFORMANCE_OPTIMIZATION_TABLE[i].value);
    }

    bool register_47_verified = false;
    for (unsigned int retry = 0U; retry < 3U; ++retry)
    {
        writeRegister(PERFORMANCE_OPTIMIZATION_TABLE[4].reg,
                      PERFORMANCE_OPTIMIZATION_TABLE[4].value);
        buffer = readRegister(PERFORMANCE_OPTIMIZATION_TABLE[5].reg);

        if (buffer == PERFORMANCE_OPTIMIZATION_TABLE[5].value)
        {
            register_47_verified = true;
            break;
        }
    }

    if (!register_47_verified)
    {
        throw std::runtime_error(
            "Thanh ghi 0x47 không bằng 0x08 sau 3 lần đọc; giá trị cuối là " +
            hexByte(buffer));
    }

    buffer = readRegister(PERFORMANCE_OPTIMIZATION_TABLE[6].reg);
    writeRegister(PERFORMANCE_OPTIMIZATION_TABLE[7].reg,
                  (buffer & 0x80U) != 0U ? 0x04U : 0x02U);

    for (std::size_t i = 8U; i < 13U; ++i)
    {
        writeRegister(PERFORMANCE_OPTIMIZATION_TABLE[i].reg,
                      PERFORMANCE_OPTIMIZATION_TABLE[i].value);
    }

    buffer = readRegister(PERFORMANCE_OPTIMIZATION_TABLE[13].reg);
    if (buffer == PERFORMANCE_OPTIMIZATION_TABLE[13].value)
    {
        uint8_t c1 = readRegister(PERFORMANCE_OPTIMIZATION_TABLE[14].reg);
        uint8_t c2 = readRegister(PERFORMANCE_OPTIMIZATION_TABLE[15].reg);

        if (c1 <= 28U)
        {
            c1 = static_cast<uint8_t>(c1 + 14U);
        }
        else
        {
            c1 = static_cast<uint8_t>(c1 + 11U);
        }

        if (c1 > 0x3FU)
        {
            c1 = 0x3FU;
        }

        c2 = static_cast<uint8_t>(
            (static_cast<unsigned int>(c2) * 45U) / 100U);

        for (std::size_t i = 16U; i < 22U; ++i)
        {
            uint8_t value = PERFORMANCE_OPTIMIZATION_TABLE[i].value;

            if (i == 20U)
            {
                value = c1;
            }
            else if (i == 21U)
            {
                value = c2;
            }

            writeRegister(PERFORMANCE_OPTIMIZATION_TABLE[i].reg, value);
        }
    }

    for (std::size_t i = 22U; i < 81U; ++i)
    {
        writeRegister(PERFORMANCE_OPTIMIZATION_TABLE[i].reg,
                      PERFORMANCE_OPTIMIZATION_TABLE[i].value);
    }

    sleepMicroseconds(1000U);

    for (std::size_t i = 81U; i < PERFORMANCE_TABLE_SIZE; ++i)
    {
        writeRegister(PERFORMANCE_OPTIMIZATION_TABLE[i].reg,
                      PERFORMANCE_OPTIMIZATION_TABLE[i].value);
    }
}

void PMW3901::sleepMicroseconds(unsigned int microseconds)
{
    std::this_thread::sleep_for(std::chrono::microseconds(microseconds));
}

std::string PMW3901::errnoMessage(const std::string &operation)
{
    return operation + ": " + std::strerror(errno);
}
