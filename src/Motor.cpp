#include "Motor.h"
#include <unistd.h>
#include <fcntl.h>
#include <cstring>
#include <iostream>

Motor::~Motor()
{
    if (_device != -1)
        close(_device);
}

bool Motor::Init()
{
    _device = open(_device_port, O_RDWR | O_NOCTTY);
    if (_device == -1)
    {
        std::cerr << "Không thể mở cổng kết nối: " << _device_port << "\n";
        return false;
    }

    termios tty;
    memset(&tty, 0, sizeof(tty));
    if (tcgetattr(_device, &tty) != 0)
    { 
        std::cerr << "Error getting termios attrs\n";
        return false;
    }
    
    cfmakeraw(&tty);            // Set raw mode để truyền nhận dữ liệu byte thô
    cfsetospeed(&tty, B115200); // Tốc độ Baudrate mặc định của driver [cite: 655, 687]
    cfsetispeed(&tty, B115200);

    // --- CẤU HÌNH TIMEOUT ĐỂ ĐỌC PHẢN HỒI KHÔNG BỊ TRONG TRẠNG THÁI TREO ---
    tty.c_cc[VMIN] = 0;   // Không bắt buộc phải có đủ số lượng kí tự mới trả về hàm read
    tty.c_cc[VTIME] = 1;  // Timeout = 0.1 giây (100ms). Nếu quá thời gian này không có dữ liệu, hàm read() sẽ thoát.

    tcsetattr(_device, TCSANOW, &tty); // Nạp cấu hình mới vào thiết bị
    
    SendInitCommand();
    return true;
}   

void Motor::SendCommand(const char *cmd)
{
    // 1. Gửi lệnh đi (Đã chuẩn hóa xóa dấu cách dư thừa ở cuối lệnh)
    write(_device, cmd, strlen(cmd));
    // std::cout << "[MCU -> Driver]: " << cmd; // bản thân cmd đã có sẵn kỉ tự '\n'
    
    // 2. Đọc phản hồi ngay sau khi gửi dữ liệu
    ReadDriverResponse();
}

void Motor::ReadDriverResponse()
{
    // Chờ một chút ngắn (khoảng 5-10ms) để driver kịp xử lý lệnh và truyền data ngược lại
    usleep(10000); 

    char read_buf[256];
    std::string full_response = "";
    int bytes_read;

    // Đọc liên tục cho đến khi hết dữ liệu trong buffer (hoặc gặp timeout)
    while ((bytes_read = read(_device, read_buf, sizeof(read_buf) - 1)) > 0)
    {
        read_buf[bytes_read] = '\0';
        full_response += read_buf;
    }

    // Nếu có dữ liệu phản hồi thì tiến hành in ra màn hình console
    if (!full_response.empty())
    {
        std::cout << "[Driver -> MCU]: " << full_response;
        if (full_response.back() != '\n') {
            std::cout << "\n";
        }
    }
}

void Motor::SaveAndResetDriver()
{
    SendCommand("N1 $101=1\n"); // Lệnh Lưu và Reset [cite: 713]
    usleep(500000);             // Cho driver 500ms để khởi động lại hoàn toàn trước khi gửi lệnh tiếp theo
}

void Motor::SendInitCommand()
{
    // Lưu ý: Mặc định driver hỗ trợ giao thức dòng lệnh ASCII UART[cite: 649].
    // Ban đầu ta cứ kích hoạt Ack (K1) để xem quá trình khởi tạo có phản hồi "OK" hay lỗi gì không.
    SendCommand("N1 O K1\n");    // Bật phản hồi ACK để kiểm tra lệnh [cite: 727]
    SendCommand("N1 O D1\n");    // Thiết lập phương thức giao tiếp UART Network [cite: 732]
    SendCommand("N1 $008=0\n");   // Tạm thời tắt bảo vệ bảo vệ motor để cài đặt thông số [cite: 687]
    SendCommand("N1 $002=700\n"); // Định cấu hình Encoder độ phân giải 700 xung/vòng [cite: 677]
    
    SetMode(1);                  // Cài đặt mode PI Velocity làm mặc định [cite: 680]
    SaveAndResetDriver();        // Lưu lại thông số vào ROM của driver [cite: 713]

    // --- SAU KHI RESET: Tắt ACK vận hành nếu bạn muốn truyền nhận tốc độ cao không bị nghẽn buffer ---
    // SendCommand("N1 O K0\n");  // Bỏ comment dòng này nếu sau này bạn muốn tắt Ack [cite: 727]
    SendCommand("N1 O U C r\n"); // Unlock motor, Clear lỗi và Reset vị trí hiện tại về số 0 [cite: 737, 738, 740]
}

void Motor::SetMode(uint8_t mode)
{
    if (mode != 1 && mode != 2)
        return;
    // mode = 1 -> M3 (PI Velocity Control) [cite: 730]
    // mode = 2 -> M4 (Smart Position Control) [cite: 730]
    std::string cmd = "N1 O M" + std::to_string(mode + 2) + "\n";
    SendCommand(cmd.c_str());
}

void Motor::AutoTunePid()
{
    SendCommand("N1 O T\n"); // Kích hoạt tính năng Auto-Tuning [cite: 729]
    usleep(5000000);         // Đợi khoảng 5 giây vì motor sẽ chạy thử nghiệm cả chiều thuận và nghịch [cite: 611]
    SetMode(1);              // Đưa về lại mode vận tốc
    SaveAndResetDriver();
}

void Motor::SetSpeedRad(float Rad)
{
    std::string cmd = "N1 v" + std::to_string(Rad) + "\n"; // Lệnh chạy theo vận tốc góc (rad/s) [cite: 715, 719]
    SendCommand(cmd.c_str());
}

void Motor::SetSpeedCms(float Cms)
{
    // Quy đổi từ tốc độ dài Cm/s sang tốc độ góc Rad/s dựa trên đường kính bánh xe D = 6.5cm
    std::string cmd = "N1 v" + std::to_string((Cms * 2.0) / 6.5) + "\n";
    SendCommand(cmd.c_str());                                             
} 

void Motor::SetSpeedPositionRad(float Position, float Rad)
{
    std::string cmd = "N1 p" + std::to_string(Position) + " v" + std::to_string(Rad) + "\n";
    SendCommand(cmd.c_str());
}

void Motor::SetSpeedPositionCms(float PositionCm, float Cms)
{
    std::string cmd = "N1 p" + std::to_string((PositionCm * 2.0) / 6.5) + " v" + std::to_string((Cms * 2.0) / 6.5) + "\n"; 
    SendCommand(cmd.c_str());
}