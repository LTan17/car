#include <iostream>
#include <thread>
#include <mutex>
#include <cstdint>
#include <chrono>
#include <atomic>
#include <memory>
#include <csignal>
#include "Camera.h"
#include "Servo.h"
#include "SH1106.h"
#include "Motor.h"
#include "Lane.h"
#include "Control.h"
#include "Sign.h"
#include <sstream> 
#include <iomanip> 
#include <experimental/filesystem> 

namespace fs = std::experimental::filesystem;

std::mutex mtx_gray;
std::mutex mtx_sign;
std::mutex mtx_cam;
std::mutex mtx_display;

std::atomic<bool> start_flag(true);
std::atomic<bool> stop_flag(false);

std::atomic<float> global_speed(0);
std::atomic<int8_t> global_angle(0);

cv::Mat image, gray, display_raw;

int8_t sign = -1;
bool is_sign_mode = false;

void ServoThread(Servo &_servo)
{
  int8_t local_angle;
  while (start_flag)
  {
    local_angle = global_angle;
    _servo.SetAngle(-local_angle);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  _servo.SetAngle(0);
}

void MotorThread(Motor &_motor)
{
  float local_speed;
  while (start_flag)
  {
    if (stop_flag)
    {
      _motor.SetSpeedCms(0);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      continue;
    }

    local_speed = global_speed;
    std::cout << "speed = " << local_speed << std::endl;
    _motor.SetSpeedCms(local_speed);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  _motor.SetSpeedCms(0);
}

void OLEDThread(SH1106 &_oled)
{
  int8_t local_angle;
  float local_speed;
  while (start_flag)
  {
    local_speed = global_speed;
    local_angle = global_angle;
    _oled.clear();
    _oled.drawString(1, 1, std::to_string(local_speed) + "Cm/s " + std::to_string(local_angle) + "°");
    _oled.display();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}
void CamThread(Camera &_cam)
{
  cv::Mat local_image;
  int image_count = 1; 

  // fs::path parent_dir = fs::current_path().parent_path();
  // fs::path target_dir = parent_dir / "data";

  // if (!fs::exists(target_dir)) {
  //     fs::create_directories(target_dir);
  // }

  while (start_flag)
  {
    _cam.GetFrame(local_image);
    if (!local_image.empty())
    {
      // std::stringstream ss;
      // ss << std::setfill('0') << std::setw(4) << image_count++;
      
      // fs::path file_path = target_dir / (ss.str() + ".jpg");

      // cv::imwrite(file_path.string(), local_image);

      // std::lock_guard<std::mutex> lock(mtx_cam);
      image = local_image;
    }
    else {
      std::cout << "Khong chup duoc anh! \n";
    }
    
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}

void SegmentThread(TensorRTSegmentor &segmentor)
{
  cv::Mat local_image;
  int i = 0;
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  while (start_flag)
  {
    {
      std::lock_guard<std::mutex> lock(mtx_cam);
      if (image.empty())
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        continue;
      }
      local_image = image.clone();
    }
    if (!local_image.empty())
    {
      cv::Mat DUM = cv::imread("/home/car4/Desktop/CAR3/data/0001.jpg");
      cv::Mat mask = segmentor.Infer(DUM);
      {
        std::lock_guard<std::mutex> lock(mtx_gray);
        gray = mask;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}
void SignThread(SignDetector& detector)
{
    cv::Mat local_image;

    int frame_id = 0;
    constexpr int SIGN_INTERVAL = 2;

    std::this_thread::sleep_for(
        std::chrono::milliseconds(50)
    );

    while (start_flag)
    {
        {
            std::lock_guard<std::mutex> lock(mtx_cam);

            if (image.empty())
            {
                local_image.release();
            }
            else
            {
                local_image = image.clone();
            }
        }

        if (local_image.empty())
        {
            std::this_thread::sleep_for(
                std::chrono::milliseconds(10)
            );
            continue;
        }

        if (frame_id % SIGN_INTERVAL == 0)
        {
            std::vector<Detection> results =
                detector.detect(local_image);

            int best_sign_id = -1;
            float max_confidence = 0.50f;
            cv::Rect best_box;

            for (const Detection& det : results)
            {
                if (det.conf > max_confidence)
                {
                    max_confidence = det.conf;
                    best_sign_id = det.class_id;
                    best_box = det.bbox;
                }
            }

            if (best_sign_id != -1)
            {
                const int x = best_box.x;
                const int y = best_box.y;
                const int w = best_box.width;
                const int h = best_box.height;

                const int area = w * h;
                const int center_x = x + w / 2;
                const int center_y = y + h / 2;

                {
                    std::lock_guard<std::mutex> lock(mtx_sign);

                    sign = best_sign_id;

                    std::cout
                        << "--> PHAT HIEN BIEN: "
                        << sign
                        << " --- "
                        << max_confidence
                        << '\n';

                    std::cout
                        << "center_x = " << center_x
                        << " -- center_y = " << center_y
                        << " -- y = " << y
                        << " -- S = " << area
                        << '\n';
                }

                // ============================
                // XỬ LÝ ĐÈN GIAO THÔNG
                // ============================

                if (best_sign_id == 6) 
                {
                    if (max_confidence > 0.70f)
                    {
                        stop_flag = false;

                        std::cout
                            << "====== DEN XANH: XE BAT DAU CHAY ======\n";
                    }
                }
                else if (best_sign_id == 7) 
                {
                    if (max_confidence > 0.70f)
                    {
                        stop_flag = true;

                        std::cout
                            << "====== DEN DO: XE DUNG LAI ======\n";
                    }
                }
                else if (best_sign_id == 8)
                {
                    if (max_confidence > 0.70f)
                    {
                        stop_flag = true;

                        std::cout
                            << "====== DEN VANG: XE DUNG/CHAM LAI ======\n";
                    }
                }

                // ============================
                // KÍCH HOẠT CHẾ ĐỘ THEO BIỂN
                // ============================

                else if (
                    center_x > 160 &&
                    center_y < 60 &&
                    y < 20 &&
                    area > 200
                )
                {
                    std::lock_guard<std::mutex> lock(mtx_sign);

                    is_sign_mode = true;

                    std::cout
                        << "+++++++++++ BAT TRANG THAI CHAY THEO BIEN\n";
                }
            }

            {
                std::lock_guard<std::mutex> lock(mtx_display);
                display_raw = local_image.clone();
            }
        }

        ++frame_id;

        if (frame_id >= 1000000)
        {
            frame_id = 0;
        }

        std::this_thread::sleep_for(
            std::chrono::milliseconds(50)
        );
    }
}

void DisplayAndInputThread(Motor &_motor)
{
  cv::Mat raw_show, mask_show;
  float local_speed = 0;
  int8_t local_angle = 0;
  bool save = true;
  while (start_flag)
  {
    {
      std::lock_guard<std::mutex> lock(mtx_display);
      if (!display_raw.empty())
        raw_show = display_raw;
      if (!gray.empty())
        mask_show = gray;
    }

    if (!raw_show.empty())
      cv::imshow("Raw Camera", raw_show);

    if (!mask_show.empty())
      cv::imshow("Segmentation Mask", mask_show);

    int key = cv::waitKey(1);
    switch (key)
    {
    case (int)'w':
      local_speed = 30;
      std::cout << ("Nhan w\n");
      break;
    case (int)'s':
      local_speed = -30;
      std::cout << ("Nhan s\n");
      break;
    case (int)'a':
      std::cout << ("Nhan a\n");
      local_angle = 50;
      break;
    case (int)'d':
      std::cout << ("Nhan d\n");
      local_angle = -50;
      break;
    case (int)'e':
      local_angle = 0;
      break;
    case (int)'c':
      local_angle = 0;
      local_speed = 0;
      break;
    case (int)'f':
      save = !save;
      break;
    case (int)'t':
      std::cout << "TUNE DONE \n";
      break;
    case (int)'q':
      std::cout << "Thoat chuong trinh..." << std::endl;
      start_flag = false;
      break;
    default:
      break;
    }
    global_speed = local_speed;
    global_angle = local_angle;
  }
  cv::destroyAllWindows();
}

void ControlThread()
{
  int8_t local_angle;
  float local_speed;
  cv::Mat local_gray;

  int8_t local_sign = 0;
  bool Local_Is_Sign_Mode = false;

  int8_t mode_angle;
  float mode_speed;
  while (start_flag)
  {
    {
      std::lock_guard<std::mutex> lock(mtx_sign);
      local_sign = sign;
      Local_Is_Sign_Mode = is_sign_mode;
    }
    if (Local_Is_Sign_Mode == true)
    {
      if (local_sign == 5) // Đỗ  xe
      {
        {
          local_angle = 0;
          local_speed = 40;
          std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        }
        {
          local_angle = -35;
          local_speed = 30;
          std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        }
        {
          local_angle = 55;
          local_speed = 30;
          std::this_thread::sleep_for(std::chrono::milliseconds(1300));
        }

        {
          local_angle = 0;
          local_speed = 0;
          std::this_thread::sleep_for(std::chrono::milliseconds(10000));
        }
      }
      else if (local_sign == 2 || local_sign == 3 || local_sign == 4) // rẽ trái
      {
        {
          local_angle = 0;
          local_speed = 20;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1800));
        {
          local_angle = -45;
          local_speed = 40;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2500));
        {
          local_angle = 0;
          local_speed = 30;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
      }
      {
        sign = -1;
        is_sign_mode = false;
        std::cout << "OUT MODE\n";
      }
    }
    else
    {
      {
        std::lock_guard<std::mutex> lock(mtx_gray);
        local_gray = gray;
      }
      if (local_gray.empty())
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        continue;
      }
      local_angle = Get_Angle(local_gray);
      // global_angle = local_angle;
      local_speed = Get_Speed(local_angle);
      // global_speed = local_speed;
    }

    // std::cout << "angle: " << (int)local_angle << " --- speed: " << (int)local_speed << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}

void signalHandler(int signum) {
    std::cout << "\n[!] Ngat tin hieu (" << signum << "). Dang dung xe an toan...\n";
    start_flag = false;
}

int main()
{
  signal(SIGINT, signalHandler);
  Servo _servo;
  Motor _motor;
  SH1106 _oled;

  _servo.Init();
  _motor.Init();
  _oled.Init();
  _servo.SetPWMFreq(50);

  std::cout << "Loading lane..." << std::endl;
  TensorRTSegmentor lane_detector("../model/twin_v1.1.engine");
  SignDetector sign_detector("../model/sign-yolov5n_v1.1.engine");
  std::cout<<"Load finished!\n";
  Camera _cam;
  _cam.Init();
  std::thread cam_thread(CamThread, std::ref(_cam));
  std::thread servo_thread(ServoThread, std::ref(_servo));
  std::thread motor_thread(MotorThread, std::ref(_motor));
  std::thread oled_thread(OLEDThread, std::ref(_oled));
  std::thread segment_thread(SegmentThread, std::ref(lane_detector));
  std::thread sign_thread(SignThread, std::ref(sign_detector));
  std::thread control_thread(ControlThread);
  std::thread display_thread(DisplayAndInputThread, std::ref(_motor));

  segment_thread.join();
  sign_thread.join();
  servo_thread.join();
  std::cout << "[DEBUG] -> ServoThread da join xong!\n";

  motor_thread.join();
  std::cout << "[DEBUG] -> MotorThread da join xong!\n";

  oled_thread.join();
  std::cout << "[DEBUG] -> OLEDThread da join xong!\n";

  control_thread.join();
  std::cout << "[DEBUG] -> ControlThread da join xong!\n";

  if(cam_thread.joinable()) {
    cam_thread.join();
    std::cout << "[DEBUG] -> CamThread da join xong!\n";
  }

  display_thread.join();
  std::cout << "[DEBUG] -> DisplayThread da join xong!\n";

  std::cout << "[DEBUG] TAT CA DA XONG! Thoat chuong trinh.\n";
  return 0;
  return 0;
}
