#pragma once

#include "common/Config.h"
#include "common/SharedChannels.h"
#include "control/VehicleController.h"
#include "hardware/Camera.h"
#include "hardware/Motor.h"
#include "hardware/SH1106.h"
#include "hardware/Servo.h"
#include "perception/LanePerception.h"
#include "perception/SignPerception.h"
#include "sensor/BNO055.h"

#include <memory>
#include <thread>
#include <vector>

namespace app
{
    class App
    {
    public:
        explicit App(common::Config config = {});
        ~App();

        bool Init();
        bool Start();
        void RequestStop();
        void Wait();

    private:
        struct ThreadEntry
        {
            const char *name{nullptr};
            std::thread thread;
        };

        void SafeStopHardware();
        void PublishFinalStop();
        bool StartThread(void (App::*fn)(), const char *name);

        void CameraThread();
        void LaneThread();
        void SignThread();
        void SensorThread();
        void ControlThread();
        void ActuatorThread();
        void UIThread();
        void SystemMonitorThread();
        void DisplayThread();

        int ReserveCameraSlot();
        int ReserveNewestFreeSlot(std::uint32_t lastFrameId, bool haveLastFrame,
                                  common::FrameOwner owner);
        void ReleaseSlot(int slotIndex, common::FrameOwner expectedOwner);

        common::Config config_;
        common::SharedChannels channels_;

        std::unique_ptr<Camera> camera_;
        std::unique_ptr<Motor> motor_;
        std::unique_ptr<Servo> servo_;
        std::unique_ptr<SH1106> oled_;
        std::unique_ptr<BNO055> bno055_;
        std::unique_ptr<TensorRTSegmentor> lane_;
        std::unique_ptr<SignDetector> sign_;
        std::unique_ptr<control::VehicleController> vehicleController_;

        bool oledEnabled_{false};
        bool systemMonitorEnabled_{false};
        bool displayEnabled_{false};
        bool started_{false};

        std::vector<ThreadEntry> threads_;
    };
} // namespace app
