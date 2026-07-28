#include "app/App.h"

#include "app/SystemMonitor.h"
#include "app/UI.h"
#include "common/Logger.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <opencv2/highgui.hpp>
#include <sstream>
#include <thread>
#include <utility>

namespace app
{
    namespace
    {
        using Clock = std::chrono::steady_clock;

        std::chrono::milliseconds PeriodFromHz(int hz)
        {
            if (hz <= 0)
            {
                return std::chrono::milliseconds(20);
            }
            return std::chrono::milliseconds(1000 / hz);
        }

        std::string ExceptionMessage(const std::exception &ex)
        {
            return ex.what() == nullptr ? std::string("unknown exception") : ex.what();
        }

        bool BestDetection(const std::vector<Detection> &detections,
                           int &classId,
                           float &confidence,
                           cv::Rect &box)
        {
            classId = -1;
            confidence = 0.0f;
            box = {};

            for (const Detection &detection : detections)
            {
                if (detection.conf > confidence)
                {
                    confidence = detection.conf;
                    classId = detection.class_id;
                    box = detection.bbox;
                }
            }

            return classId >= 0;
        }
    } // namespace

    App::App(common::Config config)
        : config_(std::move(config))
    {
    }

    App::~App()
    {
        RequestStop();
        Wait();
    }

    bool App::Init()
    {
        common::Logger::SetLevel(common::LogLevel::Info);
        common::Logger::Info("App", "init", "starting dependency checks");

        motor_ = std::make_unique<Motor>();
        if (!motor_->Init())
        {
            common::Logger::Fatal("Motor", "init", "failed to initialize UART motor");
            SafeStopHardware();
            return false;
        }

        servo_ = std::make_unique<Servo>();
        if (!servo_->Init())
        {
            common::Logger::Fatal("Servo", "init", "failed to initialize PCA9685 servo");
            SafeStopHardware();
            return false;
        }
        servo_->SetPWMFreq(50);

        if (config_.enableOled)
        {
            oled_ = std::make_unique<SH1106>();
            oledEnabled_ = oled_->Init();
            if (!oledEnabled_)
            {
                common::Logger::Error("UI", "init", "OLED init failed; UI disabled");
                oled_.reset();
            }
        }

        // bno055_ = std::make_unique<BNO055>();
        // if (!bno055_->initialize())
        // {
        //     common::Logger::Fatal("BNO055", "init", bno055_->lastError());
        //     SafeStopHardware();
        //     return false;
        // }

        camera_ = std::make_unique<Camera>(config_.cameraPipeline);
        if (!camera_->Init())
        {
            common::Logger::Fatal("Camera", "init", "camera pipeline open failed");
            SafeStopHardware();
            return false;
        }

        cv::Mat testFrame;
        camera_->GetFrame(testFrame);
        if (testFrame.empty())
        {
            common::Logger::Fatal("Camera", "test_frame", "camera returned empty frame");
            SafeStopHardware();
            return false;
        }

        try
        {
            common::Logger::Info("Lane", "load_engine", config_.laneEnginePath);
            lane_ = std::make_unique<TensorRTSegmentor>(config_.laneEnginePath);

            common::Logger::Info("Sign", "load_engine", config_.signEnginePath);
            sign_ = std::make_unique<SignDetector>(config_.signEnginePath);
        }
        catch (const std::exception &ex)
        {
            common::Logger::Fatal("TensorRT", "load_engine", ExceptionMessage(ex));
            SafeStopHardware();
            return false;
        }

        vehicleController_ =
            std::make_unique<control::VehicleController>(config_);

        systemMonitorEnabled_ = config_.enableSystemMonitor;
        displayEnabled_ = config_.enableDisplayThread;

        common::Logger::Info("App", "init", "all required dependencies ready");
        return true;
    }

    bool App::Start()
    {
        if (started_)
        {
            return true;
        }

        channels_.running = true;
        channels_.stopRequested = false;
        channels_.emergencyStop = false;

        try
        {
            if (systemMonitorEnabled_)
            {
                StartThread(&App::SystemMonitorThread, "SystemMonitorThread");
            }
            if (oledEnabled_)
            {
                StartThread(&App::UIThread, "UIThread");
            }
            StartThread(&App::SensorThread, "SensorThread");
            StartThread(&App::CameraThread, "CameraThread");
            StartThread(&App::LaneThread, "LaneThread");
            StartThread(&App::SignThread, "SignThread");
            StartThread(&App::ActuatorThread, "ActuatorThread");
            StartThread(&App::ControlThread, "ControlThread");
            if (displayEnabled_)
            {
                StartThread(&App::DisplayThread, "DisplayThread");
            }
        }
        catch (const std::exception &ex)
        {
            common::Logger::Fatal("App", "start_thread", ExceptionMessage(ex));
            RequestStop();
            Wait();
            return false;
        }

        started_ = true;
        return true;
    }

    void App::RequestStop()
    {
        const bool alreadyStopping = channels_.stopRequested.exchange(true);
        channels_.emergencyStop = true;
        if (!alreadyStopping)
        {
            PublishFinalStop();
            channels_.frames.frameCv.notify_all();
            channels_.command.commandCv.notify_all();
            common::Logger::Info("App", "shutdown", "stop requested");
        }
    }

    void App::Wait()
    {
        const char *joinOrder[] = {
            "DisplayThread",
            "ActuatorThread",
            "ControlThread",
            "LaneThread",
            "SignThread",
            "CameraThread",
            "SensorThread",
            "UIThread",
            "SystemMonitorThread",
        };

        for (const char *name : joinOrder)
        {
            for (ThreadEntry &entry : threads_)
            {
                if (entry.name != nullptr &&
                    std::strcmp(entry.name, name) == 0 &&
                    entry.thread.joinable())
                {
                    entry.thread.join();
                }
            }
        }

        for (ThreadEntry &entry : threads_)
        {
            if (entry.thread.joinable())
            {
                entry.thread.join();
            }
        }

        threads_.clear();
        channels_.running = false;
        started_ = false;
    }

    void App::SafeStopHardware()
    {
        try
        {
            if (motor_)
            {
                motor_->SetSpeedCms(config_.safeSpeedCms);
            }
            if (servo_)
            {
                servo_->SetAngle(config_.safeSteeringDeg);
            }
        }
        catch (...)
        {
        }
    }

    void App::PublishFinalStop()
    {
        {
            std::lock_guard<std::mutex> lock(channels_.command.mutex);
            ++channels_.command.version;
            channels_.command.latest.version = channels_.command.version;
            channels_.command.latest.timestamp = Clock::now();
            channels_.command.latest.speedCmPerSec = config_.safeSpeedCms;
            channels_.command.latest.steeringDeg = config_.safeSteeringDeg;
        }
        channels_.command.commandCv.notify_all();
    }

    bool App::StartThread(void (App::*fn)(), const char *name)
    {
        ThreadEntry entry;
        entry.name = name;
        entry.thread = std::thread([this, fn, name]()
                                   {
        try
        {
            (this->*fn)();
        }
        catch (const std::exception& ex)
        {
            common::Logger::Fatal(name, "exception", ExceptionMessage(ex));
            RequestStop();
        }
        catch (...)
        {
            common::Logger::Fatal(name, "exception", "unknown exception");
            RequestStop();
        } });
        threads_.push_back(std::move(entry));
        return true;
    }

    int App::ReserveCameraSlot()
    {
        std::lock_guard<std::mutex> lock(channels_.frames.mutex);

        int best = -1;
        for (int i = 0; i < static_cast<int>(channels_.frames.slots.size()); ++i)
        {
            const auto &slot = channels_.frames.slots[i];
            if (slot.owner != common::FrameOwner::Free)
            {
                continue;
            }

            if (!slot.frame.valid)
            {
                best = i;
                break;
            }

            if (best < 0 ||
                common::IsNewer(channels_.frames.slots[best].frame.frameId,
                                slot.frame.frameId))
            {
                best = i;
            }
        }

        if (best >= 0)
        {
            channels_.frames.slots[best].owner = common::FrameOwner::Camera;
        }
        return best;
    }

    int App::ReserveNewestFreeSlot(std::uint32_t lastFrameId,
                                   bool haveLastFrame,
                                   common::FrameOwner owner)
    {
        std::lock_guard<std::mutex> lock(channels_.frames.mutex);

        int best = -1;
        for (int i = 0; i < static_cast<int>(channels_.frames.slots.size()); ++i)
        {
            const auto &slot = channels_.frames.slots[i];
            if (slot.owner != common::FrameOwner::Free || !slot.frame.valid)
            {
                continue;
            }
            if (haveLastFrame &&
                !common::IsNewer(slot.frame.frameId, lastFrameId))
            {
                continue;
            }

            if (best < 0 ||
                common::IsNewer(slot.frame.frameId,
                                channels_.frames.slots[best].frame.frameId))
            {
                best = i;
            }
        }

        if (best >= 0)
        {
            channels_.frames.slots[best].owner = owner;
        }
        return best;
    }

    void App::ReleaseSlot(int slotIndex, common::FrameOwner expectedOwner)
    {
        if (slotIndex < 0)
        {
            return;
        }

        std::lock_guard<std::mutex> lock(channels_.frames.mutex);
        auto &slot = channels_.frames.slots[slotIndex];
        if (slot.owner == expectedOwner)
        {
            slot.owner = common::FrameOwner::Free;
        }
    }

    void App::CameraThread()
    {
        const auto period = PeriodFromHz(config_.cameraHz);
        auto nextTick = Clock::now();
        int consecutiveFailures = 0;

        while (!channels_.stopRequested)
        {
            nextTick += period;

            const int slotIndex = ReserveCameraSlot();
            if (slotIndex < 0)
            {
                common::Logger::Warn("Camera", "reserve_slot", "no free frame slot");
                std::this_thread::sleep_until(nextTick);
                continue;
            }

            auto &slot = channels_.frames.slots[slotIndex];
            camera_->GetFrame(slot.frame.image);

            {
                std::lock_guard<std::mutex> lock(channels_.frames.mutex);
                if (slot.frame.image.empty())
                {
                    ++consecutiveFailures;
                    slot.owner = common::FrameOwner::Free;
                    common::Logger::Warn("Camera", "read_frame", "empty frame");
                }
                else
                {
                    consecutiveFailures = 0;
                    slot.frame.valid = true;
                    slot.frame.frameId = channels_.frames.nextFrameId++;
                    slot.frame.timestamp = Clock::now();
                    slot.owner = common::FrameOwner::Free;

                    if (displayEnabled_)
                    {
                        std::lock_guard<std::mutex> displayLock(channels_.display.mutex);
                        slot.frame.image.copyTo(channels_.display.raw);
                    }
                }
            }

            channels_.frames.frameCv.notify_all();

            if (consecutiveFailures >= config_.cameraMaxConsecutiveFailures)
            {
                common::Logger::Fatal("Camera", "read_frame", "too many consecutive failures");
                RequestStop();
                return;
            }

            std::this_thread::sleep_until(nextTick);
        }
    }

    void App::LaneThread()
    {
        std::uint32_t lastFrameId = 0;
        bool haveLastFrame = false;

        while (!channels_.stopRequested)
        {
            const int slotIndex = ReserveNewestFreeSlot(
                lastFrameId,
                haveLastFrame,
                common::FrameOwner::Lane);

            if (slotIndex < 0)
            {
                std::unique_lock<std::mutex> lock(channels_.frames.mutex);
                channels_.frames.frameCv.wait_for(
                    lock,
                    config_.laneIdleSleep,
                    [this]()
                    { return channels_.stopRequested.load(); });
                continue;
            }

            const auto &frame = channels_.frames.slots[slotIndex].frame;
            const std::uint32_t frameId = frame.frameId;
            cv::Mat mask = lane_->Infer(frame.image);

            {
                std::lock_guard<std::mutex> lock(channels_.lane.mutex);
                ++channels_.lane.version;
                channels_.lane.latest.version = channels_.lane.version;
                channels_.lane.latest.frameId = frameId;
                channels_.lane.latest.timestamp = Clock::now();
                channels_.lane.latest.valid = !mask.empty();
                channels_.lane.latest.mask = std::move(mask);
            }

            lastFrameId = frameId;
            haveLastFrame = true;
            ReleaseSlot(slotIndex, common::FrameOwner::Lane);
        }
    }

    void App::SignThread()
    {
        std::uint32_t lastFrameId = 0;
        bool haveLastFrame = false;

        while (!channels_.stopRequested)
        {
            const int slotIndex = ReserveNewestFreeSlot(
                lastFrameId,
                haveLastFrame,
                common::FrameOwner::Sign);

            if (slotIndex < 0)
            {
                std::this_thread::sleep_for(config_.signIdleSleep);
                continue;
            }

            const auto &frame = channels_.frames.slots[slotIndex].frame;
            const std::uint32_t frameId = frame.frameId;
            cv::Mat annotated;
            cv::Mat *annotatedPtr = displayEnabled_ ? &annotated : nullptr;
            std::vector<Detection> detections =
                sign_->detect(frame.image, annotatedPtr);

            int bestClassId = -1;
            float bestConfidence = 0.0f;
            cv::Rect bestBox;
            BestDetection(detections, bestClassId, bestConfidence, bestBox);

            {
                std::lock_guard<std::mutex> lock(channels_.sign.mutex);
                ++channels_.sign.version;
                channels_.sign.latest.version = channels_.sign.version;
                channels_.sign.latest.frameId = frameId;
                channels_.sign.latest.timestamp = Clock::now();
                channels_.sign.latest.detections = std::move(detections);
                channels_.sign.latest.bestClassId = bestClassId;
                channels_.sign.latest.bestConfidence = bestConfidence;
                channels_.sign.latest.bestBox = bestBox;
            }

            if (displayEnabled_ && !annotated.empty())
            {
                std::lock_guard<std::mutex> lock(channels_.display.mutex);
                channels_.display.signDebug = std::move(annotated);
            }

            lastFrameId = frameId;
            haveLastFrame = true;
            ReleaseSlot(slotIndex, common::FrameOwner::Sign);

            std::this_thread::sleep_for(config_.signPostInferSleep);
        }
    }

    void App::SensorThread()
    {
        const auto period = PeriodFromHz(config_.sensorHz);
        auto nextTick = Clock::now();

        while (!channels_.stopRequested)
        {
            // nextTick += period;

            // BNO055::Data data;
            // bool ok = false;
            // {
            //     std::lock_guard<std::mutex> i2cLock(channels_.i2cMutex);
            //     ok = bno055_->read(data);
            // }

            // if (!ok)
            // {
            //     common::Logger::Fatal("BNO055", "read", bno055_->lastError());
            //     RequestStop();
            //     return;
            // }

            // {
            //     std::lock_guard<std::mutex> lock(channels_.sensor.mutex);
            //     ++channels_.sensor.version;
            //     channels_.sensor.latest.version = channels_.sensor.version;
            //     channels_.sensor.latest.timestamp = Clock::now();
            //     channels_.sensor.latest.valid = true;
            //     channels_.sensor.latest.yawDeg = data.eulerDeg.x;
            //     channels_.sensor.latest.rollDeg = data.eulerDeg.y;
            //     channels_.sensor.latest.pitchDeg = data.eulerDeg.z;
            // }

            std::this_thread::sleep_until(nextTick);
        }
    }

    void App::ControlThread()
    {
        const auto period = PeriodFromHz(config_.controlHz);
        auto nextTick = Clock::now();

        while (!channels_.stopRequested)
        {
            nextTick += period;

            common::LaneResult lane;
            common::SignResult sign;
            common::BNO055Result sensor;

            {
                std::lock_guard<std::mutex> lock(channels_.lane.mutex);
                lane = channels_.lane.latest;
            }
            {
                std::lock_guard<std::mutex> lock(channels_.sign.mutex);
                sign = channels_.sign.latest;
            }
            {
                std::lock_guard<std::mutex> lock(channels_.sensor.mutex);
                sensor = channels_.sensor.latest;
            }

            common::ControlCommand command;
            cv::Mat laneDebug;
            if (vehicleController_->Tick(
                    lane,
                    sign,
                    sensor,
                    channels_.emergencyStop.load(),
                    command,
                    displayEnabled_ ? &laneDebug : nullptr))
            {
                if (displayEnabled_ && !laneDebug.empty())
                {
                    std::lock_guard<std::mutex> lock(channels_.display.mutex);
                    channels_.display.laneDebug = std::move(laneDebug);
                }

                {
                    std::lock_guard<std::mutex> lock(channels_.command.mutex);
                    ++channels_.command.version;
                    command.version = channels_.command.version;
                    command.timestamp = Clock::now();
                    channels_.command.latest = command;
                }
                channels_.command.commandCv.notify_all();
            }

            {
                std::lock_guard<std::mutex> lock(channels_.controlStatus.mutex);
                ++channels_.controlStatus.version;
                channels_.controlStatus.latest.version =
                    channels_.controlStatus.version;
                channels_.controlStatus.latest.timestamp = Clock::now();
                channels_.controlStatus.latest.behavior =
                    vehicleController_->behavior();
                channels_.controlStatus.latest.emergencyStop =
                    channels_.emergencyStop.load();
            }

            std::this_thread::sleep_until(nextTick);
        }
    }

    void App::ActuatorThread()
    {
        std::uint32_t lastVersion = 0;
        bool haveVersion = false;

        while (true)
        {
            common::ControlCommand command;
            bool hasNewCommand = false;

            {
                std::unique_lock<std::mutex> lock(channels_.command.mutex);
                channels_.command.commandCv.wait(
                    lock,
                    [this, lastVersion, haveVersion]()
                    {
                        return channels_.stopRequested.load() ||
                               (!haveVersion && channels_.command.version != 0) ||
                               common::IsNewer(channels_.command.version,
                                               lastVersion);
                    });

                hasNewCommand =
                    (!haveVersion && channels_.command.version != 0) ||
                    common::IsNewer(channels_.command.version, lastVersion);

                if (hasNewCommand)
                {
                    command = channels_.command.latest;
                    lastVersion = command.version;
                    haveVersion = true;
                }
            }

            if (hasNewCommand)
            {
                motor_->SetSpeedCms(command.speedCmPerSec);
                {
                    std::lock_guard<std::mutex> i2cLock(channels_.i2cMutex);
                    servo_->SetAngle(static_cast<int16_t>(command.steeringDeg));
                }
            }

            if (channels_.stopRequested && !hasNewCommand)
            {
                break;
            }
        }
    }

    void App::UIThread()
    {
        const auto period = PeriodFromHz(config_.uiHz);
        auto nextTick = Clock::now();

        while (!channels_.stopRequested)
        {
            nextTick += period;

            common::ControlCommand command;
            common::ControlStatus status;
            common::SystemStats stats;

            {
                std::lock_guard<std::mutex> lock(channels_.command.mutex);
                command = channels_.command.latest;
            }
            {
                std::lock_guard<std::mutex> lock(channels_.controlStatus.mutex);
                status = channels_.controlStatus.latest;
            }
            {
                std::lock_guard<std::mutex> lock(channels_.monitor.mutex);
                stats = channels_.monitor.latest;
            }

            {
                std::lock_guard<std::mutex> i2cLock(channels_.i2cMutex);
                UI ui;
                ui.Render(*oled_, command, status, stats);
            }

            std::this_thread::sleep_until(nextTick);
        }
    }

    void App::SystemMonitorThread()
    {
        FILE *pipe = popen("tegrastats --interval 5000", "r");
        if (pipe == nullptr)
        {
            common::Logger::Error("SystemMonitor", "popen", "failed to start tegrastats");
            return;
        }

        char buffer[512];
        SystemMonitor monitor;
        while (!channels_.stopRequested && std::fgets(buffer, sizeof(buffer), pipe) != nullptr)
        {
            common::SystemStats stats = monitor.ParseTegrastatsLine(buffer);
            stats.timestamp = Clock::now();

            {
                std::lock_guard<std::mutex> lock(channels_.monitor.mutex);
                ++channels_.monitor.version;
                stats.version = channels_.monitor.version;
                channels_.monitor.latest = stats;
            }
        }

        pclose(pipe);
    }

    void App::DisplayThread()
    {
        while (!channels_.stopRequested)
        {
            cv::Mat raw;
            cv::Mat laneDebug;
            cv::Mat signDebug;
            {
                std::lock_guard<std::mutex> lock(channels_.display.mutex);
                if (!channels_.display.raw.empty())
                {
                    raw = channels_.display.raw.clone();
                }
                if (!channels_.display.laneDebug.empty())
                {
                    laneDebug = channels_.display.laneDebug.clone();
                }
                if (!channels_.display.signDebug.empty())
                {
                    signDebug = channels_.display.signDebug.clone();
                }
            }

            if (!raw.empty())
            {
                cv::imshow("Raw Camera", raw);
            }
            if (!laneDebug.empty())
            {
                cv::imshow("Lane Debug", laneDebug);
            }
            if (!signDebug.empty())
            {
                cv::imshow("Sign Debug", signDebug);
            }

            const int key = cv::waitKey(1);
            if (key == static_cast<int>('q'))
            {
                RequestStop();
                break;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        cv::destroyAllWindows();
    }
} // namespace app
