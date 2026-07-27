#pragma once

#include "common/Types.h"

#include <array>
#include <atomic>
#include <condition_variable>
#include <mutex>

namespace common
{
enum class FrameOwner
{
    Free,
    Camera,
    Lane,
    Sign
};

struct FrameSlot
{
    Frame frame;
    FrameOwner owner{FrameOwner::Free};
};

struct FramePoolChannel
{
    std::mutex mutex;
    std::condition_variable frameCv;
    std::array<FrameSlot, 4> slots;
    std::uint32_t nextFrameId{0};
};

struct LaneChannel
{
    std::mutex mutex;
    LaneResult latest;
    std::uint32_t version{0};
};

struct SignChannel
{
    std::mutex mutex;
    SignResult latest;
    std::uint32_t version{0};
};

struct SensorChannel
{
    std::mutex mutex;
    BNO055Result latest;
    std::uint32_t version{0};
};

struct CommandChannel
{
    std::mutex mutex;
    std::condition_variable commandCv;
    ControlCommand latest;
    std::uint32_t version{0};
};

enum class BehaviorState
{
    LaneFollowing,
    ApproachTurn,
    ExecuteTurn,
    RecoverLane,
    Stop
};

struct ControlStatus
{
    std::uint32_t version{0};
    SteadyTime timestamp{};
    BehaviorState behavior{BehaviorState::LaneFollowing};
    bool emergencyStop{false};
};

struct ControlStatusChannel
{
    std::mutex mutex;
    ControlStatus latest;
    std::uint32_t version{0};
};

struct MonitorChannel
{
    std::mutex mutex;
    SystemStats latest;
    std::uint32_t version{0};
};

struct DisplayChannel
{
    std::mutex mutex;
    cv::Mat raw;
    cv::Mat laneDebug;
    cv::Mat signDebug;
};

struct SharedChannels
{
    std::atomic<bool> running{false};
    std::atomic<bool> emergencyStop{false};
    std::atomic<bool> stopRequested{false};

    FramePoolChannel frames;
    LaneChannel lane;
    SignChannel sign;
    SensorChannel sensor;
    CommandChannel command;
    ControlStatusChannel controlStatus;
    MonitorChannel monitor;
    DisplayChannel display;

    std::mutex i2cMutex;
};
} // namespace common
