#include "control/VehicleController.h"

#include <chrono>
#include <cmath>

namespace control
{
namespace
{
LaneController::Config MakeLaneConfig()
{
    LaneController::Config config;
    config.expectedWidth = 640;
    config.expectedHeight = 384;
    config.cruiseSpeedCms = 7.0f;
    config.lostLaneSpeedCms = 3.5f;
    config.maxSteeringDeg = 50;
    config.steeringDivisor = 1.1f;
    config.angleEmaAlpha = 0.30f;
    config.centerEmaAlpha = 0.55f;
    config.maxAngleStepDeg = 7.0f;
    config.lostFramesBeforeStop = 3;
    config.makeDebugImage = true;
    return config;
}
} // namespace

VehicleController::VehicleController(const common::Config& config)
    : config_(config),
      laneController_(MakeLaneConfig())
{
}

bool VehicleController::Tick(const common::LaneResult& lane,
                             const common::SignResult& sign,
                             const common::BNO055Result&,
                             bool emergencyStop,
                             common::ControlCommand& command,
                             cv::Mat* laneDebugImage)
{
    common::ControlCommand next = lastCommand_;
    next.timestamp = std::chrono::steady_clock::now();

    if (emergencyStop)
    {
        behavior_ = common::BehaviorState::Stop;
        next.speedCmPerSec = config_.safeSpeedCms;
        next.steeringDeg = config_.safeSteeringDeg;
    }
    else
    {
        const bool newSign =
            !haveSignVersion_ ||
            common::IsNewer(sign.version, lastSignVersion_);

        if (newSign)
        {
            lastSignVersion_ = sign.version;
            haveSignVersion_ = true;

            if (IsValidSign(sign))
            {
                if (IsTrafficStopSign(sign.bestClassId))
                {
                    trafficStopped_ = true;
                    behavior_ = common::BehaviorState::Stop;
                }
                else if (IsTrafficGoSign(sign.bestClassId))
                {
                    trafficStopped_ = false;
                    behavior_ = common::BehaviorState::LaneFollowing;
                }
            }
        }

        if (trafficStopped_)
        {
            next = maneuverController_.StopCommand(config_.safeSteeringDeg);
        }
        else
        {
            const bool newLane =
                !haveLaneVersion_ ||
                common::IsNewer(lane.version, lastLaneVersion_);

            if (!newLane)
            {
                return false;
            }

            lastLaneVersion_ = lane.version;
            haveLaneVersion_ = true;

            behavior_ = common::BehaviorState::LaneFollowing;

            const LaneController::Result laneCommand =
                laneController_.Process(lane.mask);

            if (laneDebugImage != nullptr && !laneCommand.debugImage.empty())
            {
                *laneDebugImage = laneCommand.debugImage;
            }

            next.speedCmPerSec =
                laneCommand.stop ? config_.safeSpeedCms : laneCommand.speedCms;
            next.steeringDeg = laneCommand.angleDeg;
        }
    }

    if (!CommandChanged(next))
    {
        return false;
    }

    command = next;
    lastCommand_ = next;
    haveLastCommand_ = true;
    return true;
}

common::BehaviorState VehicleController::behavior() const noexcept
{
    return behavior_;
}

bool VehicleController::IsValidSign(const common::SignResult& sign) const
{
    return sign.bestClassId >= 0 && sign.bestConfidence >= 0.70f;
}

bool VehicleController::IsTrafficStopSign(int classId) const
{
    return classId == 7 || classId == 8;
}

bool VehicleController::IsTrafficGoSign(int classId) const
{
    return classId == 6;
}

bool VehicleController::CommandChanged(
    const common::ControlCommand& next) const
{
    if (!haveLastCommand_)
    {
        return true;
    }

    return std::fabs(lastCommand_.speedCmPerSec - next.speedCmPerSec) > 0.001f ||
           lastCommand_.steeringDeg != next.steeringDeg;
}
} // namespace control
