#pragma once

#include "common/Config.h"
#include "common/SharedChannels.h"
#include "control/LaneController.h"
#include "control/ManeuverController.h"

#include <cstdint>
#include <opencv2/opencv.hpp>

namespace control
{
class VehicleController
{
public:
    explicit VehicleController(const common::Config& config);

    bool Tick(std::uint32_t laneVersion,
              const common::LaneResult& lane,
              std::uint32_t signVersion,
              const common::SignResult& sign,
              const common::BNO055Result& sensor,
              bool emergencyStop,
              common::ControlCommand& command,
              cv::Mat* laneDebugImage = nullptr);

    common::BehaviorState behavior() const noexcept;

private:
    bool IsValidSign(const common::SignResult& sign) const;
    bool IsTrafficStopSign(int classId) const;
    bool IsTrafficGoSign(int classId) const;
    bool CommandChanged(const common::ControlCommand& next) const;

    common::Config config_;
    LaneController laneController_;
    ManeuverController maneuverController_;
    common::BehaviorState behavior_{common::BehaviorState::LaneFollowing};

    std::uint32_t lastLaneVersion_{0};
    std::uint32_t lastSignVersion_{0};
    bool haveLaneVersion_{false};
    bool haveSignVersion_{false};
    bool trafficStopped_{false};
    bool haveLastCommand_{false};
    common::ControlCommand lastCommand_;
};
} // namespace control
