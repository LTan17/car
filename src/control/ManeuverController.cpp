#include "control/ManeuverController.h"

#include <chrono>

namespace control
{
common::ControlCommand ManeuverController::StopCommand(
    int safeSteeringDeg) const
{
    common::ControlCommand command;
    command.speedCmPerSec = 0.0f;
    command.steeringDeg = safeSteeringDeg;
    command.timestamp = std::chrono::steady_clock::now();
    return command;
}
} // namespace control
