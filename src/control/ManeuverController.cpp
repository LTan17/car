#include "control/ManeuverController.h"

namespace control
{
common::ControlCommand ManeuverController::StopCommand(
    int safeSteeringDeg) const
{
    common::ControlCommand command;
    command.speedCmPerSec = 0.0f;
    command.steeringDeg = safeSteeringDeg;
    return command;
}
} // namespace control
