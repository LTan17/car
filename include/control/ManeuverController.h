#pragma once

#include "common/Types.h"

namespace control
{
class ManeuverController
{
public:
    common::ControlCommand StopCommand(int safeSteeringDeg) const;
};
} // namespace control
