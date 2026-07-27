#pragma once

#include "common/SharedChannels.h"
#include "hardware/SH1106.h"

namespace app
{
class UI
{
public:
    void Render(SH1106& oled,
                const common::ControlCommand& command,
                const common::ControlStatus& status,
                const common::SystemStats& stats);

private:
    static const char* BehaviorName(common::BehaviorState state);
};
} // namespace app
