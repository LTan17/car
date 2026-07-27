#include "app/UI.h"

#include <string>

namespace app
{
void UI::Render(SH1106& oled,
                const common::ControlCommand& command,
                const common::ControlStatus& status,
                const common::SystemStats& stats)
{
    oled.clear();
    oled.drawString(1, 1, "SPD " + std::to_string(command.speedCmPerSec));
    oled.drawString(1, 13, "ANG " + std::to_string(command.steeringDeg));
    oled.drawString(1, 25, BehaviorName(status.behavior));
    if (!stats.ramText.empty())
    {
        oled.drawString(1, 37, stats.ramText);
    }
    oled.display();
}

const char* UI::BehaviorName(common::BehaviorState state)
{
    switch (state)
    {
    case common::BehaviorState::LaneFollowing: return "LaneFollowing";
    case common::BehaviorState::ApproachTurn: return "ApproachTurn";
    case common::BehaviorState::ExecuteTurn: return "ExecuteTurn";
    case common::BehaviorState::RecoverLane: return "RecoverLane";
    case common::BehaviorState::Stop: return "Stop";
    }
    return "Unknown";
}
} // namespace app
