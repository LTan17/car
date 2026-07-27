#include "app/SystemMonitor.h"

#include <cstdlib>

namespace app
{
common::SystemStats SystemMonitor::ParseTegrastatsLine(
    const std::string& line) const
{
    common::SystemStats stats;

    const auto ramPos = line.find("RAM ");
    if (ramPos != std::string::npos)
    {
        const auto ramEnd = line.find(' ', ramPos + 4);
        stats.ramText = line.substr(ramPos, ramEnd - ramPos);
    }

    const auto gpuPos = line.find("GR3D_FREQ ");
    if (gpuPos != std::string::npos)
    {
        const auto percentPos = line.find('%', gpuPos);
        if (percentPos != std::string::npos)
        {
            const auto numberStart = line.rfind(' ', percentPos);
            if (numberStart != std::string::npos)
            {
                stats.gpuPercent =
                    std::atoi(line.substr(numberStart + 1,
                                          percentPos - numberStart - 1).c_str());
            }
        }
    }

    return stats;
}
} // namespace app
