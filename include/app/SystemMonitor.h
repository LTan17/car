#pragma once

#include "common/Types.h"

#include <string>

namespace app
{
class SystemMonitor
{
public:
    common::SystemStats ParseTegrastatsLine(const std::string& line) const;
};
} // namespace app
