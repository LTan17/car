#include "position/SlipCompensationMap.h"

#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>

namespace
{
constexpr SlipCompensation kSlipTable[] =
{
    {10.0f, 30.0f, 0.981f, 0.043f},
    {20.0f, 30.0f, 0.996f, 0.021f},

    {10.0f, 40.0f, 0.947f, 0.055f},
    {20.0f, 40.0f, 0.973f, 0.016f},
    {30.0f, 40.0f, 0.985f, -0.008f},
};
} // namespace

SlipCompensation SlipCompensationMap::Lookup(
    float velocityCmS,
    float steeringDeg) const
{
    const float steeringMagnitudeDeg = std::fabs(steeringDeg);

    std::size_t bestIndex = 0;
    float bestDistance = std::numeric_limits<float>::max();

    for (std::size_t i = 0; i < std::size(kSlipTable); ++i)
    {
        const float velocityError =
            velocityCmS - kSlipTable[i].velocityCmS;

        const float steeringError =
            steeringMagnitudeDeg - kSlipTable[i].steeringDeg;

        const float distance =
            velocityError * velocityError +
            steeringError * steeringError;

        if (distance < bestDistance)
        {
            bestDistance = distance;
            bestIndex = i;
        }
    }

    // Kiểm tra sai lệch so với mốc gần nhất
    const float velocityError =
        std::fabs(velocityCmS - kSlipTable[bestIndex].velocityCmS);

    const float steeringError =
        std::fabs(steeringMagnitudeDeg - kSlipTable[bestIndex].steeringDeg);

    // Nếu lệch từ 10 trở lên thì không bù slip
    if (velocityError >= 10.0f || steeringError >= 10.0f)
    {
        SlipCompensation result = kSlipTable[bestIndex];
        result.a = 1.0f;
        result.b = 0.0f;
        return result;
    }

    SlipCompensation result = kSlipTable[bestIndex];

    if (steeringDeg < 0.0f)
    {
        result.b = -result.b;
    }

    return result;
}