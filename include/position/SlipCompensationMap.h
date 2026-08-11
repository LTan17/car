#pragma once

struct SlipCompensation
{
    float velocityCmS{0.0f};
    float steeringDeg{0.0f};
    float a{1.0f};
    float b{0.0f};
};

class SlipCompensationMap
{
public:
    SlipCompensation Lookup(float velocityCmS, float steeringDeg) const;
};
