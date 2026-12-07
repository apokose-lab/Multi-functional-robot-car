#include "MecanumKinematics.h"

#include <cmath>

namespace MecanumKinematics
{
void inverse(float vx, float vy, float omega, float wheels[NUM_WHEELS])
{
    wheels[0] = vx - vy - omega; // M1: Front-Left
    wheels[1] = vx + vy + omega; // M2: Front-Right
    wheels[2] = vx + vy - omega; // M3: Rear-Left
    wheels[3] = vx - vy + omega; // M4: Rear-Right
}

void normalize(float wheels[NUM_WHEELS], float maxMagnitude)
{
    float maxMag = 0.0f;
    for (int i = 0; i < NUM_WHEELS; ++i)
    {
        const float m = std::fabs(wheels[i]);
        if (m > maxMag) maxMag = m;
    }
    if (maxMag > maxMagnitude)
    {
        const float scale = maxMagnitude / maxMag;
        for (int i = 0; i < NUM_WHEELS; ++i) wheels[i] *= scale;
    }
}
} // namespace MecanumKinematics
