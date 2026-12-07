#pragma once
#include <algorithm>

// Median of three samples. Kept free of Arduino headers so the native unit
// tests (pio test -e native) can compile it on the host.
inline float median3(float a, float b, float c)
{
    return std::max(std::min(a, b), std::min(std::max(a, b), c));
}
