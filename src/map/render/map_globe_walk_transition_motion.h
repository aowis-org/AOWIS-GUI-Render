#ifndef MAP_GLOBE_WALK_TRANSITION_MOTION_H
#define MAP_GLOBE_WALK_TRANSITION_MOTION_H

#include <algorithm>
#include <cmath>

namespace MapGlobeWalkTransitionMotion
{
// Quintic easing starts/ends at zero velocity and acceleration.
inline double ease(double progress)
{
    const double t = std::clamp(progress, 0.0, 1.0);
    return t * t * t * (10.0 + t * (-15.0 + 6.0 * t));
}

// Travel equal logarithmic distance bands smoothly when descending from
// regional or planetary zooms; remain approximately linear at short range.
inline double remainingFraction(double progress, double distance_m)
{
    if (progress <= 0.0)
        return 1.0;
    if (progress >= 1.0)
        return 0.0;
    const double ratio = std::max(0.0, distance_m) / 30.0;
    const double remaining = 1.0 - ease(progress);
    return ratio < 1e-8 ? remaining
        : std::expm1(remaining * std::log1p(ratio)) / ratio;
}

inline double duration(double distance_m)
{
    return std::clamp(1.35 + 0.2 * std::log2(1.0 + std::max(0.0, distance_m) / 100.0),
        1.35, 3.8);
}
}

#endif
