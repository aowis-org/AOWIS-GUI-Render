#pragma once

#include <algorithm>
#include <cmath>

namespace aowis::physics {

// Provisional SHERP contact parameters; these are Jolt coefficients, not
// measurements of real tires. Keep forward traction unchanged.
inline constexpr float VehicleLongitudinalGrip = 2.0f;
inline constexpr float VehicleScrubGrip = 0.8f;
inline constexpr float VehicleSideGrip = 1.8f;

inline double vehicleGripSmoothRamp(double value, double lower, double upper)
{
    const double t = std::clamp((value - lower) / (upper - lower), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

// A skid-steer needs lateral scrub between its front and rear axles to
// turn. The chassis's lateral translation (not yaw or wheel slip) measures
// actual sideways sliding. Use the original lower coefficient to initiate
// a turn, then progressively recover lateral traction if the whole chassis
// starts sliding. Straight driving and parking retain the higher grip.
inline float vehicleLateralGrip(double leftRatio, double rightRatio, double chassisSideMps)
{
    if (!std::isfinite(leftRatio) || !std::isfinite(rightRatio) || !std::isfinite(chassisSideMps))
        return VehicleScrubGrip;

    const double steering = vehicleGripSmoothRamp(std::abs(leftRatio - rightRatio), 0.0, 0.10);
    const double sliding = vehicleGripSmoothRamp(std::abs(chassisSideMps), 0.50, 1.80);
    return static_cast<float>(VehicleSideGrip -
        (VehicleSideGrip - VehicleScrubGrip) * steering * (1.0 - sliding));
}

// Preserve Jolt's default geometric-mean combination with the actual
// contacted surface. A zero-friction surface remains frictionless.
inline float vehicleCombinedGrip(float tireGrip, float surfaceGrip)
{
    if (!std::isfinite(tireGrip) || !std::isfinite(surfaceGrip))
        return 0.0f;
    return std::sqrt(std::max(0.0f, tireGrip) * std::max(0.0f, surfaceGrip));
}

}
