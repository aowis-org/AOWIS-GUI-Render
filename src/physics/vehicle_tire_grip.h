#pragma once

#include <algorithm>
#include <cmath>

namespace aowis::physics {

// Provisional SHERP contact parameters; these are Jolt coefficients, not
// measurements of real tires. Keep forward traction unchanged.
inline constexpr float VehicleLongitudinalGrip = 2.0f;
inline constexpr float VehicleScrubGrip = 0.8f; // nominal upper limit
inline constexpr float VehicleMinScrubGrip = 0.20f;
inline constexpr float VehicleSideGrip = 1.8f;

// Approximate the ratio of lateral scrub moment to longitudinal traction
// moment. With equal axle loads it scales as:
// sqrt(lateral tire coefficient / longitudinal tire coefficient)
//     * wheelbase / track width
// (the actual surface coefficient cancels in Jolt's geometric mean).
// A long/narrow wheel layout therefore needs more compliant scrub than
// the short/wide SHERP. Keep a margin for the turning moment and retain
// the previous 0.8 coefficient for compact layouts.
inline float vehicleScrubGripForGeometry(double trackWidthM, double wheelbaseM)
{
    if (!std::isfinite(trackWidthM) || !std::isfinite(wheelbaseM) ||
        trackWidthM <= 0.01 || wheelbaseM <= 0.01)
        return VehicleScrubGrip;

    constexpr double targetMomentRatio = 0.60;
    const double ratio = targetMomentRatio * trackWidthM / wheelbaseM;
    return static_cast<float>(std::clamp(VehicleLongitudinalGrip * ratio * ratio,
        double(VehicleMinScrubGrip), double(VehicleScrubGrip)));
}

inline double vehicleGripSmoothRamp(double value, double lower, double upper)
{
    const double t = std::clamp((value - lower) / (upper - lower), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

// A skid-steer needs lateral scrub between its front and rear axles to
// turn. The chassis's lateral translation (not yaw or wheel slip) measures
// actual sideways sliding. Use the original lower coefficient to initiate
// a turn, then progressively recover lateral traction if the whole chassis
// starts sliding or rotating excessively. Straight driving and parking
// retain the higher grip. This increases contact resistance to an ongoing
// spin instead of making steering more aggressive as speed falls.
inline float vehicleLateralGrip(double leftRatio, double rightRatio, double chassisSideMps,
                                double chassisYawRadPerSec, float scrubGrip)
{
    const float scrub = std::isfinite(scrubGrip)
        ? std::clamp(scrubGrip, VehicleMinScrubGrip, VehicleScrubGrip)
        : VehicleScrubGrip;
    if (!std::isfinite(leftRatio) || !std::isfinite(rightRatio) ||
        !std::isfinite(chassisSideMps) || !std::isfinite(chassisYawRadPerSec))
        return VehicleSideGrip;

    const double steering = vehicleGripSmoothRamp(std::abs(leftRatio - rightRatio), 0.0, 0.10);
    const double sliding = vehicleGripSmoothRamp(std::abs(chassisSideMps), 0.50, 1.80);
    const double spinning = vehicleGripSmoothRamp(std::abs(chassisYawRadPerSec), 0.90, 1.70);
    const double recovery = 1.0 - steering * (1.0 - std::max(sliding, spinning));
    return static_cast<float>(double(scrub) +
        (double(VehicleSideGrip) - double(scrub)) * recovery);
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
