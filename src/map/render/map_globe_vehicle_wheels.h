#pragma once
#include "physics/physics_world.h"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>

// The GLB is baked into ENU-style coordinates (+X right, +Y forward,
// +Z up). Jolt's positive wheel angle is forward travel, which requires
// a negative right-axis rotation in this right-handed visual frame.
struct MapGlobeWheelMotion {
    double up_m;
    double radians;
};
inline std::optional<MapGlobeWheelMotion> mapGlobeWheelMotion(
    double radius, const aowis::physics::VehicleWheelState &state, bool buggy = false)
{
    if (!std::isfinite(radius) || radius <= 0 || !std::isfinite(state.suspensionLength)
        || state.suspensionLength < 0 || !std::isfinite(state.rotationAngle))
        return std::nullopt;
    const aowis::physics::WheelSuspensionGeometry geometry = aowis::physics::vehicleWheelSuspension(radius,buggy);
    return MapGlobeWheelMotion{geometry.nominalLength - std::clamp(state.suspensionLength, geometry.minLength, geometry.maxLength),
        -std::remainder(state.rotationAngle, 2.0 * std::numbers::pi)};
}
inline bool mapGlobeWheelPoseChanged(const aowis::physics::VehicleWheelStates &a,
                                    const aowis::physics::VehicleWheelStates &b)
{
    for (std::size_t i = 0; i < a.size(); ++i)
        if (a[i].suspensionLength != b[i].suspensionLength ||
            a[i].rotationAngle != b[i].rotationAngle || a[i].steerAngle != b[i].steerAngle)
            return true;
    return false;
}
