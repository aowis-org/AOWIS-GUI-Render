#ifndef MAP_GLOBE_VEHICLE_ACCESS_H
#define MAP_GLOBE_VEHICLE_ACCESS_H

#include "map/render/map_globe_vehicle_collision.h"

// Coordinates are in the local tangent/physics frame with X east, Y up,
// Z south. These helpers need neither Jolt nor Qt.
struct MapGlobeVehicleChase
{
    aowis::physics::Vector eye;
    double heading_deg;
    double elevation_deg;
};

inline double mapGlobeVehicleHeading(const aowis::physics::BodyState &state)
{
    using std::numbers::pi;
    if (std::hypot(state.axisZ.x, state.axisZ.z) > 0.001)
        return std::atan2(-state.axisZ.x, state.axisZ.z) * 180.0 / pi;
    return std::atan2(state.axisX.z, state.axisX.x) * 180.0 / pi;
}

inline MapGlobeVehicleChase mapGlobeVehicleChaseCamera(
    const aowis::physics::BodyState &state, aowis::physics::Vector half_extent,
    double yaw = 0.0, double pitch = 0.0)
{
    const double heading = mapGlobeVehicleHeading(state) + yaw;
    const double radians = heading * std::numbers::pi / 180.0;
    const double defaultBack = std::max(5.0, 2.0 * half_extent.z + 2.0);
    const double defaultAbove = std::max(2.5, 2.0 * half_extent.y + 1.0);
    const double distance = std::hypot(defaultBack, defaultAbove);
    const double angle = std::clamp(std::atan2(defaultAbove, defaultBack) - pitch * std::numbers::pi / 180.0,
                                    0.05, 1.45);
    const double back = distance * std::cos(angle);
    const double above = distance * std::sin(angle);
    return {{state.center.x - std::sin(radians) * back, state.center.y + above,
             state.center.z + std::cos(radians) * back},
        heading, -std::atan2(above, back) * 180.0 / std::numbers::pi};
}

// Approximate driver eye in body coordinates; the exterior asset has no
// dedicated interior camera anchor.
inline MapGlobeVehicleChase mapGlobeVehicleCockpitCamera(
    const aowis::physics::BodyState &state, aowis::physics::Vector extent,
    double yaw, double pitch)
{
    const double up = extent.y * 0.65;
    const double front = extent.z * 0.55;
    return {{state.center.x + up * state.axisY.x - front * state.axisZ.x,
             state.center.y + up * state.axisY.y - front * state.axisZ.y,
             state.center.z + up * state.axisY.z - front * state.axisZ.z},
            mapGlobeVehicleHeading(state) + yaw,
            std::atan2(-state.axisZ.y, std::hypot(state.axisZ.x,state.axisZ.z)) * 180.0 / std::numbers::pi + pitch};
}

inline double mapGlobeVehicleAccessDistance(
    aowis::physics::Vector feet, const aowis::physics::BodyState &state,
    aowis::physics::Vector half_extent)
{
    using Vector = aowis::physics::Vector;
    const Vector delta{feet.x - state.center.x, feet.y - state.center.y, feet.z - state.center.z};
    const auto outside = [&](Vector axis, double extent) {
        return std::max(0.0, std::abs(delta.x*axis.x + delta.y*axis.y + delta.z*axis.z) - extent);
    };
    return std::hypot(outside(state.axisX, half_extent.x), outside(state.axisY, half_extent.y),
                      outside(state.axisZ, half_extent.z));
}

inline bool mapGlobeVehicleAccessStopped(const aowis::physics::BodyState &state)
{
    return std::hypot(state.linearVelocity.x,state.linearVelocity.y,state.linearVelocity.z) <= 0.8 &&
        std::hypot(state.angularVelocity.x,state.angularVelocity.y,state.angularVelocity.z) <= 0.5;
}

// Exit outside a conservative sphere enclosing the tilted vehicle. Try
// both sides; the caller checks ground availability and nearby obstacles.
inline aowis::physics::Vector mapGlobeVehicleSideExit(
    const aowis::physics::BodyState &state, aowis::physics::Vector half_extent, double side)
{
    const double radians = mapGlobeVehicleHeading(state) * std::numbers::pi / 180.0;
    const double distance = std::hypot(half_extent.x,half_extent.y,half_extent.z) + 0.8;
    return {state.center.x + side * std::cos(radians) * distance, state.center.y,
            state.center.z + side * std::sin(radians) * distance};
}

#endif // MAP_GLOBE_VEHICLE_ACCESS_H
