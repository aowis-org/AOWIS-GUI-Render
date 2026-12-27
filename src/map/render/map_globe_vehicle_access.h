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

inline double mapGlobeVehicleChaseDefaultAngle(aowis::physics::Vector half_extent)
{
    return std::atan2(std::max(2.5, 2.0 * half_extent.y + 1.0),
                      std::max(5.0, 2.0 * half_extent.z + 2.0)) * 180.0 / std::numbers::pi;
}

inline MapGlobeVehicleChase mapGlobeVehicleChaseCamera(
    const aowis::physics::BodyState &state, aowis::physics::Vector half_extent,
    double yaw = 0.0, double pitch = 0.0, double distance_scale = 1.0)
{
    const double heading = mapGlobeVehicleHeading(state) + yaw;
    const double radians = heading * std::numbers::pi / 180.0;
    const double defaultBack = std::max(5.0, 2.0 * half_extent.z + 2.0);
    const double defaultAbove = std::max(2.5, 2.0 * half_extent.y + 1.0);
    const double distance = std::hypot(defaultBack, defaultAbove) * distance_scale;
    const double angle = std::clamp(std::atan2(defaultAbove, defaultBack) - pitch * std::numbers::pi / 180.0,
                                    -89.0 * std::numbers::pi / 180.0, 89.0 * std::numbers::pi / 180.0);
    const double back = distance * std::cos(angle);
    const double above = distance * std::sin(angle);
    return {{state.center.x - std::sin(radians) * back, state.center.y + above,
             state.center.z + std::cos(radians) * back},
        heading, -std::atan2(above, back) * 180.0 / std::numbers::pi};
}

// Conservative clearance from the entire tilted vehicle, including its corners.
inline double mapGlobeChaseMinimumDistance(aowis::physics::Vector half_extent, double clearance)
{
    return std::hypot(half_extent.x, half_extent.y, half_extent.z) + clearance;
}

// Supplement the physics cast with samples of the retained rendered surface.
// Unknown samples do not imply sea level or override a physics hit.
// Return the last sampled distance before a known obstruction.
template<class HeightClearance>
inline double mapGlobeChaseTerrainDistance(double distance, double clearance,
                                           HeightClearance heightClearance)
{
    if (!std::isfinite(distance) || distance <= 0.0)
        return 0.0;
    const int steps = std::max(1, int(std::ceil(distance / 0.25)));
    for (int i = 0; i <= steps; ++i)
    {
        const double fraction = double(i) / steps;
        const std::optional<double> height = heightClearance(fraction);
        if (height && std::isfinite(*height) && *height < clearance)
            return distance * double(std::max(0, i - 1)) / steps;
    }
    return distance;
}

// Driver eye in the SHERP asset's metric coordinates (left seat, above
// the cushion and ahead of the backrest). GLB axes are right/up/forward.
inline MapGlobeVehicleChase mapGlobeVehicleCockpitCamera(
    const aowis::physics::BodyState &state, const MapGlobeVehicleBounds &bounds,
    double yaw, double pitch)
{
    const auto origin = mapGlobeVehicleModelOrigin(state, bounds);
    constexpr double right = -0.36, up = 2.04, front = 0.43;
    const double y = yaw * std::numbers::pi / 180.0;
    const double p = pitch * std::numbers::pi / 180.0;
    const double x = std::sin(y) * std::cos(p);
    const double h = std::sin(p);
    const double z = -std::cos(y) * std::cos(p);
    const aowis::physics::Vector direction{
        x*state.axisX.x + h*state.axisY.x + z*state.axisZ.x,
        x*state.axisX.y + h*state.axisY.y + z*state.axisZ.y,
        x*state.axisX.z + h*state.axisY.z + z*state.axisZ.z};
    return {{origin.x + right*state.axisX.x + up*state.axisY.x - front*state.axisZ.x,
             origin.y + right*state.axisX.y + up*state.axisY.y - front*state.axisZ.y,
             origin.z + right*state.axisX.z + up*state.axisY.z - front*state.axisZ.z},
            std::atan2(direction.x,-direction.z)*180.0/std::numbers::pi,
            std::atan2(direction.y,std::hypot(direction.x,direction.z))*180.0/std::numbers::pi};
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
