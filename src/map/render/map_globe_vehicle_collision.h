#ifndef MAP_GLOBE_VEHICLE_COLLISION_H
#define MAP_GLOBE_VEHICLE_COLLISION_H

#include "map/render/map_globe_collision_mesh.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>

// Shared by the visual placement and its temporary dynamic body. IDs
// are immutable for the lifetime of a placement, including local rebases.
struct MapGlobeVehiclePlacement
{
    std::uint64_t id = 0;
    double longitude = 0.0, latitude = 0.0, height = 0.0, heading = 0.0;
    // The latest simulated pose and velocities in ECEF, retained even when
    // this vehicle is outside the active local physics world.
    std::optional<aowis::physics::BodyState> physical_state = std::nullopt;
};

// Bounds in the transformed GLB asset's X/right, Y/up, Z/forward axes.
// These are the same vertices as the uploaded model, before east/north/up
// conversion, so off-centre origins and model scale are preserved.
struct MapGlobeVehicleBounds
{
    aowis::physics::Vector minimum, maximum;
};

struct MapGlobeVehicleCollisionBox
{
    aowis::physics::Vector center, half_extent;
    double yaw_rad;
};

inline std::optional<aowis::physics::Vector> mapGlobeVehicleHalfExtent(
    const MapGlobeVehicleBounds &bounds)
{
    using Vector = aowis::physics::Vector;
    const Vector extent{(bounds.maximum.x - bounds.minimum.x) * 0.5,
                        (bounds.maximum.y - bounds.minimum.y) * 0.5,
                        (bounds.maximum.z - bounds.minimum.z) * 0.5};
    if (!std::isfinite(extent.x) || !std::isfinite(extent.y) || !std::isfinite(extent.z) ||
        std::min({extent.x, extent.y, extent.z}) < 0.001 ||
        std::max({extent.x, extent.y, extent.z}) > 50.0)
        return std::nullopt;
    return extent;
}

inline std::optional<MapGlobeVehicleCollisionBox> mapGlobeVehicleCollisionBox(
    const MapGlobePhysicsFrame &physics_frame, aowis::physics::Vector origin_ecef,
    double longitude, double latitude, double heading, const MapGlobeVehicleBounds &bounds)
{
    using Vector = aowis::physics::Vector;
    const auto finite = [](Vector v) {
        return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
    };
    if (!finite(bounds.minimum) || !finite(bounds.maximum) || !std::isfinite(heading))
        return std::nullopt;

    const auto extent = mapGlobeVehicleHalfExtent(bounds);
    if (!extent)
        return std::nullopt;

    const auto vehicle_frame = MapGlobePhysicsFrame::fromEcefOrigin(origin_ecef, longitude, latitude);
    if (!vehicle_frame)
        return std::nullopt;

    const Vector offset{bounds.minimum.x + extent->x, bounds.minimum.y + extent->y,
                        bounds.minimum.z + extent->z};
    const double radians = std::remainder(heading, 360.0) * std::numbers::pi / 180.0;
    const double c = std::cos(radians), s = std::sin(radians);

    // Asset +Z is north at zero heading, whereas physics +Z is south.
    // The rendered vehicle rotates clockwise from north. Apply the same
    // transform to the box center (not merely the box orientation).
    const Vector center = physics_frame.toLocal(vehicle_frame->toEcef(
        {c * offset.x + s * offset.z, offset.y, s * offset.x - c * offset.z}));
    // Project the vehicle's right axis onto the fixed physics tangent.
    // The approximation keeps the box upright in the local physics world
    // instead of tilting with the tiny change in geodetic up.
    const Vector axis_point = vehicle_frame->toEcef({c, 0.0, s});
    const Vector axis = physics_frame.projectDirection({axis_point.x - origin_ecef.x,
        axis_point.y - origin_ecef.y, axis_point.z - origin_ecef.z});
    if (!finite(center) || !finite(axis) || std::hypot(axis.x, axis.z) < 0.5)
        return std::nullopt;

    // Right-handed Jolt Y rotation maps +X towards -Z.
    return MapGlobeVehicleCollisionBox{center, *extent, std::atan2(-axis.z, axis.x)};
}

// Initial right-handed body pose from the oriented spawn box. Body +Z
// points backwards, unlike the +Z forward direction in the GLB model.
inline aowis::physics::BodyState mapGlobeVehicleInitialBodyState(
    const MapGlobeVehicleCollisionBox &box)
{
    aowis::physics::BodyState state;
    state.center = box.center;
    const double c = std::cos(box.yaw_rad), s = std::sin(box.yaw_rad);
    state.axisX = {c,0,-s};
    state.axisZ = {s,0,c};
    return state;
}

inline aowis::physics::BodyState mapGlobeVehicleBodyToEcef(
    const MapGlobePhysicsFrame &frame, const aowis::physics::BodyState &local)
{
    return {frame.toEcef(local.center),
        frame.toEcefDirection(local.axisX), frame.toEcefDirection(local.axisY),
        frame.toEcefDirection(local.axisZ), frame.toEcefDirection(local.linearVelocity),
        frame.toEcefDirection(local.angularVelocity)};
}

inline aowis::physics::BodyState mapGlobeVehicleBodyToLocal(
    const MapGlobePhysicsFrame &frame, const aowis::physics::BodyState &ecef)
{
    return {frame.toLocal(ecef.center),
        frame.projectDirection(ecef.axisX), frame.projectDirection(ecef.axisY),
        frame.projectDirection(ecef.axisZ), frame.projectDirection(ecef.linearVelocity),
        frame.projectDirection(ecef.angularVelocity)};
}

// Transform the original GLB's origin, not merely the box centre.
// The GPU's ENU vertex convention uses +X right, +Y forward, +Z up.
inline aowis::physics::Vector mapGlobeVehicleModelOrigin(
    const aowis::physics::BodyState &state, const MapGlobeVehicleBounds &bounds)
{
    const double cx = (bounds.minimum.x + bounds.maximum.x) * 0.5;
    const double cy = (bounds.minimum.y + bounds.maximum.y) * 0.5;
    const double cz = (bounds.minimum.z + bounds.maximum.z) * 0.5;
    return {state.center.x - cx * state.axisX.x - cy * state.axisY.x + cz * state.axisZ.x,
            state.center.y - cx * state.axisX.y - cy * state.axisY.y + cz * state.axisZ.y,
            state.center.z - cx * state.axisX.z - cy * state.axisY.z + cz * state.axisZ.z};
}

#endif // MAP_GLOBE_VEHICLE_COLLISION_H
