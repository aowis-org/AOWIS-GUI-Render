#ifndef MAP_GLOBE_VEHICLE_COLLISION_H
#define MAP_GLOBE_VEHICLE_COLLISION_H

#include "map/render/map_globe_collision_mesh.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>

// Shared by the visual placement and its temporary static collider. IDs
// are immutable for the lifetime of a placement, including local rebases.
struct MapGlobeVehiclePlacement
{
    std::uint64_t id = 0;
    double longitude = 0.0, latitude = 0.0, height = 0.0, heading = 0.0;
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

#endif // MAP_GLOBE_VEHICLE_COLLISION_H
