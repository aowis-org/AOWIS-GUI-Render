#ifndef MAP_GLOBE_VEHICLE_COLLISION_H
#define MAP_GLOBE_VEHICLE_COLLISION_H

#include "map/render/map_globe_collision_mesh.h"
#include "map/render/map_globe_vehicle_kind.h"
#include "map/render/map_globe_vehicle_entrance.h"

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
    // The last simulated wheel pose in body space. Retained outside the world.
    std::optional<aowis::physics::VehicleWheelStates> wheel_states = std::nullopt;
    MapGlobeEntranceMotion entrance{};
    MapGlobeEntranceMotion rear_entrance{MapGlobeEntranceSide::Rear};
    MapGlobeVehicleKind kind = MapGlobeVehicleKind::Sherp;
    bool fallen = false; // a motorbike that lies on the ground
    MapGlobeEntranceMotion &entranceMotion(bool rear)
    {
        return rear ? this->rear_entrance : this->entrance;
    }
    const MapGlobeEntranceMotion &entranceMotion(bool rear) const
    {
        return rear ? this->rear_entrance : this->entrance;
    }
    MapGlobeEntrancePose entrancePose() const
    {
        MapGlobeEntrancePose pose = this->entrance.pose();
        const MapGlobeEntrancePose rear = this->rear_entrance.pose();
        pose.rear_upper_deg = rear.rear_upper_deg;
        pose.rear_lower_deg = rear.rear_lower_deg;
        pose.rear_ladder_deg = rear.rear_ladder_deg;
        pose.rear_extension_deg = rear.rear_extension_deg;
        return pose;
    }
    bool entranceMoving() const { return this->entrance.moving() || this->rear_entrance.moving(); }
    void resetEntrances() { this->entrance.reset(); this->rear_entrance.reset(); }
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

// The procedural SHERP's formed mudguards: the original asset's seven
// flat/sloping sections on each side, including the recessed boarding step.
// The local physics origin is the full transformed asset bounds centre.
inline std::vector<aowis::physics::VehicleCharacterBox> mapGlobeSherpMudguards(
    const MapGlobeVehicleBounds &bounds)
{
    using Box = aowis::physics::VehicleCharacterBox;
    std::vector<Box> result;
    if (!mapGlobeVehicleHalfExtent(bounds)) return result;
    const double cx = (bounds.minimum.x + bounds.maximum.x)*0.5;
    const double cy = (bounds.minimum.y + bounds.maximum.y)*0.5;
    const double cz = (bounds.minimum.z + bounds.maximum.z)*0.5;
    // Blender longitudinal coordinate is physics +Z (backwards).
    constexpr std::array<std::array<double,2>,8> profile{{
        {{-1.65,1.58}}, {{-1.42,1.72}}, {{-0.42,1.72}}, {{-0.25,1.49}},
        {{0.23,1.49}}, {{0.41,1.72}}, {{1.42,1.72}}, {{1.65,1.59}}
    }};
    for (double side : {-1.0,1.0}) {
        for (std::size_t i=1; i<profile.size(); ++i) {
            const std::array<double,2> &a = profile[i-1];
            const std::array<double,2> &b = profile[i];
            const double dz = b[0]-a[0], dy = b[1]-a[1];
            result.push_back({{side*0.926-cx, (a[1]+b[1])*0.5-cy, (a[0]+b[0])*0.5+cz},
                {0.226,0.024,std::hypot(dy,dz)*0.5+0.008}, -std::atan2(dy,dz)});
        }
    }
    return result;
}

// Provisional SHERP proportions inferred from its transformed mesh bounds.
// Keep the body origin at the full bounds centre, as in the visual pose.
// No assumptions about mesh names or GLB node hierarchy are needed.
inline std::optional<aowis::physics::VehicleCollisionShape> mapGlobeSherpCollisionShape(
    const MapGlobeVehicleBounds &bounds)
{
    const std::optional<aowis::physics::Vector> extent = mapGlobeVehicleHalfExtent(bounds);
    if (!extent)
        return std::nullopt;

    // Four wide low-pressure tires. The radius is limited by both height
    // and length to keep the front and rear cylinders from overlapping.
    const double radius = std::min(0.65 * extent->y, 0.48 * extent->z);
    const double half_width = 0.30 * extent->x;
    if (std::min(radius, half_width) < 0.001)
        return std::nullopt;
    const double axle_x = extent->x - half_width;
    const double axle_y = -extent->y + radius;
    const double axle_z = extent->z - radius;

    // Leave space between the tires and under the central hull. The hull
    // slightly overlaps the inboard part of each tire at nominal ride height.
    const double clearance = 0.48 * radius;
    aowis::physics::VehicleCollisionShape shape;
    shape.chassisCenter = {0, clearance * 0.5, 0};
    shape.chassisHalfExtent = {extent->x - 1.6 * half_width,
                               extent->y - clearance * 0.5, extent->z * 0.90};
    if (std::min({shape.chassisHalfExtent.x, shape.chassisHalfExtent.y,
                  shape.chassisHalfExtent.z}) < 0.001)
        return std::nullopt;
    // Front-left, front-right, rear-left, rear-right. Body Z points back.
    shape.wheels = {{{{-axle_x, axle_y, -axle_z}, radius, half_width},
                     {{ axle_x, axle_y, -axle_z}, radius, half_width},
                     {{-axle_x, axle_y,  axle_z}, radius, half_width},
                     {{ axle_x, axle_y,  axle_z}, radius, half_width}}};
    return shape;
}

inline std::optional<MapGlobeVehicleCollisionBox> mapGlobeVehicleCollisionBox(
    const MapGlobePhysicsFrame &physics_frame, aowis::physics::Vector origin_ecef,
    double longitude, double latitude, double heading, const MapGlobeVehicleBounds &bounds)
{
    using Vector = aowis::physics::Vector;
    bool (*const finite)(Vector) = [](Vector v) {
        return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
    };
    if (!finite(bounds.minimum) || !finite(bounds.maximum) || !std::isfinite(heading))
        return std::nullopt;

    const std::optional<aowis::physics::Vector> extent = mapGlobeVehicleHalfExtent(bounds);
    if (!extent)
        return std::nullopt;

    const std::optional<MapGlobePhysicsFrame> vehicle_frame = MapGlobePhysicsFrame::fromEcefOrigin(origin_ecef, longitude, latitude);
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
