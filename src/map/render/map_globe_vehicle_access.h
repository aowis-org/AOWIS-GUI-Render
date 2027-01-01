#ifndef MAP_GLOBE_VEHICLE_ACCESS_H
#define MAP_GLOBE_VEHICLE_ACCESS_H

#include "map/render/map_globe_vehicle_kind.h"
#include "map/render/map_globe_vehicle_boarding.h"
#include "map/render/map_globe_chase_diagnostics.h"
#include <functional>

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

// What the camera needs around itself.
inline constexpr double MapGlobeChaseClearanceM = 0.30;
// The mouse wheel stops here instead of asking for a place inside that.
inline double mapGlobeVehicleChaseNearestScale(aowis::physics::Vector half_extent)
{
    const MapGlobeVehicleChase usual = mapGlobeVehicleChaseCamera({}, half_extent);
    return 1.02 * mapGlobeChaseMinimumDistance(half_extent, MapGlobeChaseClearanceM)
        / std::hypot(usual.eye.x, usual.eye.y, usual.eye.z);
}

// The occupied vehicle is ignored by the physics sweep. Independently
// reject chords that pass through its conservative clearance sphere.
inline bool mapGlobeChaseSegmentOutside(aowis::physics::Vector center,
    aowis::physics::Vector start, aowis::physics::Vector end, double minimum)
{
    using Vector = aowis::physics::Vector;
    const Vector a{start.x-center.x, start.y-center.y, start.z-center.z};
    const Vector d{end.x-start.x, end.y-start.y, end.z-start.z};
    const double length2 = d.x*d.x + d.y*d.y + d.z*d.z;
    const double t = length2 > 0.0
        ? std::clamp(-(a.x*d.x + a.y*d.y + a.z*d.z) / length2, 0.0, 1.0) : 0.0;
    return std::hypot(a.x+t*d.x, a.y+t*d.y, a.z+t*d.z) + 1e-6 >= minimum;
}

// The destination has already been accepted by the orbit solver. Only
// return an intermediate pose if both its sightline and the swept movement
// from the previously published eye are clear. Otherwise the caller cuts
// to the validated destination, rather than animating through an obstacle.
template<class Visible, class SweepClear>
inline std::optional<MapGlobeVehicleChase> mapGlobeChaseTransition(
    aowis::physics::Vector center, aowis::physics::Vector previous,
    const MapGlobeVehicleChase &target, double minimum, double seconds,
    Visible visible, SweepClear sweepClear,
    MapGlobeChaseTransitionResult *outcome = nullptr)
{
    using Result = MapGlobeChaseTransitionResult;
    const std::function<std::optional<MapGlobeVehicleChase>(Result)> reject = [outcome](Result reason) -> std::optional<MapGlobeVehicleChase> {
        if (outcome != nullptr)
            *outcome = reason;
        return std::nullopt;
    };
    using Vector = aowis::physics::Vector;
    constexpr double rad = std::numbers::pi / 180.0;
    const Vector a{previous.x-center.x, previous.y-center.y, previous.z-center.z};
    const Vector b{target.eye.x-center.x, target.eye.y-center.y, target.eye.z-center.z};
    const double r0 = std::hypot(a.x,a.y,a.z);
    const double r1 = std::hypot(b.x,b.y,b.z);
    if (!std::isfinite(r0) || !std::isfinite(r1) || r0 + 1e-6 < minimum ||
        r1 + 1e-6 < minimum || r0 <= 0.0 || r1 <= 0.0)
        return reject(Result::InvalidExterior);
    if (std::hypot(a.x-b.x,a.y-b.y,a.z-b.z) < 0.01)
        return reject(Result::Arrived);
    const double h0 = std::atan2(-a.x,a.z) / rad;
    const double e0 = -std::atan2(a.y,std::hypot(a.x,a.z)) / rad;
    const double dt = std::isfinite(seconds) ? std::clamp(seconds,0.0,0.1) : 0.0;
    const double blend = 1.0 - std::exp(-8.0 * dt);
    const double heading = h0 + std::remainder(target.heading_deg-h0,360.0)*blend;
    const double elevation = std::lerp(e0,target.elevation_deg,blend);
    const double radius = std::max(minimum,std::lerp(r0,r1,blend));
    const double back = radius * std::cos(elevation*rad);
    const MapGlobeVehicleChase intermediate{
        {center.x-std::sin(heading*rad)*back,center.y-radius*std::sin(elevation*rad),
         center.z+std::cos(heading*rad)*back},heading,elevation};
    if (!mapGlobeChaseSegmentOutside(center,previous,intermediate.eye,minimum))
        return reject(Result::VehicleClearance);
    if (!visible(previous))
        return reject(Result::PreviousOccluded);
    if (!visible(intermediate.eye))
        return reject(Result::IntermediateOccluded);
    if (!sweepClear(previous,intermediate.eye))
        return reject(Result::SweepBlocked);
    if (outcome != nullptr)
        *outcome = Result::Animated;
    return intermediate;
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

// A motorbike stands upright across a slope: the ground beside it is that much
// higher or lower.
inline constexpr double MapGlobeSideApproachHeightM = 1.20;
// Side access for the expedition motorcycle. Coordinates are authored in
// the GLB model's right/up/forward metres, not world compass direction.
inline constexpr aowis::physics::Vector MapGlobeMotorbikeEye{0,1.64,-.145};
inline bool mapGlobeMotorbikeApproach(aowis::physics::Vector feet)
{
    return MapGlobeBoarding::finite(feet) && std::abs(feet.x)>=.30 && std::abs(feet.x)<=2.30
        && feet.z>=-1.70 && feet.z<=1.00 && std::abs(feet.y)<=MapGlobeSideApproachHeightM;
}

// Side access between the front and rear wheels, beside the low sill.
inline constexpr aowis::physics::Vector MapGlobeBuggyEye{-.34,1.52,-.12};
// EYE in the GUI's tools/vehicle-models/desert_buggy_layout.py.
inline constexpr aowis::physics::Vector MapGlobeDesertBuggyEye{-.31,1.29,-.325};
inline bool mapGlobeBuggyApproach(aowis::physics::Vector feet)
{
    return MapGlobeBoarding::finite(feet) && std::abs(feet.x)>=.70 && std::abs(feet.x)<=2.40
        && feet.z>=-1.70 && feet.z<=1.25 && std::abs(feet.y)<=MapGlobeSideApproachHeightM;
}

// Driver eye in the asset's metric coordinates; for the SHERP the left seat,
// above the cushion and ahead of the backrest. GLB axes are right/up/forward.
inline constexpr aowis::physics::Vector mapGlobeVehicleDriverEye(MapGlobeVehicleKind kind)
{
    switch (kind)
    {
    case MapGlobeVehicleKind::Motorbike: return MapGlobeMotorbikeEye;
    case MapGlobeVehicleKind::Buggy: return MapGlobeBuggyEye;
    case MapGlobeVehicleKind::DesertBuggy: return MapGlobeDesertBuggyEye;
    case MapGlobeVehicleKind::Sherp: break;
    }
    return MapGlobeBoarding::DriverEye.eye;
}

inline MapGlobeVehicleChase mapGlobeVehicleCockpitCamera(
    const aowis::physics::BodyState &state, const MapGlobeVehicleBounds &bounds,
    double yaw, double pitch, MapGlobeVehicleKind kind = MapGlobeVehicleKind::Sherp)
{
    const aowis::physics::Vector origin = mapGlobeVehicleModelOrigin(state, bounds);
    const aowis::physics::Vector eye = mapGlobeVehicleDriverEye(kind);
    const double right = eye.x, up = eye.y, front = eye.z;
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
    const std::function<double(Vector, double)> outside = [&](Vector axis, double extent) {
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

#endif // MAP_GLOBE_VEHICLE_ACCESS_H
