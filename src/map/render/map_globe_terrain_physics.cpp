#include "map/render/map_globe_terrain_physics.h"
#include "map/render/map_globe_vehicle_wheels.h"

#ifdef AOWIS_RENDER_HAS_PHYSICS
#include "geo/geo_web_mercator.h"
#include "map/core/map_model.h"
#include "map/render/map_globe_character_seat.h"
#include "map/render/map_globe_picking.h"
#include "map/render/map_globe_surface_preparation.h"
#include "map/render/map_globe_terrain_body_cache.h"
#include "map/render/map_globe_vehicle_access.h"
#include "map/render/map_render_diagnostics.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <functional>
#include <map>
#include <numbers>
#include <QDebug>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace
{
// Rebuild the local frame after a long walk, preserving the published feet
// and Earth-fixed vehicle states stored by the map view.
constexpr double PhysicsFrameRadiusM = 2000.0;
// Dynamic bodies must fit inside the terrain collision footprint. Leave
// room for streaming and for motion during the next bounded physics tick.
constexpr double VehicleSimulationRadiusM = MapGlobeWalkCoverage::RadiusM - 50.0;
constexpr double VehicleClearanceM = 0.15;
// What the camera looks at while somebody falls and lies.
constexpr double FallPivotAboveHipsM = 0.35;
// From the key to the ground left behind when jumping on the spot.
constexpr double JumpPreparationS = 0.12;
constexpr double VehicleMassKg = 1500.0; // Provisional suspended-body mass, not a vehicle specification.

bool liftNewVehicleAboveTerrain(const MapGlobeSurfacePreparation &surface,
    const MapGlobePhysicsFrame &frame, aowis::physics::Vector extent,
    aowis::physics::BodyState &state)
{
    using Vector = aowis::physics::Vector;
    const std::function<bool(double, double, double &)> sample = [&](double sx, double sz, double &lift) {
        const Vector bottom{
            state.center.x + sx * extent.x * state.axisX.x + sz * extent.z * state.axisZ.x - extent.y * state.axisY.x,
            state.center.y + sx * extent.x * state.axisX.y + sz * extent.z * state.axisZ.y - extent.y * state.axisY.y,
            state.center.z + sx * extent.x * state.axisX.z + sz * extent.z * state.axisZ.z - extent.y * state.axisY.z};
        const Vector ecef = frame.toEcef(bottom);
        CoordinateWGS84 coordinate;
        double bottom_height = 0.0, ground_height = 0.0;
        if (!GeoWgs84Ellipsoid::ecefToGeodetic(
                GeoWgs84Ellipsoid::EcefPositionD{ecef.x, ecef.y, ecef.z},
                &coordinate.longitude_deg, &coordinate.latitude_deg, &bottom_height))
            return false;
        constexpr double ray_start = 9000.0 * MapModel::MaxView3dVerticalExaggeration + 1000.0;
        const MapGlobeSurfacePreparation::DrawnSurfaceHeight kind = surface.drawnSurfaceHeightAt(coordinate, ray_start, &ground_height);
        if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Unknown ||
            !std::isfinite(bottom_height) || !std::isfinite(ground_height))
            return false;
        if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Flat)
            ground_height = 0.0;
        lift = std::max(lift, ground_height + VehicleClearanceM - bottom_height);
        return true;
    };
    // Never lower an intentionally elevated placement. Prevent initially
    // embedding the vehicle in uphill terrain by checking its corners and centre.
    double lift = 0.0;
    for (double x : {-1.0, 0.0, 1.0})
        for (double z : {-1.0, 0.0, 1.0})
            if (!sample(x, z, lift))
                return false;
    state.center.y += lift;
    return true;
}

// Of the drawn ground below or above a place, in the physics frame.
std::optional<double> groundHeightAt(const MapGlobeSurfacePreparation &surface, const MapGlobePhysicsFrame &frame,
                                     const aowis::physics::Vector &at)
{
    const aowis::physics::Vector ecef = frame.toEcef(at);
    CoordinateWGS84 place;
    double own = 0.0, height = 0.0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(GeoWgs84Ellipsoid::EcefPositionD{ecef.x, ecef.y, ecef.z},
                                          &place.longitude_deg, &place.latitude_deg, &own))
        return std::nullopt;
    constexpr double ray_start = 9000.0 * MapModel::MaxView3dVerticalExaggeration + 1000.0;
    const MapGlobeSurfacePreparation::DrawnSurfaceHeight kind = surface.drawnSurfaceHeightAt(place, ray_start, &height);
    if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Unknown || !std::isfinite(height) || !std::isfinite(own))
        return std::nullopt;
    if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Flat)
        height = 0.0;
    return at.y + height - own;
}

// Convert a body-local authored eye and viewing direction to geographic
// camera angles. Re-evaluate the current vehicle pose every frame, rather
// than baking a path into the old (possibly rebased) physics coordinates.
struct BoardingEye
{
    GeoWgs84Ellipsoid::EcefPositionD eye;
    double heading, pitch;
};
std::optional<BoardingEye> boardingEye(const MapGlobePhysicsFrame &frame,
    const aowis::physics::BodyState &body,const MapGlobeVehicleBounds &bounds,
    MapGlobeBoarding::Camera camera)
{
    using namespace MapGlobeBoarding;
    const Vector local = fromModel(body,bounds,camera.eye);
    const Vector ecef = frame.toEcef(local);
    const Vector forward = frame.toEcefDirection(directionFromModel(body,direction(camera)));
    double lon = 0.0, lat = 0.0;
    const GeoWgs84Ellipsoid::EcefPositionD eye{ecef.x,ecef.y,ecef.z};
    if (!finite(ecef) || !finite(forward) || !GeoWgs84Ellipsoid::ecefToGeodetic(eye,&lon,&lat))
        return std::nullopt;
    const GeoWgs84Ellipsoid::LocalFrame tangent = GeoWgs84Ellipsoid::localFrameAtGeodetic(lon,lat,0.0);
    const double east = dot(forward,{tangent.east.x(),tangent.east.y(),tangent.east.z()});
    const double north = dot(forward,{tangent.north.x(),tangent.north.y(),tangent.north.z()});
    const double up = dot(forward,{tangent.up.x(),tangent.up.y(),tangent.up.z()});
    return BoardingEye{eye,std::atan2(east,north)*180.0/std::numbers::pi,
        std::atan2(up,std::hypot(east,north))*180.0/std::numbers::pi};
}

// Common front/rear staging terrain sample. The visible terrain and the
// physical collision footprint must both be ready before invoking this.
std::optional<GeoWgs84Ellipsoid::EcefPositionD> stagingGround(
    const MapGlobeSurfacePreparation &surface,const MapGlobePhysicsFrame &frame,
    const aowis::physics::BodyState &body,const MapGlobeVehicleBounds &bounds,bool rear = false)
{
    using namespace MapGlobeBoarding;
    const Vector staging = frame.toEcef(fromModel(body,bounds,
        {rear ? 0.0 : EntranceX,0,rear ? RearStagingForward : StagingForward}));
    CoordinateWGS84 coordinate;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(GeoWgs84Ellipsoid::EcefPositionD{staging.x,staging.y,staging.z},
        &coordinate.longitude_deg,&coordinate.latitude_deg)) return std::nullopt;
    double height = 0.0;
    constexpr double ray_start = 9000.0 * MapModel::MaxView3dVerticalExaggeration + 1000.0;
    const MapGlobeSurfacePreparation::DrawnSurfaceHeight kind = surface.drawnSurfaceHeightAt(coordinate,ray_start,&height);
    if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Unknown || !std::isfinite(height))
        return std::nullopt;
    if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Flat) height = 0.0;
    const GeoWgs84Ellipsoid::EcefPositionD feet = GeoWgs84Ellipsoid::geodeticToEcefD(coordinate.longitude_deg,coordinate.latitude_deg,height);
    const Vector localFeet = toModel(body,bounds,frame.toLocal({feet.x,feet.y,feet.z}));
    if (std::abs(localFeet.y) > ApproachHeightM) return std::nullopt;
    return feet;
}

MapGlobeBoarding::Camera modelCamera(const MapGlobePhysicsFrame &frame,
    const aowis::physics::BodyState &body,const MapGlobeVehicleBounds &bounds,const MapGlobeEyePose &eye)
{
    using namespace MapGlobeBoarding;
    const Vector start = frame.toLocal({eye.eye.x,eye.eye.y,eye.eye.z});
    const QVector3D worldForward = eye.orientation.rotatedVector(QVector3D(0,0,-1));
    const Vector f = frame.projectDirection({worldForward.x(),worldForward.y(),worldForward.z()});
    return cameraAt(toModel(body,bounds,start),
        {dot(f,body.axisX),dot(f,body.axisY),-dot(f,body.axisZ)});
}

// Keep the real walking camera vertical with respect to the planet, not
// the tilted chassis. Its eye is the exact animation endpoint.
std::optional<MapGlobeWalking> exitWalking(const MapGlobePhysicsFrame &frame,
    const aowis::physics::BodyState &body,const MapGlobeVehicleBounds &bounds,
    aowis::physics::Vector feet,bool rear)
{
    const aowis::physics::Vector ecef = frame.toEcef(feet);
    double lon = 0.0, lat = 0.0, height = 0.0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(GeoWgs84Ellipsoid::EcefPositionD{ecef.x,ecef.y,ecef.z},
        &lon,&lat,&height) || !std::isfinite(lon) || !std::isfinite(lat) || !std::isfinite(height))
        return std::nullopt;
    const std::optional<BoardingEye> outward = boardingEye(frame,body,bounds,{MapGlobeBoarding::toModel(body,bounds,feet),MapGlobeBoarding::exitOutwardYaw(rear),0});
    if (!outward)
        return std::nullopt;
    return MapGlobeWalking(lon,lat,height,outward->heading+MapGlobeBoarding::ExitLookBackDegrees);
}

// Reserve only a standing capsule that no other body is in. The ground does not
// count: the feet stand on it, and a slope or a bump would always be in the way
// of a capsule's round end. Nearby vehicle character-only proxies are
// conservatively checked by vehicle-body distance as well.
bool landingClear(const aowis::physics::World &world,aowis::physics::Vector feet)
{
    constexpr double radius = .35;
    constexpr double height = 1.8;
    return world.cameraCastFraction({feet.x,feet.y+radius,feet.z},
        {feet.x,feet.y+height-radius,feet.z},radius,0,false) >= .999;
}

template<typename Path>
bool transferPathClear(const Path &path,const aowis::physics::World &world,
    aowis::physics::World::Body ignored,const aowis::physics::BodyState &body,
    const MapGlobeVehicleBounds &bounds)
{
    using namespace MapGlobeBoarding;
    // Ignore only the chosen hull: the authored path runs through that
    // conservative solid proxy, not through other rigid bodies. The ground is
    // where the landing was measured; what it does in between is no obstacle.
    Vector previous = fromModel(body,bounds,path.sample(0).camera.eye);
    const int steps = int(std::ceil(path.duration()/.025));
    for (int i=1;i<=steps;++i)
    {
        const Vector next = fromModel(body,bounds,path.sample(path.duration()*i/steps).camera.eye);
        if (world.cameraCastFraction(previous,next,.12,ignored,false) < .999)
            return false;
        previous = next;
    }
    return true;
}

template<typename BoardingPath>
std::optional<BoardingPath> buildBoardingPath(
    const MapGlobeSurfacePreparation &surface,const MapGlobePhysicsFrame &frame,
    const aowis::physics::World &world,aowis::physics::World::Body ignored,
    const aowis::physics::BodyState &body,const MapGlobeVehicleBounds &bounds,
    const MapGlobeWalking &walking,double initialDoor,bool rear)
{
    using namespace MapGlobeBoarding;
    const std::optional<GeoWgs84Ellipsoid::EcefPositionD> feet = stagingGround(surface,frame,body,bounds,rear);
    if (!feet) return std::nullopt;
    const Vector localFeet = toModel(body,bounds,frame.toLocal({feet->x,feet->y,feet->z}));
    const Camera initial = modelCamera(frame,body,bounds,walking.headPose());
    if (!finite(initial.eye) || !std::isfinite(initial.yaw) || !std::isfinite(initial.pitch))
        return std::nullopt;
    const BoardingPath path(initial,localFeet.y+MapGlobeWalking::EyeHeightM,initialDoor);
    if (!transferPathClear(path,world,ignored,body,bounds))
        return std::nullopt;
    return path;
}

void showSeatView(MapGlobeWalking &walking, bool outside)
{
    if (walking.cockpitCamera() == outside)
        walking.toggleDrivingCamera();
}

// Build the chase pose in a tangent frame at the actual vehicle rather
// than the older (potentially kilometre-distant) Jolt world origin.
// Those on foot, in the axes of a physics frame.
std::vector<MapGlobeCameraClearance::Range> peopleInTheWay(const MapGlobePhysicsFrame &frame,
    std::span<const MapGlobeTerrainPhysics::Companion> companions, const MapGlobeCameraClearance::Point &origin,
    const MapGlobeCameraClearance::Point &direction)
{
    std::vector<MapGlobeCameraClearance::Range> result;
    for (const MapGlobeTerrainPhysics::Companion &one : companions)
    {
        if (one.place != MapGlobeTerrainPhysics::Companion::Place::OnFoot || one.carried)
            continue;
        const aowis::physics::Vector feet = frame.toLocal({one.feet.x, one.feet.y, one.feet.z});
        if (const std::optional<MapGlobeCameraClearance::Range> range = MapGlobeCameraClearance::range(
                origin, direction, MapGlobeCameraClearance::body({feet.x, feet.y, feet.z}, one.stance, one.crouched)))
            result.push_back(*range);
    }
    return result;
}

bool updateDrivingCamera(const MapGlobeSurfacePreparation &surface,
    const MapGlobePhysicsFrame &physics_frame,
    const aowis::physics::BodyState &local, const MapGlobeVehicleBounds &bounds,
    MapGlobeWalking &walking, const aowis::physics::World &world,
    aowis::physics::World::Body ignored, double seconds, bool coverage_ready,
    MapGlobeChaseDiagnostics &diagnostics, MapGlobeVehicleKind kind,
    std::span<const MapGlobeTerrainPhysics::Companion> companions)
{
    using Counter = MapRenderDiagnostics::Counter;
    const MapRenderDiagnostics::Scope timing(Counter::GlobeChaseCameraUpdate);
    diagnostics = {};
    diagnostics.mode = MapGlobeChaseMode::Waiting;
    diagnostics.coverage_ready = coverage_ready;
    const aowis::physics::BodyState ecef = mapGlobeVehicleBodyToEcef(physics_frame, local);
    double lon = 0.0, lat = 0.0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(GeoWgs84Ellipsoid::EcefPositionD{ecef.center.x,ecef.center.y,ecef.center.z}, &lon, &lat))
        return false;
    const std::optional<MapGlobePhysicsFrame> tangent = MapGlobePhysicsFrame::fromEcefOrigin(ecef.center, lon, lat);
    if (!tangent)
        return false;
    const aowis::physics::BodyState body = mapGlobeVehicleBodyToLocal(*tangent,ecef);
    std::optional<aowis::physics::Vector> extent = mapGlobeVehicleHalfExtent(bounds);
    if (!extent) return false;
    if (kind == MapGlobeVehicleKind::Motorbike) extent->y = std::max(extent->y,1.05); // include seated rider
    const MapGlobeWalking previous = walking;
    const std::function<bool(const MapGlobeVehicleChase &)> publish = [&](const MapGlobeVehicleChase &pose) {
        diagnostics.published_distance_m = std::hypot(pose.eye.x-body.center.x,
            pose.eye.y-body.center.y,pose.eye.z-body.center.z);
        diagnostics.published_orbit_deg = -pose.elevation_deg;
        if (MapRenderDiagnostics::enabled())
        {
            using MapRenderDiagnostics::add;
            add(Counter::GlobeChaseRadialCast,diagnostics.radial_casts);
            add(Counter::GlobeChaseSweepCast,diagnostics.sweep_casts);
            add(Counter::GlobeChasePhysicsHit,diagnostics.physics_hits);
            add(Counter::GlobeChaseTerrainSample,diagnostics.terrain_samples);
            add(Counter::GlobeChaseUnknownSample,diagnostics.unknown_samples);
            if (!coverage_ready) add(Counter::GlobeChaseIncompleteCoverage);
            if (diagnostics.mode == MapGlobeChaseMode::Retracted) add(Counter::GlobeChaseRetracted);
            if (diagnostics.mode == MapGlobeChaseMode::Raised) add(Counter::GlobeChaseRaised);
            if (diagnostics.mode == MapGlobeChaseMode::Emergency) add(Counter::GlobeChaseEmergency);
            if (diagnostics.mode == MapGlobeChaseMode::SeatFallback) add(Counter::GlobeChaseSeatFallback);
            if (diagnostics.transition == MapGlobeChaseTransitionResult::Animated)
                add(Counter::GlobeChaseTransitionAnimated);
            if (mapGlobeChaseTransitionWasCut(diagnostics.transition))
                add(Counter::GlobeChaseTransitionCut);
            if (diagnostics.sweep_unknown_terrain)
                add(Counter::GlobeChaseUnknownSweep);
        }
        const aowis::physics::Vector eye = tangent->toEcef(pose.eye);
        const bool changed = walking.setDrivingCamera({eye.x,eye.y,eye.z},
                                                       pose.heading_deg,pose.elevation_deg);
        return changed || (previous.drivingVehicle() && walking.chaseStateChanged(previous));
    };
    walking.setChaseDefaultAngle(mapGlobeVehicleChaseDefaultAngle(*extent));
    walking.setChaseNearestScale(mapGlobeVehicleChaseNearestScale(*extent));
    MapGlobeVehicleChase chase = walking.cockpitCamera()
        ? mapGlobeVehicleCockpitCamera(body,bounds,walking.drivingYaw(),walking.drivingPitch(),kind)
        : mapGlobeVehicleChaseCamera(body,*extent,walking.drivingYaw(),walking.drivingPitch(),walking.chaseDistanceScale());
    if (!walking.cockpitCamera())
    {
        constexpr double radius = 0.25;
        constexpr double clearance = 0.05;
        const double minimum = mapGlobeChaseMinimumDistance(*extent, radius + clearance);
        diagnostics.minimum_distance_m = minimum;
        diagnostics.requested_distance_m = std::hypot(chase.eye.x-body.center.x,
            chase.eye.y-body.center.y,chase.eye.z-body.center.z);
        diagnostics.requested_orbit_deg = -chase.elevation_deg;
        using Vector = aowis::physics::Vector;
        const std::function<std::optional<double>(Vector)> surfaceClearance = [&](Vector point) -> std::optional<double> {
            ++diagnostics.terrain_samples;
            const Vector ecef_point = physics_frame.toEcef(point);
            CoordinateWGS84 coordinate;
            double height = 0.0, ground = 0.0;
            if (!GeoWgs84Ellipsoid::ecefToGeodetic(
                    GeoWgs84Ellipsoid::EcefPositionD{ecef_point.x,ecef_point.y,ecef_point.z},
                    &coordinate.longitude_deg, &coordinate.latitude_deg, &height))
            {
                ++diagnostics.unknown_samples;
                return std::nullopt;
            }
            constexpr double ray_start = 9000.0 * MapModel::MaxView3dVerticalExaggeration + 1000.0;
            const MapGlobeSurfacePreparation::DrawnSurfaceHeight kind = surface.drawnSurfaceHeightAt(coordinate, ray_start, &ground);
            if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Unknown ||
                !std::isfinite(height) || !std::isfinite(ground))
            {
                ++diagnostics.unknown_samples;
                return std::nullopt;
            }
            if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Flat)
                ground = 0.0;
            return height-ground;
        };
        const std::function<double(Vector)> permittedDistance = [&](Vector candidate) {
            const Vector desired = physics_frame.toLocal(tangent->toEcef(candidate));
            const double distance = std::hypot(desired.x-local.center.x, desired.y-local.center.y,
                                               desired.z-local.center.z);
            ++diagnostics.radial_casts;
            const double fraction = world.cameraCastFraction(local.center, desired, radius, ignored);
            if (fraction < 1.0)
                ++diagnostics.physics_hits;
            const double physical = std::max(0.0, distance * fraction - (fraction < 1.0 ? clearance : 0.0));
            if (coverage_ready || physical <= 0.0)
                return physical;
            return mapGlobeChaseTerrainDistance(physical, radius + clearance,
                [&](double sample) {
                    const double t = sample * physical / distance;
                    return surfaceClearance({
                        local.center.x + (desired.x-local.center.x)*t,
                        local.center.y + (desired.y-local.center.y)*t,
                        local.center.z + (desired.z-local.center.z)*t});
                });
        };
        const std::function<bool(MapGlobeVehicleChase, double)> publishExterior = [&](MapGlobeVehicleChase target, double emergency_yaw) {
            diagnostics.emergency_yaw_deg = emergency_yaw;
            if (walking.chaseTransitionNeeded(emergency_yaw))
            {
                // Use the actually published Earth-fixed eye, not last
                // frame's local coordinates (the world may have rebased).
                const GeoWgs84Ellipsoid::EcefPositionD old_eye = previous.eyePose().eye;
                const Vector old_local = tangent->toLocal({old_eye.x,old_eye.y,old_eye.z});
                const std::optional<MapGlobeVehicleChase> intermediate = mapGlobeChaseTransition(body.center, old_local,
                    target, minimum, seconds,
                    [&](Vector point) {
                        const double distance = std::hypot(point.x-body.center.x,
                            point.y-body.center.y,point.z-body.center.z);
                        return permittedDistance(point) + 1e-6 >= distance;
                    },
                    [&](Vector from, Vector to) {
                        const Vector a = physics_frame.toLocal(tangent->toEcef(from));
                        const Vector b = physics_frame.toLocal(tangent->toEcef(to));
                        ++diagnostics.sweep_casts;
                        if (world.cameraCastFraction(a,b,radius+clearance,ignored) < 1.0)
                        {
                            ++diagnostics.physics_hits;
                            return false;
                        }
                        if (coverage_ready)
                            return true;
                        // Unlike the destination fallback, do not animate
                        // across unknown terrain while physics is streaming.
                        const double distance = std::hypot(b.x-a.x,b.y-a.y,b.z-a.z);
                        const std::function<double(Vector)> sweepSample = [&](Vector point) {
                            const std::optional<double> height = surfaceClearance(point);
                            if (!height)
                                diagnostics.sweep_unknown_terrain = true;
                            return height.value_or(0.0);
                        };
                        if (distance <= 1e-6)
                            return sweepSample(a) >= radius+clearance;
                        return mapGlobeChaseTerrainDistance(distance, radius+clearance,
                            [&](double t) -> std::optional<double> {
                                return sweepSample({std::lerp(a.x,b.x,t),
                                    std::lerp(a.y,b.y,t),std::lerp(a.z,b.z,t)});
                            }) >= distance;
                    }, &diagnostics.transition);
                if (intermediate)
                {
                    walking.recordChaseExterior(emergency_yaw,true);
                    return publish(*intermediate);
                }
            }
            walking.recordChaseExterior(emergency_yaw,false);
            return publish(target);
        };
        const double requested = -chase.elevation_deg;
        const double neutral = mapGlobeVehicleChaseDefaultAngle(*extent);
        double permitted = permittedDistance(chase.eye);
        diagnostics.radial_limit_m = permitted;
        // If retraction would enter the chassis, search upward for a clear
        // orbit at the same yaw. Never force a minimum distance through terrain.
        if (permitted < minimum)
        {
            for (double angle = std::min(89.0, requested + 5.0); angle > requested; )
            {
                const MapGlobeVehicleChase candidate = mapGlobeVehicleChaseCamera(body, *extent,
                    walking.drivingYaw(), neutral - angle, walking.chaseDistanceScale());
                const double available = permittedDistance(candidate.eye);
                if (available >= minimum)
                {
                    chase = candidate;
                    permitted = available;
                    break;
                }
                if (angle >= 89.0) break;
                angle = std::min(89.0, angle + 5.0);
            }
        }
        // Try other azimuths near overhead before abandoning the exterior view.
        // Keep the requested orbit untouched so normal recovery can resume.
        const double previous_offset = walking.chaseEmergencyYaw();
        const bool normal_clear = permitted >= minimum;
        const bool retain_emergency = normal_clear && !walking.releaseChaseEmergency(seconds);
        if (!normal_clear || retain_emergency)
        {
            for (double offset : {previous_offset, 45.0, -45.0, 90.0, -90.0, 135.0, -135.0, 180.0})
            {
                if (offset == 0.0 || (retain_emergency && offset != previous_offset))
                    continue;
                MapGlobeVehicleChase candidate = mapGlobeVehicleChaseCamera(body, *extent,
                    walking.drivingYaw() + offset, neutral - 75.0, walking.chaseDistanceScale());
                const double available = permittedDistance(candidate.eye);
                if (available < minimum)
                    continue;
                const double distance = std::hypot(candidate.eye.x-body.center.x,
                    candidate.eye.y-body.center.y, candidate.eye.z-body.center.z);
                const double scale = available / distance;
                candidate.eye = {body.center.x + (candidate.eye.x-body.center.x)*scale,
                    body.center.y + (candidate.eye.y-body.center.y)*scale,
                    body.center.z + (candidate.eye.z-body.center.z)*scale};
                if (!normal_clear || offset != previous_offset)
                    walking.holdChaseEmergency(offset);
                walking.setChaseCorrection(0.0);
                walking.resolveChaseDistance(0.0, seconds);
                diagnostics.mode = MapGlobeChaseMode::Emergency;
                diagnostics.radial_limit_m = available;
                return publishExterior(candidate,offset);
            }
            if (normal_clear)
            {
                // The retained emergency orbit became obstructed. Return to
                // the already validated normal orbit immediately.
                walking.holdChaseEmergency(0.0);
            }
            else
            {
                walking.holdChaseEmergency(0.0);
                // No safe exterior orbit: follow the driver seat temporarily.
                // Do not toggle the user's selected camera mode.
                const MapGlobeVehicleChase fallback = mapGlobeVehicleCockpitCamera(body,bounds,0.0,0.0,kind);
                walking.clearChaseTransition();
                walking.setChaseCorrection(0.0);
                walking.resolveChaseDistance(0.0, seconds);
                diagnostics.mode = MapGlobeChaseMode::SeatFallback;
                return publish(fallback);
            }
        }
        // Recover only the automatic correction, not the user's mouse input.
        // Every interpolated angle must independently pass the collision query.
        const double required = std::max(0.0, -chase.elevation_deg - requested);
        const double recovering = std::min(89.0 - requested,
            walking.chaseRecoveryAngle(required, seconds));
        if (recovering > required)
        {
            const MapGlobeVehicleChase candidate = mapGlobeVehicleChaseCamera(body, *extent,
                walking.drivingYaw(), neutral - requested - recovering, walking.chaseDistanceScale());
            const double available = permittedDistance(candidate.eye);
            if (available >= minimum)
            {
                chase = candidate;
                permitted = available;
            }
        }
        walking.setChaseCorrection(std::max(0.0, -chase.elevation_deg - requested));
        const double distance = std::hypot(chase.eye.x-body.center.x, chase.eye.y-body.center.y,
                                           chase.eye.z-body.center.z);
        double resolved = std::max(minimum, walking.resolveChaseDistance(permitted, seconds));
        const std::vector<MapGlobeCameraClearance::Range> people = MapGlobeCameraClearance::merged(peopleInTheWay(*tangent,
            companions, {body.center.x,body.center.y,body.center.z}, {(chase.eye.x-body.center.x)/distance,
            (chase.eye.y-body.center.y)/distance,(chase.eye.z-body.center.z)/distance}));
        if (const std::optional<MapGlobeCameraClearance::Range> inside = MapGlobeCameraClearance::around(people, resolved))
            resolved = inside->from >= minimum ? inside->from : inside->to <= permitted ? inside->to : resolved;
        const double scale = resolved / distance;
        chase.eye = {body.center.x + (chase.eye.x-body.center.x)*scale,
                     body.center.y + (chase.eye.y-body.center.y)*scale,
                     body.center.z + (chase.eye.z-body.center.z)*scale};
        diagnostics.mode = -chase.elevation_deg > requested
            ? MapGlobeChaseMode::Raised : (scale*distance+0.001 < diagnostics.requested_distance_m
                ? MapGlobeChaseMode::Retracted : MapGlobeChaseMode::Chase);
        diagnostics.radial_limit_m = permitted;
        return publishExterior(chase,0.0);
    }
    walking.clearChaseTransition();
    diagnostics.mode = MapGlobeChaseMode::Cockpit;
    return publish(chase);
}

bool poseChanged(const aowis::physics::BodyState &a, const aowis::physics::BodyState &b)
{
    double (*const distance)(aowis::physics::Vector, aowis::physics::Vector) = [](aowis::physics::Vector x, aowis::physics::Vector y) {
        return std::hypot(x.x-y.x, x.y-y.y, x.z-y.z);
    };
    return distance(a.center,b.center) > 1e-5 || distance(a.axisX,b.axisX) > 1e-6 ||
        distance(a.axisY,b.axisY) > 1e-6 || distance(a.axisZ,b.axisZ) > 1e-6;
}
}

struct MapGlobeTerrainPhysics::Impl
{
    explicit Impl(const MapGlobePhysicsFrame &local_frame) : frame(local_frame) {}
    MapGlobePhysicsFrame frame;
    aowis::physics::World world;
    MapGlobeTerrainBodyCache cache;
    // Stable placement IDs map to bodies owned by this particular world.
    // Zero remembers an unsuccessful creation until the vehicle leaves range
    // or the world is rebuilt, avoiding a warning/retry on every tick.
    std::unordered_map<std::uint64_t, aowis::physics::World::Body> vehicle_bodies;
    aowis::physics::World::Character character = 0;
    std::map<int, aowis::physics::World::Character> companions; // by id
    bool check_spawn_height = true;
};
#else
struct MapGlobeTerrainPhysics::Impl {};
#endif

MapGlobeTerrainPhysics::MapGlobeTerrainPhysics() = default;
MapGlobeTerrainPhysics::~MapGlobeTerrainPhysics() = default;

bool MapGlobeTerrainPhysics::sync(const MapGlobeSurfacePreparation &surface, const MapGlobeEyePose &eye)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    const bool previously_ready = this->coverage_ready;
    this->coverage_ready = false;
    if (!eye.ground_walk)
    {
        reset();
        return false;
    }
    const aowis::physics::Vector ecef{eye.eye.x, eye.eye.y, eye.eye.z};
    double lon = 0.0, lat = 0.0;
    if (!std::isfinite(ecef.x) || !std::isfinite(ecef.y) || !std::isfinite(ecef.z)
        || !GeoWgs84Ellipsoid::ecefToGeodetic(eye.eye, &lon, &lat)
        || !std::isfinite(lon) || !std::isfinite(lat)
        || std::abs(lat) > GeoWebMercator::MaximumLatitude)
    {
        reset();
        return false;
    }
    if (this->initialization_failed)
        return false;
    if (this->impl)
    {
        const aowis::physics::Vector local = this->impl->frame.toLocal(ecef);
        if (std::hypot(local.x, local.y, local.z) > PhysicsFrameRadiusM)
        {
            this->impl.reset();
            // Whoever is falling lies where he is.
            for (std::pair<const int, Fall> &own : this->falls)
                own.second.ragdoll = 0;
        }
    }
    if (surface.windowDirty())
    {
        // Old render-origin geometry must never be exported. Retain the
        // physics frame but drop its terrain bodies until the window is valid.
        if (this->impl)
            this->impl->cache.clear(this->impl->world);
        parkVehicles();
        return false;
    }

    const std::optional<MapGlobeWalkCoverage> coverage = MapGlobeWalkCoverage::fromMercator(
        GeoWebMercator::lonToTileX(lon, 0), GeoWebMercator::latToTileY(lat, 0),
        GeoWebMercator::metersPerPixel(lat, 0) * GeoWebMercator::TileSize);
    if (!coverage)
    {
        reset();
        return false;
    }
    struct Candidate { MapGlobeTerrainBodyCache::Tile tile; double distance; };
    std::vector<Candidate> nearby;
    std::size_t around = 0; // of them, where he is
    const QVector<MapGlobeSurfaceTile> &tiles = surface.windowTiles();
    bool terrain_ready = !surface.terrainRepository() || surface.terrainLevels().enabled();
    for (qsizetype i = 0; i < tiles.size(); ++i)
    {
        const MapGlobeSurfaceTile &tile = tiles.at(i);
        if (!tile.physics_coverage || tile.is_cap)
            continue;
        const double distance = coverage->distanceM(tile.zoom, tile.tile_x, tile.tile_y);
        // Further along his way: welcome as soon as it is complete, but nobody waits for it.
        const bool ahead = std::isfinite(distance) && !coverage->intersects(tile.zoom, tile.tile_x, tile.tile_y);
        // Coarse stand-ins and temporary flat patches may collide, but
        // dynamic motion should wait for the real DEM where one is expected.
        const bool relief = tile.terrain_key.isEmpty() || (tile.terrain_mesh_applied && tile.terrain_mesh_has_relief);
        if (ahead && (tile.collision_revision == 0 || !relief))
            continue;
        if (tile.collision_revision == 0 || !std::isfinite(distance))
        {
            terrain_ready = false;
            continue;
        }
        if (!relief)
            terrain_ready = false;
        around += ahead ? 0 : 1;
        nearby.push_back({{MapGlobeSurfaceScene::positionKey(tile.zoom, tile.tile_x, tile.tile_y),
                           tile.collision_revision, std::size_t(i)}, distance});
    }
    std::sort(nearby.begin(), nearby.end(),
        [](const Candidate &a, const Candidate &b) {
            return a.distance != b.distance ? a.distance < b.distance : a.tile.key < b.tile.key;
        });
    if (around > MapGlobeTerrainBodyCache::MaximumBodies)
        terrain_ready = false;
    std::vector<MapGlobeTerrainBodyCache::Tile> desired;
    desired.reserve(std::min(nearby.size(), MapGlobeTerrainBodyCache::MaximumBodies));
    for (const Candidate &candidate : nearby)
    {
        if (desired.size() == MapGlobeTerrainBodyCache::MaximumBodies)
            break;
        desired.push_back(candidate.tile);
    }

    if (!this->impl && !desired.empty())
    {
        const std::optional<MapGlobePhysicsFrame> frame = MapGlobePhysicsFrame::fromEcefOrigin(ecef, lon, lat);
        if (!frame)
            return false;
        try
        {
            this->impl = std::make_unique<Impl>(*frame);
        }
        catch (const std::exception &error)
        {
            qWarning() << "Globe terrain physics initialization failed:" << error.what();
            this->initialization_failed = true;
            return false;
        }
    }
    if (!this->impl)
        return false;
    const std::uint64_t body_generation = this->impl->cache.bodyGeneration();
    std::size_t solid = around;
    const bool pending = this->impl->cache.sync(this->impl->world, desired, [&](std::size_t index) {
        return surface.collisionMeshForWindowTile(qsizetype(index), this->impl->frame);
    }, &solid);
    this->coverage_ready = terrain_ready && around > 0 && solid == around;
    if (!previously_ready || !this->coverage_ready ||
        body_generation != this->impl->cache.bodyGeneration())
        this->impl->check_spawn_height = true;
    if (!this->coverage_ready)
        parkVehicles();
    else if (!previously_ready || body_generation != this->impl->cache.bodyGeneration())
        raiseBuriedCompanions(surface);
    return pending;
#else
    (void)surface;
    (void)eye;
    return false;
#endif
}

bool MapGlobeTerrainPhysics::enabled()
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    return true;
#else
    return false;
#endif
}

MapGlobeWalkingStep MapGlobeTerrainPhysics::advanceWalking(
    const MapGlobeSurfacePreparation &surface, MapGlobeWalking &walking,
    double right, double forward, double seconds, bool running)
{
    steerCompanions(surface, walking, seconds);
    const MapGlobeWalkingStep step = advancePlayer(surface, walking, right, forward, seconds, running);
    followCompanions();
    return step;
}

bool MapGlobeTerrainPhysics::callCompanion(const QString &model)
{
    if (!enabled() || this->player_companions.size() >= MaximumCompanions)
        return false;
    Companion companion;
    companion.id = this->next_companion_id++;
    companion.model = model;
    this->player_companions.push_back(companion);
    this->companion_minds.emplace_back();
    return true;
}

int MapGlobeTerrainPhysics::addCompanion(const QString &model, const GeoWgs84Ellipsoid::EcefPositionD &feet, const QString &variant)
{
    if (!std::isfinite(feet.x) || !std::isfinite(feet.y) || !std::isfinite(feet.z))
        return 0;
    if (this->player_companions.size() >= MaximumCompanions)
    {
        // Somebody left behind far away, whom nobody sees, makes room.
        constexpr double ForgottenM = 500.0;
        int farthest = 0;
        double most = ForgottenM;
        for (const Companion &one : this->player_companions)
        {
            const double distance = std::hypot(one.feet.x - feet.x, one.feet.y - feet.y, one.feet.z - feet.z);
            if (one.behaviour != Companion::Behaviour::Follow && distance > most)
            {
                most = distance;
                farthest = one.id;
            }
        }
        if (farthest == 0 || !dismissCompanion(farthest))
            return 0;
    }
    if (!callCompanion(model))
        return 0;
    Companion &own = this->player_companions.back();
    own.place = Companion::Place::OnFoot;
    own.behaviour = Companion::Behaviour::Stand;
    own.feet = own.home = feet;
    own.arrivals = 1;
    own.variant = variant;
    return own.id;
}

bool MapGlobeTerrainPhysics::setCompanionBehaviour(int id, Companion::Behaviour behaviour)
{
    for (std::size_t i = 0; i < this->player_companions.size(); ++i)
    {
        Companion &own = this->player_companions[i];
        if (own.id != id)
            continue;
        if (own.place == Companion::Place::Riding && behaviour != Companion::Behaviour::Follow)
            return false;
        own.behaviour = behaviour;
        own.home = own.feet;
        own.looks_at.reset();
        this->companion_minds[i].mind.reset();
        this->companion_minds[i].stroller = MapGlobeStroller(unsigned(id));
        return true;
    }
    return false;
}

bool MapGlobeTerrainPhysics::carryCompanion(int id, const GeoWgs84Ellipsoid::EcefPositionD &feet)
{
    for (Companion &own : this->player_companions)
        if (own.id == id && own.place == Companion::Place::OnFoot && !this->falls.contains(id) && std::isfinite(feet.x) && std::isfinite(feet.y) && std::isfinite(feet.z))
        {
            own.carried = true;
            own.feet = feet;
            return true;
        }
    return false;
}

void MapGlobeTerrainPhysics::releaseCompanion(int id, bool stays)
{
    for (Companion &own : this->player_companions)
        if (own.id == id)
            own.carried = false;
    if (stays)
        setCompanionBehaviour(id, Companion::Behaviour::Stand);
}

bool MapGlobeTerrainPhysics::personFits(const GeoWgs84Ellipsoid::EcefPositionD &feet) const
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    constexpr double RadiusM = 0.25;
    if (!this->impl)
        return true;
    const aowis::physics::Vector at = this->impl->frame.toLocal({feet.x, feet.y, feet.z});
    return this->impl->world.standingRoom(at, RadiusM, MapGlobeWalking::StandingHeightM);
#else
    (void)feet;
    return true;
#endif
}

bool MapGlobeTerrainPhysics::dismissCompanion(int id)
{
    for (std::size_t i = 0; i < this->player_companions.size(); ++i)
        if (this->player_companions[i].id == id)
        {
            removeCompanionBody(id);
            this->player_companions.erase(this->player_companions.begin() + std::ptrdiff_t(i));
            this->companion_minds.erase(this->companion_minds.begin() + std::ptrdiff_t(i));
            return true;
        }
    return false;
}

int MapGlobeTerrainPhysics::companionInReach(const MapGlobeWalking &walking) const
{
    constexpr double ReachM = 2.4;
    constexpr double AsideDeg = 38.0;
    if (drivingVehicle() || walking.drivingVehicle() || walking.boardingVehicle() || walking.falling())
        return 0;
    const GeoWgs84Ellipsoid::EcefPositionD player = walking.feetPosition();
    const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(
        walking.longitudeDeg(), walking.latitudeDeg(), walking.groundHeightM());
    int result = 0;
    double best = AsideDeg;
    for (const Companion &one : this->player_companions)
    {
        if (one.place != Companion::Place::OnFoot || this->falls.contains(one.id))
            continue;
        const QVector3D away(float(one.feet.x - player.x), float(one.feet.y - player.y), float(one.feet.z - player.z));
        const double east = double(QVector3D::dotProduct(away, frame.east)), north = double(QVector3D::dotProduct(away, frame.north));
        if (std::hypot(east, north) > ReachM || std::abs(double(QVector3D::dotProduct(away, frame.up))) > 1.6)
            continue;
        const double aside = std::abs(std::remainder(std::atan2(east, north) * 180.0 / std::numbers::pi - walking.headingDeg(), 360.0));
        if (aside < best)
        {
            best = aside;
            result = one.id;
        }
    }
    return result;
}

bool MapGlobeTerrainPhysics::dismissCompanion()
{
    return !this->player_companions.empty() && dismissCompanion(this->player_companions.back().id);
}

void MapGlobeTerrainPhysics::dismissCompanions()
{
    while (dismissCompanion())
        continue;
}

void MapGlobeTerrainPhysics::removeCompanionBody(int id)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    if (const std::map<int, Fall>::iterator fall = this->falls.find(id); fall != this->falls.end())
    {
        if (this->impl && fall->second.ragdoll != 0)
            this->impl->world.removeRagdoll(fall->second.ragdoll);
        this->falls.erase(fall);
    }
    if (!this->impl)
        return;
    const std::map<int, aowis::physics::World::Character>::iterator body = this->impl->companions.find(id);
    if (body == this->impl->companions.end())
        return;
    this->impl->world.removeCharacter(body->second);
    this->impl->companions.erase(body);
#else
    (void)id;
#endif
}

bool MapGlobeTerrainPhysics::placeCompanion(std::size_t index, const MapGlobeSurfacePreparation &surface,
                                            const MapGlobeWalking &walking)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using aowis::physics::Vector;
    const double distance_m = this->companion_minds[index].distance_m;
    const GeoWgs84Ellipsoid::EcefPositionD at = walking.feetPosition();
    const Vector player = this->impl->frame.toLocal({at.x, at.y, at.z});
    // Beside the player if near, else behind him; where nothing is between
    // and nobody else stands.
    const std::array<double, 7> near_angles{40.0, -40.0, 90.0, -90.0, 135.0, -135.0, 180.0};
    const std::array<double, 7> far_angles{180.0, 150.0, -150.0, 120.0, -120.0, 90.0, -90.0};
    for (const double share : {1.0, 1.45, 1.9, 0.6, 0.0})
        for (const double angle : distance_m < 4.0 ? near_angles : far_angles)
        {
            const double direction = (walking.headingDeg() + angle) * std::numbers::pi / 180.0;
            CoordinateWGS84 place;
            if (!GeoWgs84Ellipsoid::offsetGeodetic(walking.longitudeDeg(), walking.latitudeDeg(),
                                                  share * distance_m * std::sin(direction), share * distance_m * std::cos(direction),
                                                  &place.longitude_deg, &place.latitude_deg))
                continue;
            double height = 0.0;
            constexpr double ray_start = 9000.0 * MapModel::MaxView3dVerticalExaggeration + 1000.0;
            const MapGlobeSurfacePreparation::DrawnSurfaceHeight kind = surface.drawnSurfaceHeightAt(place, ray_start, &height);
            if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Unknown || !std::isfinite(height))
                continue;
            if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Flat)
                height = 0.0;
            const GeoWgs84Ellipsoid::EcefPositionD ecef = GeoWgs84Ellipsoid::geodeticToEcefD(
                place.longitude_deg, place.latitude_deg, height + 0.05);
            const Vector feet = this->impl->frame.toLocal({ecef.x, ecef.y, ecef.z});
            if (share > 0.0 && this->impl->world.cameraCastFraction({player.x, player.y + 1.2, player.z},
                                                                   {feet.x, feet.y + 1.2, feet.z}, 0.35) < 1.0)
                continue;
            const bool taken = std::any_of(this->player_companions.begin(), this->player_companions.end(), [&](const Companion &other)
            {
                return &other != &this->player_companions[index] && other.place == Companion::Place::OnFoot
                    && std::hypot(other.feet.x - ecef.x, other.feet.y - ecef.y, other.feet.z - ecef.z) < 0.9;
            });
            if (share > 0.0 && taken)
                continue;
            const aowis::physics::World::Character body = this->impl->world.addCharacter(feet);
            if (body == 0)
                return false;
            Companion &own = this->player_companions[index];
            removeCompanionBody(own.id);
            this->impl->companions[own.id] = body;
            this->companion_minds[index].mind.reset();
            own.place = Companion::Place::OnFoot;
            own.feet = ecef;
            own.crouched = false;
            own.stance = MapGlobeStance::Upright;
            ++own.arrivals;
            return true;
        }
#else
    (void)index;
    (void)surface;
    (void)walking;
#endif
    return false;
}

void MapGlobeTerrainPhysics::steerCompanions(const MapGlobeSurfacePreparation &surface, const MapGlobeWalking &walking,
                                             double seconds)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    if (!this->impl || !this->coverage_ready || surface.windowDirty())
        return;
#endif
    for (std::size_t i = 0; i < this->player_companions.size(); ++i)
        steerCompanion(i, surface, walking, seconds);
}

#ifdef AOWIS_RENDER_HAS_PHYSICS
namespace
{
// What somebody can do where he is: down at once, up again only where there is
// room, as far as there is.
struct FittingStance
{
    MapGlobeStance stance;
    bool crouched;
};

FittingStance fitStance(aowis::physics::World &world, aowis::physics::World::Character body, MapGlobeStance wanted,
                        bool crouch, MapGlobeStance current)
{
    if (wanted != MapGlobeStance::Upright)
        return {world.setCharacterHeight(body, wanted == MapGlobeStance::Prone ? MapGlobeWalking::ProneHeightM
                                                                              : MapGlobeWalking::AllFoursHeightM) ? wanted : current, false};
    if (!crouch && world.setCharacterHeight(body, MapGlobeWalking::StandingHeightM))
        return {wanted, false};
    if (current == MapGlobeStance::Upright || world.setCharacterHeight(body, MapGlobeWalking::CrouchingHeightM))
    {
        if (crouch)
            world.setCharacterHeight(body, MapGlobeWalking::CrouchingHeightM);
        return {wanted, true};
    }
    if (current == MapGlobeStance::Prone && world.setCharacterHeight(body, MapGlobeWalking::AllFoursHeightM))
        return {MapGlobeStance::AllFours, false};
    return {current, false};
}
}
#endif

void MapGlobeTerrainPhysics::steerCompanion(std::size_t index, const MapGlobeSurfacePreparation &surface,
                                            const MapGlobeWalking &walking, double seconds)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using aowis::physics::Vector;
    Companion &own = this->player_companions[index];
    CompanionMind &own_mind = this->companion_minds[index];
    if (advanceCompanionFall(index, surface, seconds))
        return;
    if (own.carried)
    {
        removeCompanionBody(own.id);
        own.looks_at.reset();
        own.airborne = own.crouched = false;
        own.stance = MapGlobeStance::Upright;
        return;
    }
    if (own.behaviour != Companion::Behaviour::Follow)
    {
        steerResident(index, surface, walking, seconds);
        return;
    }
    const bool driving = drivingVehicle() || walking.drivingVehicle();
    // The best free seat; those who have been there longest choose first and everybody keeps his.
    if (driving && own.place != Companion::Place::Riding)
    {
        own.seat = 0;
        while (std::any_of(this->player_companions.begin(), this->player_companions.end(), [&own](const Companion &other)
            { return other.place == Companion::Place::Riding && other.seat == own.seat; }))
            ++own.seat;
    }
    if (driving && own.seat < mapGlobePassengerSeats(this->occupied_kind).size())
    {
        removeCompanionBody(own.id);
        own.place = Companion::Place::Riding;
        own.crouched = own.airborne = false;
        own.stance = MapGlobeStance::Upright;
        own_mind.distance_m = 1.6;
        return;
    }
    if (own.place != Companion::Place::OnFoot)
    {
        own.place = Companion::Place::Away;
        if (driving || !this->walking_started || !placeCompanion(index, surface, walking))
            return;
    }
    else if (!this->impl->companions.contains(own.id))
    {
        // The physics world was rebuilt around the player.
        const Vector feet = this->impl->frame.toLocal({own.feet.x, own.feet.y, own.feet.z});
        const aowis::physics::World::Character body = this->impl->world.addCharacter({feet.x, feet.y + 0.05, feet.z});
        own_mind.mind.reset();
        if (body == 0)
            return;
        this->impl->companions[own.id] = body;
    }
    const aowis::physics::World::Character body = this->impl->companions.at(own.id);
    aowis::physics::CharacterState state;
    if (!this->impl->world.characterState(body, state))
        return;
    const GeoWgs84Ellipsoid::EcefPositionD at = walking.feetPosition();
    const Vector player = this->impl->frame.toLocal({at.x, at.y, at.z});
    MapGlobeCompanion::Senses senses{{player.x, player.z, player.y}, {state.feet.x, state.feet.z, state.feet.y},
                                     walking.crouchShare() > 0.5,
                                     state.ground == aowis::physics::CharacterGroundState::InAir, int(index), {}, walking.takenStance()};
    for (const std::pair<const int, aowis::physics::World::Character> &other : this->impl->companions)
    {
        aowis::physics::CharacterState beside;
        if (other.first != own.id && this->impl->world.characterState(other.second, beside))
            senses.others.push_back({beside.feet.x, beside.feet.z, beside.feet.y});
    }
    const MapGlobeCompanion::Decision decision = own_mind.mind.advance(senses, seconds);
    if (decision.lost)
    {
        // Out of sight behind the player, and runs up from there.
        removeCompanionBody(own.id);
        own.place = Companion::Place::Away;
        own_mind.distance_m = 10.0;
        return;
    }
    // Stays down where there is no room to stand up.
    const FittingStance fitting = fitStance(this->impl->world, body, decision.stance, decision.crouch, own.stance);
    own.crouched = fitting.crouched;
    own.stance = fitting.stance;
    if (decision.jump && !own.crouched && own.stance == MapGlobeStance::Upright)
        this->impl->world.requestCharacterJump(body);
    if (own.id == this->attended_companion)
        this->impl->world.setCharacterVelocity(body, {});
    else
        this->impl->world.setCharacterVelocity(body, {decision.x_mps, 0.0, decision.y_mps});
#else
    (void)index;
    (void)surface;
    (void)walking;
    (void)seconds;
#endif
}

// Whoever has been told to stay somewhere. Far from the player he is not
// simulated, because there is no ground under him.
void MapGlobeTerrainPhysics::steerResident(std::size_t index, const MapGlobeSurfacePreparation &surface,
                                           const MapGlobeWalking &walking, double seconds)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using aowis::physics::Vector;
    constexpr double SimulatedM = 45.0;
    Companion &own = this->player_companions[index];
    own.looks_at.reset();
    own.airborne = own.crouched = false;
    own.stance = MapGlobeStance::Upright;
    const GeoWgs84Ellipsoid::EcefPositionD at = walking.feetPosition();
    const double fallen = std::hypot(own.feet.x - own.home.x, own.feet.y - own.home.y, own.feet.z - own.home.z);
    if (std::hypot(own.feet.x - at.x, own.feet.y - at.y, own.feet.z - at.z) > SimulatedM || fallen > 3.0 * MapGlobeStroller::RadiusM)
    {
        removeCompanionBody(own.id);
        if (fallen > 3.0 * MapGlobeStroller::RadiusM)
        {
            own.feet = own.home;
            ++own.arrivals;
        }
        return;
    }
    if (!this->impl->companions.contains(own.id))
    {
        CoordinateWGS84 place;
        double stored = 0.0, height = 0.0;
        if (!GeoWgs84Ellipsoid::ecefToGeodetic(own.feet, &place.longitude_deg, &place.latitude_deg, &stored))
            return;
        constexpr double ray_start = 9000.0 * MapModel::MaxView3dVerticalExaggeration + 1000.0;
        const MapGlobeSurfacePreparation::DrawnSurfaceHeight kind = surface.drawnSurfaceHeightAt(place, ray_start, &height);
        if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Unknown || !std::isfinite(height))
            return;
        // The terrain may have been drawn more finely or coarsely before.
        if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Flat)
            height = 0.0;
        const GeoWgs84Ellipsoid::EcefPositionD ecef = GeoWgs84Ellipsoid::geodeticToEcefD(
            place.longitude_deg, place.latitude_deg, std::max(stored, height) + 0.05);
        const aowis::physics::World::Character body = this->impl->world.addCharacter(this->impl->frame.toLocal({ecef.x, ecef.y, ecef.z}));
        if (body == 0)
            return;
        this->impl->companions[own.id] = body;
    }
    const aowis::physics::World::Character body = this->impl->companions.at(own.id);
    aowis::physics::CharacterState state;
    if (!this->impl->world.characterState(body, state))
        return;
    // Did he follow somebody low before?
    this->impl->world.setCharacterHeight(body, MapGlobeWalking::StandingHeightM);
    if (own.id == this->attended_companion || own.behaviour == Companion::Behaviour::Stand)
    {
        if (own.behaviour != Companion::Behaviour::Stand)
            own.looks_at = at;
        this->impl->world.setCharacterVelocity(body, {});
        return;
    }
    const Vector player = this->impl->frame.toLocal({at.x, at.y, at.z});
    const Vector home = this->impl->frame.toLocal({own.home.x, own.home.y, own.home.z});
    MapGlobeStroller::Senses senses{{state.feet.x, state.feet.z, state.feet.y}, {home.x, home.z, home.y}, {player.x, player.z, player.y}, {}};
    for (const std::pair<const int, aowis::physics::World::Character> &other : this->impl->companions)
    {
        aowis::physics::CharacterState beside;
        if (other.first != own.id && this->impl->world.characterState(other.second, beside))
            senses.others.push_back({beside.feet.x, beside.feet.z, beside.feet.y});
    }
    const MapGlobeStroller::Decision decision = this->companion_minds[index].stroller.advance(senses, seconds);
    if (decision.look)
    {
        const Vector ecef = this->impl->frame.toEcef({decision.look->x, decision.look->height, decision.look->y});
        own.looks_at = GeoWgs84Ellipsoid::EcefPositionD{ecef.x, ecef.y, ecef.z};
    }
    this->impl->world.setCharacterVelocity(body, {decision.x_mps, 0.0, decision.y_mps});
#else
    (void)index;
    (void)surface;
    (void)walking;
    (void)seconds;
#endif
}

void MapGlobeTerrainPhysics::followCompanions()
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    if (!this->impl)
        return;
    for (Companion &own : this->player_companions)
    {
        const std::map<int, aowis::physics::World::Character>::const_iterator body = this->impl->companions.find(own.id);
        aowis::physics::CharacterState state;
        if (body == this->impl->companions.end() || !this->impl->world.characterState(body->second, state))
            continue;
        const aowis::physics::Vector ecef = this->impl->frame.toEcef(state.shownFeet);
        own.feet = {ecef.x, ecef.y, ecef.z};
        own.airborne = state.ground == aowis::physics::CharacterGroundState::InAir;
        const aowis::physics::Vector normal = this->impl->frame.toEcefDirection(state.groundNormal);
        own.ground_normal = QVector3D(float(normal.x), float(normal.y), float(normal.z));
    }
#endif
}

bool MapGlobeTerrainPhysics::followPlayer(MapGlobeWalking &walking, const aowis::physics::Vector &feet, double seconds)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using aowis::physics::Vector;
    if (!walking.followCamera())
        return false;
    // Keep terrain and vehicles out of the line from the player's back
    // to the camera; the player's own capsule is not part of the query.
    constexpr double radius = 0.18;
    const GeoWgs84Ellipsoid::EcefPositionD pivot = walking.followPivot();
    const QVector3D direction = walking.followDirection();
    // It may have to stand back behind somebody.
    const double distance = walking.followRequestedDistanceM() + 2.0;
    const Vector start = this->impl->frame.toLocal({pivot.x, pivot.y, pivot.z});
    const Vector end = this->impl->frame.toLocal({pivot.x - distance * direction.x(), pivot.y - distance * direction.y(),
                                                  pivot.z - distance * direction.z()});
    double permitted = distance * this->impl->world.cameraCastFraction(start, end, radius);
    if (walking.fallView())
    {
        // Who lies against a vehicle has something in front of his nose, which
        // does not mean that there is anything between him and the camera.
        constexpr double NearestM = 1.7;
        const double beyond = NearestM / distance;
        if (permitted < NearestM)
            permitted = NearestM + (distance - NearestM) * this->impl->world.cameraCastFraction(
                {std::lerp(start.x, end.x, beyond), std::lerp(start.y, end.y, beyond), std::lerp(start.z, end.z, beyond)}, end, radius);
    }
    const MapGlobeCameraClearance::Point origin{start.x, start.y, start.z};
    const MapGlobeCameraClearance::Point backwards{(end.x - start.x) / distance, (end.y - start.y) / distance,
                                                   (end.z - start.z) / distance};
    const std::optional<MapGlobeCameraClearance::Range> own = MapGlobeCameraClearance::range(origin, backwards,
        MapGlobeCameraClearance::body({feet.x, feet.y, feet.z},
            walking.falling() || walking.posture().low() > 0.5 ? MapGlobeStance::AllFours : MapGlobeStance::Upright, walking.crouchShare() > 0.5));
    return walking.resolveFollowDistance(permitted, seconds,
        peopleInTheWay(this->impl->frame, this->player_companions, origin, backwards),
        own && own->from < 0.0 ? own->to : 0.0);
#else
    (void)walking;
    (void)feet;
    (void)seconds;
    return false;
#endif
}

const MapGlobeTerrainPhysics::Fallen *MapGlobeTerrainPhysics::fallen(int person) const
{
    const std::map<int, Fall>::const_iterator own = this->falls.find(person);
    return own == this->falls.end() ? nullptr : &own->second.shown;
}

#ifdef AOWIS_RENDER_HAS_PHYSICS
namespace
{
// The drawn ground at a place, ECEF.
std::optional<aowis::physics::Vector> groundAt(const MapGlobeSurfacePreparation &surface, const aowis::physics::Vector &ecef)
{
    CoordinateWGS84 place;
    double height = 0.0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(GeoWgs84Ellipsoid::EcefPositionD{ecef.x, ecef.y, ecef.z}, &place.longitude_deg, &place.latitude_deg))
        return std::nullopt;
    constexpr double ray_start = 9000.0 * MapModel::MaxView3dVerticalExaggeration + 1000.0;
    const MapGlobeSurfacePreparation::DrawnSurfaceHeight kind = surface.drawnSurfaceHeightAt(place, ray_start, &height);
    if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Unknown || !std::isfinite(height))
        return std::nullopt;
    if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Flat)
        height = 0.0;
    const GeoWgs84Ellipsoid::EcefPositionD result = GeoWgs84Ellipsoid::geodeticToEcefD(place.longitude_deg, place.latitude_deg, height);
    return aowis::physics::Vector{result.x, result.y, result.z};
}

aowis::physics::Vector vectorOf(const QVector3D &v)
{
    return {double(v.x()), double(v.y()), double(v.z())};
}

GeoWgs84Ellipsoid::LocalFrame frameAt(const aowis::physics::Vector &ecef)
{
    double longitude = 0.0, latitude = 0.0;
    GeoWgs84Ellipsoid::ecefToGeodetic(GeoWgs84Ellipsoid::EcefPositionD{ecef.x, ecef.y, ecef.z}, &longitude, &latitude);
    return GeoWgs84Ellipsoid::localFrameAtGeodetic(longitude, latitude, 0.0);
}

double speedOf(const aowis::physics::Vector &v)
{
    return std::hypot(v.x, v.y, v.z);
}
}
#endif

bool MapGlobeTerrainPhysics::beginFall(int person, const aowis::physics::Vector &feet_ecef, double heading_deg,
                                       const aowis::physics::Vector &velocity, std::uint64_t through)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using namespace MapGlobeBoarding;
    using aowis::physics::BodyState;
    using aowis::physics::RagdollPart;
    if (!this->impl || this->falls.contains(person))
        return false;
    const MapGlobePhysicsFrame &world = this->impl->frame;
    MapGlobeCharacterRagdoll::Parts parts = this->figure_parts ? this->figure_parts(person) : MapGlobeCharacterRagdoll::Parts();
    if (!parts.empty())
        for (RagdollPart &part : parts)
        {
            BodyState &pose = part.pose;
            pose.center = world.toLocal(pose.center);
            for (Vector *const axis : {&pose.axisX, &pose.axisY, &pose.axisZ})
                *axis = world.projectDirection(*axis);
        }
    else
    {
        parts = MapGlobeCharacterRagdoll::standing();
        const GeoWgs84Ellipsoid::LocalFrame frame = frameAt(feet_ecef);
        const float heading = float(heading_deg * std::numbers::pi / 180.0);
        const Vector right = world.projectDirection(vectorOf(frame.east * std::cos(heading) - frame.north * std::sin(heading)));
        const Vector back = world.projectDirection(vectorOf(-frame.east * std::sin(heading) - frame.north * std::cos(heading)));
        const Vector up = world.projectDirection(vectorOf(frame.up));
        const Vector feet = world.toLocal(feet_ecef);
        const std::function<Vector(const Vector &)> turned = [&](const Vector &v)
        {
            return Vector{v.x * right.x + v.y * up.x + v.z * back.x, v.x * right.y + v.y * up.y + v.z * back.y, v.x * right.z + v.y * up.z + v.z * back.z};
        };
        for (RagdollPart &part : parts)
        {
            const Vector at = turned(part.pose.center);
            part.pose.center = {feet.x + at.x, feet.y + at.y, feet.z + at.z};
            part.pose.axisX = turned(part.pose.axisX);
            part.pose.axisY = turned(part.pose.axisY);
            part.pose.axisZ = turned(part.pose.axisZ);
        }
    }
    const double share = std::min(1.0, 40.0 / std::max(1.0, speedOf(velocity)));
    for (RagdollPart &part : parts)
    {
        part.pose.linearVelocity = {share * velocity.x, share * velocity.y, share * velocity.z};
        part.pose.angularVelocity = {};
    }
    Fall fall;
    fall.ragdoll = this->impl->world.addRagdoll(parts, through);
    if (fall.ragdoll == 0)
        return false;
    fall.shown.heading_deg = heading_deg;
    readFall(fall, 0.0);
    this->falls.insert_or_assign(person, std::move(fall));
    return true;
#else
    (void)person;
    (void)feet_ecef;
    (void)heading_deg;
    (void)velocity;
    (void)through;
    return false;
#endif
}

// Where he is now. The point that the camera goes by lags behind a little, more
// so upwards: a body that is thrown about does not shake the view.
void MapGlobeTerrainPhysics::readFall(Fall &fall, double seconds)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using namespace MapGlobeBoarding;
    using aowis::physics::BodyState;
    std::vector<BodyState> parts;
    if (fall.ragdoll == 0 || !this->impl || !this->impl->world.ragdollState(fall.ragdoll, parts))
        return;
    const MapGlobePhysicsFrame &world = this->impl->frame;
    double fastest = 0.0, lowest = parts.front().center.y;
    for (BodyState &part : parts)
    {
        fastest = std::max(fastest, speedOf(part.linearVelocity));
        lowest = std::min(lowest, part.center.y);
        part.center = world.toEcef(part.center);
        for (Vector *const axis : {&part.axisX, &part.axisY, &part.axisZ, &part.linearVelocity, &part.angularVelocity})
            *axis = world.toEcefDirection(*axis);
    }
    const Vector hips = world.toLocal(parts.front().center);
    const double below = hips.y - lowest + 0.05;
    if (seconds <= 0.0 && fall.shown.parts.empty())
    {
        fall.middle = parts.front().center;
        fall.low_m = below;
    }
    else
    {
        const Vector shown = world.toLocal(fall.middle);
        const double across = 1.0 - std::exp(-14.0 * seconds), upwards = 1.0 - std::exp(-8.0 * seconds);
        fall.middle = world.toEcef({shown.x + across * (hips.x - shown.x), shown.y + upwards * (hips.y - shown.y),
                                    shown.z + across * (hips.z - shown.z)});
        fall.low_m += (below - fall.low_m) * upwards;
    }
    const Vector middle = world.toLocal(fall.middle);
    const Vector feet = world.toEcef({middle.x, middle.y - fall.low_m, middle.z});
    fall.shown.feet = {feet.x, feet.y, feet.z};
    fall.shown.parts = std::move(parts);
    fall.still_seconds = fastest < 0.35 ? fall.still_seconds + seconds : 0.0;
#else
    (void)fall;
    (void)seconds;
#endif
}

bool MapGlobeTerrainPhysics::advanceFall(Fall &fall, const MapGlobeSurfacePreparation &surface, bool rise, double seconds)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using namespace MapGlobeBoarding;
    constexpr double StillS = 0.35;
    constexpr double LongestS = 6.0; // down a mountain
    constexpr double RollOverS = 0.9;
    fall.seconds += seconds;
    Fallen &shown = fall.shown;
    if (shown.rising >= 0.0)
    {
        shown.rising = std::min(1.0, shown.rising + seconds / RollOverS);
        return shown.rising >= 1.0;
    }
    shown.may_rise = fall.still_seconds >= StillS || fall.seconds >= LongestS;
    const Vector hips = shown.parts.front().center;
    const std::optional<Vector> ground = groundAt(surface, hips);
    shown.ground.reset();
    if (!ground)
        return false;
    // The slope he rolls over, later the one he gets up from.
    const GeoWgs84Ellipsoid::LocalFrame frame = frameAt(hips);
    constexpr double ReachM = 0.5;
    const Vector side = vectorOf(frame.east), ahead = vectorOf(frame.north);
    const std::optional<Vector> eastern = groundAt(surface, {hips.x + ReachM * side.x, hips.y + ReachM * side.y, hips.z + ReachM * side.z});
    const std::optional<Vector> northern = groundAt(surface, {hips.x + ReachM * ahead.x, hips.y + ReachM * ahead.y, hips.z + ReachM * ahead.z});
    shown.ground = GeoWgs84Ellipsoid::EcefPositionD{ground->x, ground->y, ground->z};
    shown.ground_normal = frame.up;
    if (eastern && northern)
    {
        const Vector a = subtract(*eastern, *ground), b = subtract(*northern, *ground);
        const QVector3D normal = QVector3D::crossProduct(QVector3D(float(a.x), float(a.y), float(a.z)), QVector3D(float(b.x), float(b.y), float(b.z)));
        if (normal.lengthSquared() > 1.0e-8f)
            shown.ground_normal = normal.normalized();
    }
    const MapGlobePhysicsFrame &world = this->impl->frame;
    // The world was built anew around him, or he got through the ground.
    const bool lost = fall.ragdoll == 0 || world.toLocal(hips).y < world.toLocal(*ground).y - 1.0;
    if (!lost && (!rise || !shown.may_rise))
        return false;
    // Flat on his belly, his head where it is now.
    const Vector along = subtract(shown.parts[MapGlobeCharacterRagdoll::Head].center, hips);
    const double east = dot(along, vectorOf(frame.east)), north = dot(along, vectorOf(frame.north));
    if (std::hypot(east, north) > 0.15)
        shown.heading_deg = std::atan2(east, north) * 180.0 / std::numbers::pi;
    // As near as he can stand up.
    Vector place = *ground;
    const std::function<bool(const Vector &)> room = [&](const Vector &at)
    {
        const Vector feet = world.toLocal(at);
        return this->impl->world.standingRoom({feet.x, feet.y + 0.05, feet.z}, 0.37, MapGlobeWalking::StandingHeightM);
    };
    if (!room(place))
        for (double away = 0.25; away < 3.1; away += 0.25)
        {
            bool found = false;
            for (int direction = 0; direction < 16 && !found; ++direction)
            {
                const double angle = direction * std::numbers::pi / 8.0;
                const Vector e = vectorOf(frame.east * float(away * std::sin(angle))), n = vectorOf(frame.north * float(away * std::cos(angle)));
                const std::optional<Vector> there = groundAt(surface, {hips.x + e.x + n.x, hips.y + e.y + n.y, hips.z + e.z + n.z});
                if ((found = there && room(*there)))
                    place = *there;
            }
            if (found)
                break;
        }
    shown.feet = {place.x, place.y, place.z};
    shown.ground = shown.feet;
    if (fall.ragdoll != 0)
        this->impl->world.removeRagdoll(fall.ragdoll);
    fall.ragdoll = 0;
    shown.rising = 0.0;
    shown.may_rise = false;
    return false;
#else
    (void)fall;
    (void)surface;
    (void)rise;
    (void)seconds;
    return true;
#endif
}

void MapGlobeTerrainPhysics::fallFromVehicle(MapGlobeWalking &walking)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using namespace MapGlobeBoarding;
    const std::uint64_t bike = this->impl->vehicle_bodies.at(this->occupied_vehicle_id);
    aowis::physics::VehicleCrash crash;
    aowis::physics::BodyState body;
    if (!this->impl->world.vehicleCrash(bike, crash) || !this->impl->world.bodyState(bike, body))
        return;
    // He goes on as he was going; the bike takes him along only a little.
    constexpr double TakenAlong = 0.3;
    const Vector change = subtract(crash.velocityAfter, crash.velocityBefore);
    const Vector velocity{crash.velocityBefore.x + TakenAlong * change.x,
                          crash.velocityBefore.y + TakenAlong * change.y + std::min(1.5, 0.12 * speedOf(change)),
                          crash.velocityBefore.z + TakenAlong * change.z};
    const Vector feet = this->impl->frame.toEcef({body.center.x, body.center.y - 0.4, body.center.z});
    const Vector ahead = this->impl->frame.toEcefDirection({-body.axisZ.x, -body.axisZ.y, -body.axisZ.z});
    const GeoWgs84Ellipsoid::LocalFrame frame = frameAt(feet);
    const double heading = std::atan2(dot(ahead, vectorOf(frame.east)), dot(ahead, vectorOf(frame.north))) * 180.0 / std::numbers::pi;
    if (!beginFall(Player, feet, heading, velocity, bike))
        return;
    // Whoever sits behind him as well.
    for (Companion &own : this->player_companions)
        if (own.place == Companion::Place::Riding && beginFall(own.id, feet, heading, velocity, bike))
        {
            own.place = Companion::Place::OnFoot;
            own.feet = this->falls.at(own.id).shown.feet;
        }
    this->occupied_vehicle_id = 0;
    this->occupied_bounds = {};
    this->occupied_kind = MapGlobeVehicleKind::Sherp;
    this->figure_visible = false;
    this->leaving_seconds = 0.0;
    this->ready_to_leave = false;
    this->walking_started = true;
    this->chase_diagnostics = {};
    const Fall &fall = this->falls.at(Player);
    walking.beginFall(fall.shown.feet, fall.low_m + FallPivotAboveHipsM);
#else
    (void)walking;
#endif
}

void MapGlobeTerrainPhysics::knockOver(MapGlobeWalking &walking)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using namespace MapGlobeBoarding;
    // The vehicle pushes on by itself from there.
    constexpr double TakenAlong = 0.55;
    for (const aowis::physics::CharacterHit &hit : this->impl->world.takeCharacterHits())
    {
        const Vector velocity{hit.characterVelocity.x + TakenAlong * (hit.vehicleVelocity.x - hit.characterVelocity.x),
                              hit.characterVelocity.y + std::min(2.5, 0.14 * speedOf(hit.vehicleVelocity)),
                              hit.characterVelocity.z + TakenAlong * (hit.vehicleVelocity.z - hit.characterVelocity.z)};
        aowis::physics::CharacterState state;
        if (!this->impl->world.characterState(hit.character, state))
            continue;
        const Vector feet = this->impl->frame.toEcef(state.shownFeet);
        if (hit.character == this->impl->character)
        {
            if (this->boarding || walking.boardingVehicle() || walking.drivingVehicle()
                || !beginFall(Player, feet, walking.headingDeg(), velocity, 0))
                continue;
            this->impl->world.removeCharacter(this->impl->character);
            this->impl->character = 0;
            const Fall &fall = this->falls.at(Player);
            walking.beginFall(fall.shown.feet, fall.low_m + FallPivotAboveHipsM);
            continue;
        }
        for (const Companion &own : this->player_companions)
        {
            const std::map<int, aowis::physics::World::Character>::const_iterator body = this->impl->companions.find(own.id);
            if (body == this->impl->companions.end() || body->second != hit.character)
                continue;
            if (beginFall(own.id, feet, 0.0, velocity, 0))
            {
                this->impl->world.removeCharacter(body->second);
                this->impl->companions.erase(body);
            }
            break;
        }
    }
#else
    (void)walking;
#endif
}

MapGlobeWalkingStep MapGlobeTerrainPhysics::advancePlayerFall(const MapGlobeSurfacePreparation &surface, MapGlobeWalking &walking,
                                                              bool keys, double seconds)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using namespace MapGlobeBoarding;
    using Step = MapGlobeWalkingStep;
    Fall &fall = this->falls.at(Player);
    walking.takeJumpRequest();
    this->player_jump_in_s = 0.0;
    parkVehicles();
    if (!this->impl->world.advance(seconds))
        return Step::Waiting;
    readFall(fall, seconds);
    // A key that is still held from before does not count.
    if (!fall.shown.may_rise)
        fall.released = false;
    else if (!keys)
        fall.released = true;
    const bool done = advanceFall(fall, surface, keys && fall.released, seconds);
    const Fallen &shown = fall.shown;
    const MapGlobePhysicsFrame &world = this->impl->frame;
    Vector feet = world.toLocal({shown.feet.x, shown.feet.y, shown.feet.z});
    double pivot = fall.low_m + FallPivotAboveHipsM;
    if (shown.rising >= 0.0)
    {
        // From where the camera looks now to where it looks for somebody flat on the ground.
        const double share = shown.rising * shown.rising * (3.0 - 2.0 * shown.rising);
        const Vector middle = world.toLocal(fall.middle);
        const Vector from{middle.x, middle.y - fall.low_m, middle.z};
        feet = {std::lerp(from.x, feet.x, share), std::lerp(from.y, feet.y, share), std::lerp(from.z, feet.z, share)};
        pivot = std::lerp(pivot, walking.figureScale() * (MapGlobeWalking::FollowPivotHeightM - 0.8 * MapGlobeWalking::ProneEyeDropM), share);
    }
    const Vector ecef = world.toEcef(feet);
    walking.setFeetPosition({ecef.x, ecef.y, ecef.z});
    walking.setFallPivotM(pivot);
    followPlayer(walking, feet, seconds);
    knockOver(walking);
    if (!done)
        return Step::Moved;
    const Vector stand = world.toLocal({shown.feet.x, shown.feet.y, shown.feet.z});
    this->impl->character = this->impl->world.addCharacter({stand.x, stand.y + 0.05, stand.z}, 0.35, MapGlobeWalking::ProneHeightM);
    this->impl->check_spawn_height = this->impl->character == 0;
    this->player_airborne = false;
    this->player_ground_normal = shown.ground_normal;
    walking.setFeetPosition(shown.feet);
    walking.endFall();
    this->falls.erase(Player);
    return Step::Moved;
#else
    (void)surface;
    (void)walking;
    (void)keys;
    (void)seconds;
    return MapGlobeWalkingStep::Unavailable;
#endif
}

// True while there is nothing else he could do.
bool MapGlobeTerrainPhysics::advanceCompanionFall(std::size_t index, const MapGlobeSurfacePreparation &surface, double seconds)
{
    Companion &own = this->player_companions[index];
    const std::map<int, Fall>::iterator found = this->falls.find(own.id);
    if (found == this->falls.end())
        return false;
    constexpr double RestsS = 1.6;
    Fall &fall = found->second;
    readFall(fall, seconds);
    own.airborne = own.crouched = false;
    own.stance = MapGlobeStance::Upright;
    own.looks_at.reset();
    const bool done = advanceFall(fall, surface, fall.still_seconds > RestsS || fall.seconds > 9.0, seconds);
    own.feet = fall.shown.feet;
    if (!done)
        return true;
    own.ground_normal = fall.shown.ground_normal;
    own.home = own.feet;
    this->companion_minds[index].mind.reset();
    this->falls.erase(found);
    return false;
}

std::uint64_t MapGlobeTerrainPhysics::nearestLyingMotorbike(const MapGlobeWalking &walking,
                                                            std::span<const MapGlobeVehiclePlacement> placements) const
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using namespace MapGlobeBoarding;
    aowis::physics::CharacterState character;
    if (!this->impl || !this->coverage_ready || this->boarding || drivingVehicle() || walking.drivingVehicle()
        || this->impl->character == 0 || !this->impl->world.characterState(this->impl->character, character)
        || character.ground == aowis::physics::CharacterGroundState::InAir || walking.posture().low() > 0.5)
        return 0;
    std::uint64_t result = 0;
    double nearest = 2.1;
    for (const MapGlobeVehiclePlacement &placement : placements)
    {
        const std::unordered_map<std::uint64_t, aowis::physics::World::Body>::const_iterator body = this->impl->vehicle_bodies.find(placement.id);
        aowis::physics::VehicleCrash crash;
        aowis::physics::BodyState state;
        if (placement.kind != MapGlobeVehicleKind::Motorbike || body == this->impl->vehicle_bodies.end() || body->second == 0
            || !this->impl->world.vehicleCrash(body->second, crash) || crash.raising
            || !this->impl->world.bodyState(body->second, state) || speedOf(state.linearVelocity) > 0.5)
            continue;
        const double distance = std::hypot(state.center.x - character.feet.x, state.center.z - character.feet.z);
        if (distance < nearest && std::abs(state.center.y - character.feet.y) < 1.5)
        {
            nearest = distance;
            result = placement.id;
        }
    }
    return result;
#else
    (void)walking;
    (void)placements;
    return 0;
#endif
}

// Both wheels on the ground below where it lies, the way it points.
bool MapGlobeTerrainPhysics::pickUpMotorbike(const MapGlobeSurfacePreparation &surface, std::uint64_t id, const MapGlobeVehicleBounds &bounds)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using namespace MapGlobeBoarding;
    constexpr double WheelsM = 0.8; // from the middle
    constexpr double TakesS = 0.9;
    const std::optional<Vector> extent = mapGlobeVehicleHalfExtent(bounds);
    const aowis::physics::World::Body body = this->impl->vehicle_bodies.at(id);
    aowis::physics::BodyState state;
    if (!extent || !this->impl->world.bodyState(body, state))
        return false;
    Vector ahead{-state.axisZ.x, 0.0, -state.axisZ.z};
    double level = std::hypot(ahead.x, ahead.z);
    if (level < 0.2)
    {
        // It stands on its nose or tail.
        ahead = {state.axisY.x, 0.0, state.axisY.z};
        level = std::max(1.0e-6, std::hypot(ahead.x, ahead.z));
    }
    ahead = {ahead.x / level, 0.0, ahead.z / level};
    const MapGlobePhysicsFrame &world = this->impl->frame;
    const std::function<std::optional<Vector>(double)> wheel = [&](double way) -> std::optional<Vector>
    {
        const std::optional<Vector> ground = groundAt(surface, world.toEcef({state.center.x + way * ahead.x, state.center.y, state.center.z + way * ahead.z}));
        return ground ? std::optional(world.toLocal(*ground)) : std::nullopt;
    };
    const std::optional<Vector> front = wheel(WheelsM), rear = wheel(-WheelsM);
    if (!front || !rear)
        return false;
    const Vector along = subtract(*front, *rear);
    const double length = speedOf(along);
    const Vector back{-along.x / length, -along.y / length, -along.z / length};
    const Vector right{-ahead.z, 0.0, ahead.x};
    const Vector up{back.y * right.z - back.z * right.y, back.z * right.x - back.x * right.z, back.x * right.y - back.y * right.x};
    const double high = extent->y + 0.03;
    aowis::physics::BodyState upright;
    upright.axisX = right;
    upright.axisY = up;
    upright.axisZ = back;
    upright.center = {0.5 * (front->x + rear->x) + high * up.x, 0.5 * (front->y + rear->y) + high * up.y, 0.5 * (front->z + rear->z) + high * up.z};
    return this->impl->world.raiseVehicle(body, upright, TakesS);
#else
    (void)surface;
    (void)id;
    (void)bounds;
    return false;
#endif
}

MapGlobeWalkingStep MapGlobeTerrainPhysics::advancePlayer(
    const MapGlobeSurfacePreparation &surface, MapGlobeWalking &walking,
    double right, double forward, double seconds, bool running)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using Step = MapGlobeWalkingStep;
    this->chase_diagnostics = {};
    if (this->occupied_vehicle_id != 0 || walking.drivingVehicle())
    {
        this->chase_diagnostics.mode = MapGlobeChaseMode::Waiting;
        this->chase_diagnostics.coverage_ready = this->coverage_ready && !surface.windowDirty();
    }
    if (walking.boardingVehicle() && !this->boarding)
    {
        cancelBoarding(walking,true);
        return Step::Moved;
    }
    const std::function<Step()> waiting = [&]() {
        if (this->chase_diagnostics.mode == MapGlobeChaseMode::Waiting)
            MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::GlobeChaseWaiting);
        return Step::Waiting;
    };
    using aowis::physics::CharacterState;
    using aowis::physics::Vector;
    if (!this->impl || surface.windowDirty())
    {
        parkVehicles();
        return waiting();
    }
    if (!std::isfinite(seconds) || seconds < 0.0 ||
        !std::isfinite(right) || !std::isfinite(forward))
        return Step::Unchanged;

    if (!this->coverage_ready)
    {
        parkVehicles();
        // Preserve the override during an interrupted terrain rebuild
        // instead of publishing a chase/cockpit pose over the animation.
        if (this->boarding)
            return waiting();
        if (this->occupied_vehicle_id != 0)
        {
            const std::unordered_map<std::uint64_t, aowis::physics::World::Body>::iterator it = this->impl->vehicle_bodies.find(this->occupied_vehicle_id);
            aowis::physics::BodyState body;
            if (it != this->impl->vehicle_bodies.end() && it->second != 0 &&
                this->impl->world.bodyState(it->second, body))
            {
                const bool resetting = walking.advanceChaseCamera(seconds);
                const bool moved = updateDrivingCamera(surface, this->impl->frame, body,
                    this->occupied_bounds, walking, this->impl->world, it->second, seconds, false,
                    this->chase_diagnostics,this->occupied_kind,this->player_companions);
                if (this->chase_diagnostics.mode != MapGlobeChaseMode::Waiting)
                    this->figure_visible = !walking.cockpitCamera() && this->chase_diagnostics.mode != MapGlobeChaseMode::SeatFallback;
                if (moved || resetting)
                    return Step::Moved;
            }
        }
        return waiting();
    }
    if (this->boarding)
        return advanceBoarding(walking,seconds);
    if (this->occupied_vehicle_id != 0)
    {
        const std::unordered_map<std::uint64_t, aowis::physics::World::Body>::iterator it = this->impl->vehicle_bodies.find(this->occupied_vehicle_id);
        const aowis::physics::VehicleDriverInput input = this->leaving_seconds > 0.0 ? aowis::physics::VehicleDriverInput{}
            : aowis::physics::VehicleDriverInput{forward,right,running,walking.handbrake()};
        if (it == this->impl->vehicle_bodies.end() || it->second == 0
            || !this->impl->world.setVehicleDriveInput(it->second,input)
            || !this->impl->world.advance(seconds))
        {
            parkVehicles();
            return waiting();
        }
        knockOver(walking);
        aowis::physics::VehicleCrash crash;
        if (this->impl->world.vehicleCrash(it->second,crash))
        {
            fallFromVehicle(walking);
            if (this->occupied_vehicle_id == 0)
                return Step::Moved;
        }
        aowis::physics::BodyState body;
        if (!this->impl->world.bodyState(it->second,body))
        {
            parkVehicles();
            return waiting();
        }
        if (this->leaving_seconds > 0.0)
        {
            this->ready_to_leave = MapGlobeBoarding::stable(body);
            this->leaving_seconds = this->ready_to_leave ? 0.0 : std::max(0.0,this->leaving_seconds-seconds);
            if (!this->ready_to_leave && this->leaving_seconds <= 0.0)
                this->boarding_interrupted = true;
        }
        {
            // So many seconds ahead the ground is loaded early.
            constexpr double WayS = 7.0, FromMps = 12.0, FarthestM = 350.0;
            const Vector velocity = this->impl->frame.toEcefDirection(body.linearVelocity);
            const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(walking.longitudeDeg(), walking.latitudeDeg(), 0.0);
            const QVector3D along(float(velocity.x), float(velocity.y), float(velocity.z));
            const double east = QVector3D::dotProduct(along, frame.east), north = QVector3D::dotProduct(along, frame.north);
            const double speed = std::hypot(east, north);
            const double way = speed < FromMps ? 0.0 : std::min(FarthestM, WayS * speed) / speed;
            walking.setWayAhead(way * east, way * north);
        }
        const bool resetting = walking.advanceChaseCamera(seconds);
        const bool camera_moved = updateDrivingCamera(surface, this->impl->frame,body,this->occupied_bounds,walking,
                                                       this->impl->world,it->second,seconds,true,this->chase_diagnostics,this->occupied_kind,this->player_companions);
        if (this->chase_diagnostics.mode != MapGlobeChaseMode::Waiting)
            this->figure_visible = !walking.cockpitCamera() && this->chase_diagnostics.mode != MapGlobeChaseMode::SeatFallback;
        return camera_moved || resetting ? Step::Moved : Step::Unchanged;
    }
    if (this->falls.contains(Player))
        return advancePlayerFall(surface, walking, std::hypot(right, forward) > 0.3, seconds);
    // A vanished vehicle/disabled render must not respawn the character
    // at a floating chase-camera location. Escape still leaves walk mode.
    if (walking.drivingVehicle())
        return waiting();

    // On first entry, sample the actual retained terrain rather than the
    // potentially coarse elevation used for the initial camera placement.
    // When coverage resumes, only lift a player buried by new geometry;
    // otherwise preserve their feet, including an airborne position.
    if (this->impl->check_spawn_height)
    {
        CoordinateWGS84 coordinate;
        coordinate.longitude_deg = walking.longitudeDeg();
        coordinate.latitude_deg = walking.latitudeDeg();
        double height = 0.0;
        constexpr double ray_start = 9000.0 * MapModel::MaxView3dVerticalExaggeration + 1000.0;
        const MapGlobeSurfacePreparation::DrawnSurfaceHeight kind = surface.drawnSurfaceHeightAt(coordinate, ray_start, &height);
        if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Unknown || !std::isfinite(height))
        {
            parkVehicles();
            return waiting();
        }
        // Flat terrain uses the ellipsoid; its tessellated collider may
        // sit slightly lower. Gravity will settle the capsule onto it.
        if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Flat)
            height = 0.0;
        const bool relocate = !this->walking_started || walking.groundHeightM() < height - 0.25;
        if (relocate || this->impl->character == 0)
        {
            const double feet_height = relocate ? height + 0.05 : walking.groundHeightM();
            const GeoWgs84Ellipsoid::EcefPositionD feet = GeoWgs84Ellipsoid::geodeticToEcefD(
                walking.longitudeDeg(), walking.latitudeDeg(), feet_height);
            if (this->impl->character != 0)
                this->impl->world.removeCharacter(this->impl->character);
            this->impl->character = this->impl->world.addCharacter(
                this->impl->frame.toLocal({feet.x, feet.y, feet.z}));
            if (this->impl->character == 0)
            {
                parkVehicles();
                return waiting();
            }
        }
        this->impl->check_spawn_height = false;
        this->walking_started = true;
    }
    if (this->impl->character == 0)
    {
        parkVehicles();
        return waiting();
    }

    Vector velocity;
    // Reuse the existing configurable controls' speed/heading convention.
    // Project the current geographic tangent onto the fixed Jolt frame,
    // which remains independent of the frequently rebased render origin.
    const std::optional<MapGlobeWalkingMotion::Offset> motion = walking.stride(right, forward, 1.0, running);
    if (motion)
    {
        const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(
            walking.longitudeDeg(), walking.latitudeDeg(), walking.groundHeightM());
        velocity = this->impl->frame.projectDirection({
            motion->east_m * frame.east.x() + motion->north_m * frame.north.x(),
            motion->east_m * frame.east.y() + motion->north_m * frame.north.y(),
            motion->east_m * frame.east.z() + motion->north_m * frame.north.z()});
        velocity.y = 0.0;
    }
    // Down at once, up again only where there is room.
    const FittingStance fitting = fitStance(this->impl->world, this->impl->character, walking.stance(), walking.crouchHeld(),
                                            walking.takenStance());
    bool crouching = walking.advanceCrouch(fitting.crouched, seconds);
    crouching = walking.advancePosture(fitting.stance, seconds) || crouching;
    const bool upright = !fitting.crouched && fitting.stance == MapGlobeStance::Upright;
    const bool asked = walking.takeJumpRequest();
    const bool preparing = this->player_jump_in_s > 0.0;
    if (preparing)
        this->player_jump_in_s = upright && !motion ? std::max(0.0, this->player_jump_in_s - seconds) : 0.0;
    else if (asked && upright && !motion && !this->player_airborne)
        this->player_jump_in_s = JumpPreparationS;
    if (upright && (preparing || asked) && this->player_jump_in_s <= 0.0)
        this->impl->world.requestCharacterJump(this->impl->character);
    if (!this->impl->world.setCharacterVelocity(this->impl->character, velocity) ||
        !this->impl->world.advance(seconds))
    {
        parkVehicles();
        return waiting();
    }

    CharacterState state;
    if (!this->impl->world.characterState(this->impl->character, state))
    {
        parkVehicles();
        return waiting();
    }
    // Not the last step itself: figure and camera would jerk along in steps of
    // the simulation at every other frame rate.
    const Vector ecef = this->impl->frame.toEcef(state.shownFeet);
    this->player_airborne = state.ground == aowis::physics::CharacterGroundState::InAir;
    const Vector normal = this->impl->frame.toEcefDirection(state.groundNormal);
    this->player_ground_normal = QVector3D(float(normal.x), float(normal.y), float(normal.z));
    bool moved = walking.setFeetPosition({ecef.x, ecef.y, ecef.z}) || crouching || this->player_jump_in_s > 0.0;
    moved = followPlayer(walking, state.shownFeet, seconds) || moved;
    knockOver(walking);
    if (walking.falling())
        return Step::Moved;
    if (walking.posture().low() < 0.02)
        moved = walking.endFallView() || moved;
    return moved ? Step::Moved : Step::Unchanged;
#else
    (void)surface;
    (void)walking;
    (void)right;
    (void)forward;
    (void)seconds;
    (void)running;
    return MapGlobeWalkingStep::Unavailable;
#endif
}

// The ground may have been replaced by a slightly higher one.
void MapGlobeTerrainPhysics::raiseBuriedCompanions(const MapGlobeSurfacePreparation &surface)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    constexpr double BuriedM = 0.25;
    for (std::pair<const int, aowis::physics::World::Character> &own : this->impl->companions)
    {
        aowis::physics::CharacterState state;
        if (own.second == 0 || !this->impl->world.characterState(own.second, state))
            continue;
        const std::optional<double> ground = groundHeightAt(surface, this->impl->frame, state.feet);
        if (!ground || *ground < state.feet.y + BuriedM)
            continue;
        const aowis::physics::World::Character raised = this->impl->world.addCharacter({state.feet.x, *ground + 0.05, state.feet.z});
        if (raised == 0)
            continue;
        this->impl->world.removeCharacter(own.second);
        own.second = raised;
    }
#else
    (void)surface;
#endif
}

void MapGlobeTerrainPhysics::syncVehicleColliders(
    const MapGlobeSurfacePreparation &surface,
    std::span<const MapGlobeVehiclePlacement> vehicles,
    const std::optional<MapGlobeVehicleBounds> &bounds, const MapGlobeEyePose &eye,
    const aowis::physics::VehicleCollisionShape *rigShape,
    const std::optional<MapGlobeVehicleBounds> &motorbikeBounds,
    const aowis::physics::VehicleCollisionShape *motorbikeShape,
    const std::optional<MapGlobeVehicleBounds> &buggyBounds,
    const aowis::physics::VehicleCollisionShape *buggyShape,
    const std::optional<MapGlobeVehicleBounds> &desertBuggyBounds,
    const aowis::physics::VehicleCollisionShape *desertBuggyShape)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    if (!this->impl)
        return;
    if (!eye.ground_walk || vehicles.empty() || (!bounds && !motorbikeBounds && !buggyBounds && !desertBuggyBounds))
    {
        clearVehicleColliders();
        return;
    }
    if (!this->coverage_ready || surface.windowDirty())
    {
        parkVehicles();
        return;
    }

    // Other ground now: put down anew, as high above it as before.
    if (surface.windowSmooth() != this->vehicles_on_smooth)
    {
        this->vehicles_on_smooth = surface.windowSmooth();
        if (this->occupied_vehicle_id == 0)
            clearVehicleColliders();
    }

    const aowis::physics::Vector player = this->impl->frame.toLocal({eye.eye.x, eye.eye.y, eye.eye.z});
    std::unordered_set<std::uint64_t> desired;
    desired.reserve(vehicles.size());
    for (const MapGlobeVehiclePlacement &vehicle : vehicles)
    {
        const bool bike = vehicle.kind == MapGlobeVehicleKind::Motorbike;
        const bool buggy = mapGlobeVehicleIsBuggy(vehicle.kind);
        const bool desert = vehicle.kind == MapGlobeVehicleKind::DesertBuggy;
        const std::optional<MapGlobeVehicleBounds> &assetBounds = desert ? desertBuggyBounds : buggy ? buggyBounds
            : bike ? motorbikeBounds : bounds;
        const aowis::physics::VehicleCollisionShape *const kindShape = desert ? desertBuggyShape : buggyShape;
        if (!assetBounds) continue;
        const std::optional<aowis::physics::Vector> extent = mapGlobeVehicleHalfExtent(*assetBounds);
        const std::optional<aowis::physics::VehicleCollisionShape> shape = buggy ? (kindShape ? std::optional(*kindShape) : std::nullopt)
            : bike ? (motorbikeShape ? std::optional(*motorbikeShape) : std::nullopt)
            : (rigShape ? std::optional(*rigShape) : mapGlobeSherpCollisionShape(*assetBounds));
        if (!extent || !shape || shape->motorcycle != bike || shape->buggy != buggy) continue;
        aowis::physics::Vector collision_extent = *extent;
        double droop = 0.0;
        for (std::size_t i=0;i<shape->wheelCount();++i)
        {
            const aowis::physics::WheelSuspensionGeometry suspension = aowis::physics::vehicleWheelSuspension(shape->wheels[i].radius,buggy);
            droop = std::max(droop,suspension.maxLength-suspension.nominalLength);
        }
        collision_extent.y += droop;
        aowis::physics::BodyState initial;
        if (vehicle.physical_state)
            initial = mapGlobeVehicleBodyToLocal(this->impl->frame, *vehicle.physical_state);
        else
        {
            const GeoWgs84Ellipsoid::EcefPositionD ecef = GeoWgs84Ellipsoid::geodeticToEcefD(
                vehicle.longitude, vehicle.latitude, vehicle.height);
            const std::optional<MapGlobeVehicleCollisionBox> box = mapGlobeVehicleCollisionBox(this->impl->frame, {ecef.x, ecef.y, ecef.z},
                vehicle.longitude, vehicle.latitude, vehicle.heading, *assetBounds);
            if (!box)
                continue;
            initial = mapGlobeVehicleInitialBodyState(*box);
        }

        // Use the live body centre if present; never stream according to the
        // original spawn point after a vehicle has moved under gravity.
        const std::unordered_map<std::uint64_t, aowis::physics::World::Body>::iterator existing = this->impl->vehicle_bodies.find(vehicle.id);
        if (existing != this->impl->vehicle_bodies.end() && existing->second != 0)
            this->impl->world.bodyState(existing->second, initial);
        if (std::hypot(initial.center.x - player.x, initial.center.y - player.y,
                      initial.center.z - player.z) +
                std::hypot(collision_extent.x, collision_extent.y, collision_extent.z) > VehicleSimulationRadiusM)
            continue;

        desired.insert(vehicle.id);
        const std::optional<double> ground = groundHeightAt(surface, this->impl->frame, initial.center);
        if (existing != this->impl->vehicle_bodies.end())
        {
            if (ground && existing->second != 0)
                this->vehicle_clearances[vehicle.id] = initial.center.y - *ground;
            continue;
        }
        const std::unordered_map<std::uint64_t, double>::const_iterator clearance = this->vehicle_clearances.find(vehicle.id);
        if (vehicle.physical_state && ground && clearance != this->vehicle_clearances.end())
            initial.center.y = *ground + clearance->second;
        if (!vehicle.physical_state && !liftNewVehicleAboveTerrain(surface, this->impl->frame, collision_extent, initial))
            continue;

        const aowis::physics::World::Body body = this->impl->world.addDynamicVehicleBody(*shape, initial, buggy ? 900.0 : bike ? 320.0 : VehicleMassKg,
            vehicle.wheel_states ? &*vehicle.wheel_states : nullptr);
        this->impl->vehicle_bodies.emplace(vehicle.id, body);
        // Nobody in it: it must not roll away from where it was put.
        if (vehicle.id != this->occupied_vehicle_id)
            this->impl->world.parkVehicle(body);
        if (vehicle.fallen)
            this->impl->world.crashVehicle(body);
        if (body == 0)
            qWarning() << (buggy ? "Buggy dynamic body creation failed" : bike ? "Motorcycle dynamic body creation failed" : "SHERP dynamic body creation failed");
    }

    for (std::unordered_map<std::uint64_t, aowis::physics::World::Body>::iterator it = this->impl->vehicle_bodies.begin(); it != this->impl->vehicle_bodies.end();)
    {
        if (desired.contains(it->first))
        {
            ++it;
            continue;
        }
        if (it->second != 0)
            this->impl->world.remove(it->second);
        it = this->impl->vehicle_bodies.erase(it);
    }
#else
    (void)surface;
    (void)vehicles;
    (void)bounds;
    (void)eye;
    (void)rigShape;
    (void)motorbikeBounds;
    (void)motorbikeShape;
    (void)buggyBounds;
    (void)buggyShape;
    (void)desertBuggyBounds;
    (void)desertBuggyShape;
#endif
}

bool MapGlobeTerrainPhysics::captureVehicleStates(std::span<MapGlobeVehiclePlacement> vehicles)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    if (!this->impl)
        return false;
    bool changed = false;
    for (MapGlobeVehiclePlacement &vehicle : vehicles)
    {
        const std::unordered_map<std::uint64_t, aowis::physics::World::Body>::iterator it = this->impl->vehicle_bodies.find(vehicle.id);
        if (it == this->impl->vehicle_bodies.end() || it->second == 0)
            continue;
        aowis::physics::BodyState local;
        if (!this->impl->world.bodyState(it->second, local))
            continue;
        const aowis::physics::BodyState ecef = mapGlobeVehicleBodyToEcef(this->impl->frame, local);
        if (!vehicle.physical_state || poseChanged(*vehicle.physical_state, ecef))
            changed = true;
        vehicle.physical_state = ecef;
        aowis::physics::VehicleCrash crash;
        vehicle.fallen = this->impl->world.vehicleCrash(it->second, crash);
        aowis::physics::VehicleWheelStates wheels;
        if (this->impl->world.vehicleWheelStates(it->second, wheels))
        {
            if (!vehicle.wheel_states || mapGlobeWheelPoseChanged(*vehicle.wheel_states, wheels))
                changed = true;
            vehicle.wheel_states = wheels;
        }
    }
    return changed;
#else
    (void)vehicles;
    return false;
#endif
}

void MapGlobeTerrainPhysics::cancelBoarding(MapGlobeWalking &walking,bool interrupted)
{
    parkVehicles();
#ifdef AOWIS_RENDER_HAS_PHYSICS
    // Entry reserves the original walker. Exit reserves a NEW capsule:
    // on cancellation the driver remains seated and that reservation
    // must not survive into the driving simulation.
    const bool exiting = (this->boarding && this->boarding->exiting()) ||
        (walking.drivingVehicle() && walking.boardingVehicle());
    if (exiting && this->impl && this->impl->character != 0)
    {
        this->impl->world.removeCharacter(this->impl->character);
        this->impl->character = 0;
    }
    if (!exiting && this->impl && this->impl->character == 0)
        this->impl->check_spawn_height = true;
#endif
    walking.clearBoardingCamera();
    this->boarding.reset();
    this->boarding_interrupted = interrupted;
}

MapGlobeWalkingStep MapGlobeTerrainPhysics::advanceBoarding(MapGlobeWalking &walking,double seconds)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using namespace MapGlobeBoarding;
    using Step = MapGlobeWalkingStep;
    const std::function<Step()> abort = [&]() {
        cancelBoarding(walking,true);
        return Step::Moved;
    };
    if (!this->boarding || !walking.boardingVehicle() || !this->impl || this->impl->character == 0)
        return abort();
    BoardingSession &session = *this->boarding;
    const bool exiting = session.exiting();
    const std::unordered_map<std::uint64_t, aowis::physics::World::Body>::iterator it = this->impl->vehicle_bodies.find(session.id);
    parkVehicles();
    if (it == this->impl->vehicle_bodies.end() || it->second == 0 ||
        exiting != walking.drivingVehicle() || (exiting && this->occupied_vehicle_id != session.id))
        return abort();
    BodyState body;
    aowis::physics::CharacterState character;
    if (!this->impl->world.bodyState(it->second,body) || !stable(body)
        || !stayedNear(session.initial_ecef,mapGlobeVehicleBodyToEcef(this->impl->frame,body))
        || !this->impl->world.setCharacterVelocity(this->impl->character,{})
        || !this->impl->world.advance(seconds))
        return abort();
    if (!this->impl->world.characterState(this->impl->character,character)
        || !this->impl->world.bodyState(it->second,body) || !stable(body)
        || !stayedNear(session.initial_ecef,mapGlobeVehicleBodyToEcef(this->impl->frame,body)))
        return abort();
    // Who is getting in is not run over.
    this->impl->world.takeCharacterHits();
    const Vector feet = this->impl->frame.toEcef(character.feet);
    session.elapsed = std::min(session.duration(),session.elapsed+std::min(seconds,.10));
    std::optional<MapGlobeWalking> landing;
    if (exiting)
    {
        MapGlobeBoarding::ExitPath &path = std::get<ExitPath>(session.path);
        // The reserved capsule may settle the initial 5 cm while the
        // entrance opens, and slide a little on a slope, but not move away.
        if (length(subtract(feet,session.reserved_feet_ecef)) > .80
            || (session.elapsed >= path.groundRequiredTime()
                && character.ground == aowis::physics::CharacterGroundState::InAir))
            return abort();
        // Recheck the reserved space before releasing the driver. Lift
        // the sweep 5 cm to avoid counting the supporting ground itself.
        if (session.elapsed >= session.duration() &&
            !landingClear(this->impl->world,{character.feet.x,character.feet.y+.05,character.feet.z}))
            return abort();
        landing = exitWalking(this->impl->frame,body,session.bounds,character.feet,path.rearExit());
        if (!landing) return abort();
        const Camera target = modelCamera(this->impl->frame,body,session.bounds,landing->eyePose());
        if (!validExitLanding(target,path.rearExit()))
            return abort();
        path.setLanding(target);
    }
    else
    {
        walking.setFeetPosition({feet.x,feet.y,feet.z});
        if (character.ground == aowis::physics::CharacterGroundState::InAir)
            return abort();
    }
    const Sample sample = session.sample();
    const GeoWgs84Ellipsoid::EcefPositionD previous = walking.eyePose().eye;
    const Vector start = this->impl->frame.toLocal({previous.x,previous.y,previous.z});
    const Vector end = fromModel(body,session.bounds,sample.camera.eye);
    if (this->impl->world.cameraCastFraction(start,end,.12,it->second,false) < .999)
        return abort();
    const std::optional<BoardingEye> eye = boardingEye(this->impl->frame,body,session.bounds,sample.camera);
    if (!eye || !walking.setBoardingCamera(eye->eye,eye->heading,eye->pitch))
        return abort();
    if (sample.stage == Stage::Complete)
    {
        if (exiting)
        {
            // The final sample already equals the grounded character's
            // eye and heading. Retain the reserved capsule and release
            // occupancy now; Render closes the entrance independently.
            this->impl->check_spawn_height = false;
            this->walking_started = true;
            this->occupied_vehicle_id = 0;
            this->occupied_bounds = {};
            landing->setOutsideView(walking.outsideView());
            walking = *landing;
        }
        else
        {
            MapGlobeWalking seated = walking;
            if (!seated.setDrivingCamera(eye->eye,eye->heading,eye->pitch))
                return abort();
            showSeatView(seated,seated.outsideView());
            if (!this->impl->world.removeCharacter(this->impl->character))
                return abort();
            this->impl->character = 0;
            this->occupied_vehicle_id = session.id;
            this->occupied_bounds = session.bounds;
            this->occupied_kind = MapGlobeVehicleKind::Sherp;
            this->figure_visible = false;
            walking = seated;
        }
        this->boarding.reset();
        this->chase_diagnostics = {};
    }
    return Step::Moved;
#else
    (void)walking;
    (void)seconds;
    return MapGlobeWalkingStep::Unavailable;
#endif
}

std::optional<MapGlobeTerrainPhysics::Reachable> MapGlobeTerrainPhysics::nearestSherp(
    const MapGlobeWalking &walking, const MapGlobeVehicleBounds &bounds,
    std::span<const MapGlobeVehiclePlacement> placements, bool entranceAvailable, bool rearEntranceAvailable) const
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using namespace MapGlobeBoarding;
    using aowis::physics::BodyState;
    using aowis::physics::Vector;
    const std::optional<Vector> extent = mapGlobeVehicleHalfExtent(bounds);
    aowis::physics::CharacterState character;
    if (!extent || walking.drivingVehicle() || this->impl->character == 0
        || !this->impl->world.characterState(this->impl->character,character)
        || character.ground == aowis::physics::CharacterGroundState::InAir)
        return std::nullopt;
    const Vector player = character.feet;
    Reachable result;
    double nearest = 2.6;
    for (const std::pair<const std::uint64_t, aowis::physics::World::Body> &entry : this->impl->vehicle_bodies)
    {
        if (!placements.empty() && std::none_of(placements.begin(),placements.end(),[&](const MapGlobeVehiclePlacement &p) {
            return p.id==entry.first && p.kind==MapGlobeVehicleKind::Sherp;
        })) continue;
        BodyState body;
        if (entry.second == 0 || !this->impl->world.bodyState(entry.second,body) || !stable(body))
            continue;
        const std::optional<MapGlobeEntranceSide> side = boardingSide(toModel(body,bounds,player),bounds,entranceAvailable,rearEntranceAvailable);
        if (!side) continue;
        const double distance = mapGlobeVehicleAccessDistance(player,body,*extent);
        if (distance < nearest || (distance == nearest && (result.id == 0 || entry.first < result.id)))
        {
            result = {entry.first,*side == MapGlobeEntranceSide::Rear};
            nearest = distance;
        }
    }
    return result.id != 0 ? std::optional(result) : std::nullopt;
#else
    (void)walking;
    (void)bounds;
    (void)placements;
    (void)entranceAvailable;
    (void)rearEntranceAvailable;
    return std::nullopt;
#endif
}

std::optional<MapGlobeTerrainPhysics::Reachable> MapGlobeTerrainPhysics::nearestSideEntry(
    const MapGlobeWalking &walking, const MapGlobeVehicleBounds &bounds,
    std::span<const MapGlobeVehiclePlacement> placements, MapGlobeVehicleKind kind) const
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using namespace MapGlobeBoarding;
    using aowis::physics::BodyState;
    const bool buggy = mapGlobeVehicleIsBuggy(kind);
    aowis::physics::CharacterState character;
    if (walking.drivingVehicle() || this->impl->character == 0
        || !this->impl->world.characterState(this->impl->character,character)
        || character.ground == aowis::physics::CharacterGroundState::InAir)
        return std::nullopt;
    const Vector seatEye = mapGlobeVehicleDriverEye(kind);
    Reachable result;
    double nearest = 2.6;
    for (const MapGlobeVehiclePlacement &placement : placements)
    {
        if (placement.kind != kind) continue;
        const std::unordered_map<std::uint64_t, aowis::physics::World::Body>::const_iterator it = this->impl->vehicle_bodies.find(placement.id);
        BodyState body;
        if (it == this->impl->vehicle_bodies.end() || it->second == 0
            || !this->impl->world.bodyState(it->second,body) || !standing(body) || !slow(body)
            || placement.fallen)
            continue;
        const Vector localFeet = toModel(body,bounds,character.feet);
        if (!(buggy ? mapGlobeBuggyApproach(localFeet) : mapGlobeMotorbikeApproach(localFeet))) continue;
        const double distance = std::hypot(localFeet.x,localFeet.z+(buggy ? .12 : .45));
        if (distance >= nearest) continue;
        const GeoWgs84Ellipsoid::EcefPositionD eye = walking.headPose().eye;
        if (this->impl->world.cameraCastFraction(this->impl->frame.toLocal({eye.x,eye.y,eye.z}),
            fromModel(body,bounds,seatEye),.12,it->second,false) < .999) continue;
        result.id = placement.id;
        nearest = distance;
    }
    return result.id != 0 ? std::optional(result) : std::nullopt;
#else
    (void)walking;
    (void)bounds;
    (void)placements;
    (void)kind;
    return std::nullopt;
#endif
}

bool MapGlobeTerrainPhysics::vehicleInReach(const MapGlobeWalking &walking, const MapGlobeVehicleBounds &bounds,
    std::span<const MapGlobeVehiclePlacement> placements, MapGlobeVehicleKind kind,
    bool entranceAvailable, bool rearEntranceAvailable) const
{
    if (!this->impl || !this->coverage_ready || this->boarding || walking.boardingVehicle() || drivingVehicle())
        return false;
    return kind == MapGlobeVehicleKind::Sherp
        ? nearestSherp(walking,bounds,placements,entranceAvailable,rearEntranceAvailable).has_value()
        : nearestSideEntry(walking,bounds,placements,kind).has_value()
            || (kind == MapGlobeVehicleKind::Motorbike && nearestLyingMotorbike(walking,placements) != 0);
}

bool MapGlobeTerrainPhysics::toggleDriving(const MapGlobeSurfacePreparation &surface,
    MapGlobeWalking &walking, const MapGlobeVehicleBounds &bounds,
    bool entranceAvailable,std::span<const MapGlobeVehiclePlacement> placements,bool rearEntranceAvailable)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using aowis::physics::BodyState;
    using aowis::physics::Vector;
    if (this->occupied_kind != MapGlobeVehicleKind::Sherp) return false;
    if (this->boarding || walking.boardingVehicle())
    {
        cancelBoarding(walking,false);
        return true;
    }
    parkVehicles();
    const std::optional<aowis::physics::Vector> extent = mapGlobeVehicleHalfExtent(bounds);
    if (!this->impl || !this->coverage_ready || surface.windowDirty() || !extent)
        return false;
    if (this->occupied_vehicle_id == 0)
    {
        using namespace MapGlobeBoarding;
        const std::optional<Reachable> found = nearestSherp(walking,bounds,placements,entranceAvailable,rearEntranceAvailable);
        BodyState selected_body;
        if (!found || !this->impl->world.bodyState(this->impl->vehicle_bodies.at(found->id),selected_body))
            return false;
        const std::uint64_t selected = found->id;
        const bool rear = found->rear;
        double initialDoor = 0.0;
        for (const MapGlobeVehiclePlacement &placement : placements)
            if (placement.id == selected)
            {
                initialDoor = placement.entranceMotion(rear).positionSeconds();
                break;
            }
        const aowis::physics::BodyState initialBody = mapGlobeVehicleBodyToEcef(this->impl->frame,selected_body);
        const std::function<bool(const std::optional<BoardingSession::AnyPath> &)> start =
            [&](const std::optional<BoardingSession::AnyPath> &path) {
            if (!path || !this->impl->world.setCharacterVelocity(this->impl->character,{}))
                return false;
            walking.takeJumpRequest();
            this->player_jump_in_s = 0.0;
            walking.beginBoardingCamera();
            this->boarding = BoardingSession{selected,bounds,*path,initialBody,0.0};
            return true;
        };
        const aowis::physics::World::Body bodyHandle = this->impl->vehicle_bodies.at(selected);
        if (rear)
        {
            if (!start(buildBoardingPath<RearPath>(surface,this->impl->frame,this->impl->world,
                bodyHandle,selected_body,bounds,walking,initialDoor,true))) return false;
        }
        else if (!start(buildBoardingPath<Path>(surface,this->impl->frame,this->impl->world,
            bodyHandle,selected_body,bounds,walking,initialDoor,false))) return false;
        this->boarding_interrupted = false;
        return true;
    }

    // Before changing any camera or reservation, try the front exit.
    // If any of its clearance checks fail, try the rear on the same click.
    using namespace MapGlobeBoarding;
    const std::unordered_map<std::uint64_t, aowis::physics::World::Body>::iterator current = this->impl->vehicle_bodies.find(this->occupied_vehicle_id);
    BodyState body;
    if (!walking.drivingVehicle() || this->impl->character != 0
        || current == this->impl->vehicle_bodies.end() || current->second == 0
        || !this->impl->world.bodyState(current->second,body) || !standing(body) || !slow(body))
        return false;
    if (!stable(body))
    {
        // Still rolling. The brakes are on; readyToLeave() tells when to try again.
        this->leaving_seconds = LeavingSeconds;
        return true;
    }
    this->leaving_seconds = 0.0;
    return tryExit(entranceAvailable,rearEntranceAvailable,[&](bool rear) {
        const std::optional<GeoWgs84Ellipsoid::EcefPositionD> ground = stagingGround(surface,this->impl->frame,body,bounds,rear);
        if (!ground)
            return false;
        double lon = 0.0, lat = 0.0, height = 0.0;
        if (!GeoWgs84Ellipsoid::ecefToGeodetic(*ground,&lon,&lat,&height))
            return false;
        const GeoWgs84Ellipsoid::EcefPositionD spawn = GeoWgs84Ellipsoid::geodeticToEcefD(lon,lat,height+.05);
        const Vector feet = this->impl->frame.toLocal({spawn.x,spawn.y,spawn.z});
        if (!landingClear(this->impl->world,feet))
            return false;
        const double radius = std::hypot(extent->x,extent->y,extent->z);
        for (const std::pair<const std::uint64_t, aowis::physics::World::Body> &entry : this->impl->vehicle_bodies)
        {
            if (entry.first == this->occupied_vehicle_id || entry.second == 0)
                continue;
            BodyState other;
            if (this->impl->world.bodyState(entry.second,other)
                && std::hypot(feet.x-other.center.x,feet.z-other.center.z) < radius+.8)
                return false;
        }
        const std::optional<MapGlobeWalking> landing = exitWalking(this->impl->frame,body,bounds,feet,rear);
        if (!landing)
            return false;
        const Camera target = modelCamera(this->impl->frame,body,bounds,landing->eyePose());
        if (!validExitLanding(target,rear))
            return false;

        if (!exitLowerCorridorClear(bounds,rear,target.eye,[&](Vector a,Vector b,double sweepRadius) {
            return this->impl->world.cameraCastFraction(fromModel(body,bounds,a),
                fromModel(body,bounds,b),sweepRadius,current->second,false) >= .999;
        }))
            return false;

        // A chase view cannot fly through the solid hull to reach the
        // seat. Cut to cockpit only when the entire exit has been accepted.
        MapGlobeWalking visual = walking;
        showSeatView(visual,false);
        visual.setOutsideView(walking.outsideView());
        const Camera initial{DriverEye.eye,visual.drivingYaw(),visual.drivingPitch()};
        const std::optional<BoardingEye> eye = boardingEye(this->impl->frame,body,bounds,initial);
        if (!eye)
            return false;
        visual.setDrivingCamera(eye->eye,eye->heading,eye->pitch);
        visual.beginExitCamera();
        double initialDoor = 0.0;
        for (const MapGlobeVehiclePlacement &placement : placements)
            if (placement.id == this->occupied_vehicle_id)
            {
                initialDoor = placement.entranceMotion(rear).positionSeconds();
                break;
            }
        const ExitPath path(initial,target,initialDoor,rear);
        if (!transferPathClear(path,this->impl->world,current->second,body,bounds))
            return false;
        const aowis::physics::World::Character character = this->impl->world.addCharacter(feet);
        if (character == 0)
            return false;
        this->impl->character = character;
        this->boarding = BoardingSession{this->occupied_vehicle_id,bounds,path,
            mapGlobeVehicleBodyToEcef(this->impl->frame,body),0.0,{spawn.x,spawn.y,spawn.z}};
        this->boarding_interrupted = false;
        walking = visual;
        return true;
    });
#else
    (void)surface;
    (void)walking;
    (void)bounds;
    (void)entranceAvailable;
    (void)placements;
    (void)rearEntranceAvailable;
    return false;
#endif
}

bool MapGlobeTerrainPhysics::toggleMotorbikeDriving(const MapGlobeSurfacePreparation &surface,
    MapGlobeWalking &walking, const MapGlobeVehicleBounds &bounds,
    std::span<const MapGlobeVehiclePlacement> placements)
{
    return toggleSideEntryDriving(surface,walking,bounds,placements,MapGlobeVehicleKind::Motorbike);
}

bool MapGlobeTerrainPhysics::toggleSideEntryDriving(const MapGlobeSurfacePreparation &surface,
    MapGlobeWalking &walking, const MapGlobeVehicleBounds &bounds,
    std::span<const MapGlobeVehiclePlacement> placements, MapGlobeVehicleKind kind)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using namespace MapGlobeBoarding;
    using aowis::physics::BodyState;
    const bool buggy = mapGlobeVehicleIsBuggy(kind);
    if (!buggy && kind != MapGlobeVehicleKind::Motorbike) return false;
    const Vector seatEye = mapGlobeVehicleDriverEye(kind);
    if (!this->impl || !this->coverage_ready || surface.windowDirty()
        || this->boarding || walking.boardingVehicle() || !mapGlobeVehicleHalfExtent(bounds))
        return false;
    if (this->occupied_vehicle_id == 0)
    {
        const std::optional<Reachable> found = nearestSideEntry(walking,bounds,placements,kind);
        if (!found && kind == MapGlobeVehicleKind::Motorbike)
            if (const std::uint64_t lying = nearestLyingMotorbike(walking,placements))
                return pickUpMotorbike(surface,lying,bounds);
        BodyState selectedBody;
        if (!found || !this->impl->world.bodyState(this->impl->vehicle_bodies.at(found->id),selectedBody))
            return false;
        const std::uint64_t selected = found->id;
        const std::optional<BoardingEye> seat = boardingEye(this->impl->frame,selectedBody,bounds,{seatEye,0,0});
        if (!seat) return false;
        MapGlobeWalking seated = walking;
        if (!seated.setDrivingCamera(seat->eye,seat->heading,seat->pitch)) return false;
        showSeatView(seated,seated.outsideView());
        parkVehicles();
        if (!this->impl->world.removeCharacter(this->impl->character)) return false;
        this->impl->character = 0;
        this->occupied_vehicle_id = selected;
        this->occupied_bounds = bounds;
        this->occupied_kind = kind;
        this->figure_visible = false;
        this->chase_diagnostics.mode = MapGlobeChaseMode::Cockpit;
        walking = seated;
        return true;
    }

    if (this->occupied_kind != kind || !walking.drivingVehicle() || this->impl->character != 0)
        return false;
    parkVehicles();
    const std::unordered_map<std::uint64_t, aowis::physics::World::Body>::iterator it = this->impl->vehicle_bodies.find(this->occupied_vehicle_id);
    BodyState body;
    if (it == this->impl->vehicle_bodies.end() || it->second == 0
        || !this->impl->world.bodyState(it->second,body) || !standing(body) || !slow(body))
        return false;
    // Keep occupancy if there is no clear place to stand. Beside the seat if
    // possible, then farther out, behind and in front.
    const double beside = buggy ? 1.48 : 1.20;
    const double along = buggy ? -.12 : -.40;
    const std::array<Vector, 8> places{{{-beside,0,along},{beside,0,along},{-beside-.60,0,along},{beside+.60,0,along},
        {-beside,0,along-1.0},{beside,0,along-1.0},{0,0,bounds.minimum.z-.80},{0,0,bounds.maximum.z+.80}}};
    for (const Vector &place : places)
    {
        const double side = place.x > 0.0 ? 1.0 : -1.0;
        const Vector ecef = this->impl->frame.toEcef(fromModel(body,bounds,place));
        CoordinateWGS84 coordinate;
        if (!GeoWgs84Ellipsoid::ecefToGeodetic(GeoWgs84Ellipsoid::EcefPositionD{ecef.x,ecef.y,ecef.z},
            &coordinate.longitude_deg,&coordinate.latitude_deg)) continue;
        double height = 0;
        constexpr double ray_start = 9000.0 * MapModel::MaxView3dVerticalExaggeration + 1000.0;
        const MapGlobeSurfacePreparation::DrawnSurfaceHeight kind = surface.drawnSurfaceHeightAt(coordinate,ray_start,&height);
        if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Unknown || !std::isfinite(height)) continue;
        if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Flat) height = 0;
        const GeoWgs84Ellipsoid::EcefPositionD spawn = GeoWgs84Ellipsoid::geodeticToEcefD(coordinate.longitude_deg,coordinate.latitude_deg,height+.05);
        const Vector feet = this->impl->frame.toLocal({spawn.x,spawn.y,spawn.z});
        if (std::abs(toModel(body,bounds,feet).y)>MapGlobeSideApproachHeightM || !landingClear(this->impl->world,feet)) continue;
        // Nearby wheel and body detail proxies are not part of rigid camera casts.
        bool blocked = false;
        for (const std::pair<const std::uint64_t, aowis::physics::World::Body> &entry : this->impl->vehicle_bodies)
        {
            if (entry.first==this->occupied_vehicle_id || entry.second==0) continue;
            BodyState other;
            if (this->impl->world.bodyState(entry.second,other)
                && std::hypot(feet.x-other.center.x,feet.z-other.center.z)<2.8)
                blocked = true;
        }
        if (blocked) continue;
        const std::optional<BoardingEye> facing = boardingEye(this->impl->frame,body,bounds,{seatEye,-side*90.0,0});
        if (!facing) continue;
        const aowis::physics::World::Character character = this->impl->world.addCharacter(feet);
        if (character==0) continue;
        this->impl->character = character;
        this->impl->check_spawn_height = false;
        this->walking_started = true;
        this->occupied_vehicle_id = 0;
        this->occupied_bounds = {};
        this->occupied_kind = MapGlobeVehicleKind::Sherp;
        this->figure_visible = false;
        this->chase_diagnostics = {};
        const bool outside = walking.outsideView();
        const double eyes = walking.eyeHeightM();
        walking = MapGlobeWalking(coordinate.longitude_deg,coordinate.latitude_deg,height+.05,facing->heading);
        walking.setOutsideView(outside);
        walking.setEyeHeightM(eyes);
        return true;
    }
#else
    (void)surface;
    (void)walking;
    (void)bounds;
    (void)placements;
    (void)kind;
#endif
    return false;
}

bool MapGlobeTerrainPhysics::setVehicleDriveInput(std::uint64_t id, aowis::physics::VehicleDriverInput input)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    if (!this->impl || !this->coverage_ready || this->boarding)
        return false;
    const std::unordered_map<std::uint64_t, aowis::physics::World::Body>::iterator it = this->impl->vehicle_bodies.find(id);
    return it != this->impl->vehicle_bodies.end() && it->second != 0 &&
        this->impl->world.setVehicleDriveInput(it->second, input);
#else
    (void)id;
    (void)input;
    return false;
#endif
}

void MapGlobeTerrainPhysics::parkVehicles()
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    if (this->impl)
        this->impl->world.parkVehicles();
#endif
}

void MapGlobeTerrainPhysics::clearVehicleColliders()
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    if (!this->impl)
        return;
    for (const std::pair<const std::uint64_t, aowis::physics::World::Body> &entry : this->impl->vehicle_bodies)
        if (entry.second != 0)
            this->impl->world.remove(entry.second);
    this->impl->vehicle_bodies.clear();
#endif
}

std::size_t MapGlobeTerrainPhysics::vehicleColliderCount() const
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    if (this->impl)
        return std::count_if(this->impl->vehicle_bodies.begin(), this->impl->vehicle_bodies.end(),
            [](const std::pair<const std::uint64_t, aowis::physics::World::Body> &entry) { return entry.second != 0; });
#endif
    return 0;
}

double MapGlobeTerrainPhysics::playerJumpPreparation() const
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    return this->player_jump_in_s > 0.0 ? 1.0 - this->player_jump_in_s / JumpPreparationS : 0.0;
#else
    return 0.0;
#endif
}

void MapGlobeTerrainPhysics::reset()
{
    this->player_jump_in_s = 0.0;
    // World owns and destroys all remaining bodies, including cached terrain.
    this->impl.reset();
    this->falls.clear();
    for (std::size_t i = 0; i < this->player_companions.size(); ++i)
    {
        // Everybody stays where he is, only without a vehicle to sit in.
        if (this->player_companions[i].place == Companion::Place::Riding)
            this->player_companions[i].place = Companion::Place::Away;
        this->companion_minds[i].distance_m = 2.4;
    }
    this->initialization_failed = false;
    this->coverage_ready = false;
    this->walking_started = false;
    this->leaving_seconds = 0.0;
    this->ready_to_leave = false;
    this->occupied_vehicle_id = 0;
    this->occupied_bounds = {};
    this->occupied_kind = MapGlobeVehicleKind::Sherp;
    this->figure_visible = false;
    this->boarding.reset();
    this->boarding_interrupted = false;
    this->chase_diagnostics = {};
}

std::size_t MapGlobeTerrainPhysics::bodyCount() const
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    return this->impl ? this->impl->cache.bodyCount() : 0;
#else
    return 0;
#endif
}
