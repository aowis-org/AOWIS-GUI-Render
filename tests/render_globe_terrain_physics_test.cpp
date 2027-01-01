#include "geo/geo_wgs84_ellipsoid.h"
#include "geo/geo_web_mercator.h"
#include "map/core/map_model.h"
#include "map/render/map_globe_character_cloth.h"
#include "map/render/map_globe_picking.h"
#include "map/render/map_globe_surface_preparation.h"
#include "map/render/map_globe_terrain_body_cache.h"
#include "map/render/map_globe_terrain_physics.h"

#include <algorithm>
#include <iostream>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <unordered_map>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Terrain physics integration failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return 1; \
} } while (false)

namespace
{
bool leafCovers(const MapGlobeQuadtreeLeaf &leaf, double lon, double lat)
{
    const int count = 1 << leaf.zoom;
    const int x = GeoWebMercator::wrapTileX(int(std::floor(GeoWebMercator::lonToTileX(lon, leaf.zoom))), leaf.zoom);
    const int y = std::clamp(int(std::floor(GeoWebMercator::latToTileY(lat, leaf.zoom))), 0, count - 1);
    return leaf.tile_x == x && leaf.tile_y == y;
}

bool coversFootprint(const QVector<MapGlobeQuadtreeLeaf> &leaves, double lon, double lat)
{
    // Test the centre, inner circle and outer circle in all directions.
    for (double radius : {0.0, 125.0, 250.0})
        for (int i = 0; i < 32; ++i)
        {
            const double angle = i * (2.0 * std::numbers::pi / 32.0);
            double x = lon, y = lat;
            if (!GeoWgs84Ellipsoid::offsetGeodetic(lon, lat, radius * std::cos(angle),
                                                  radius * std::sin(angle), &x, &y))
                return false;
            if (std::none_of(leaves.begin(), leaves.end(), [&](const MapGlobeQuadtreeLeaf &leaf) {
                    return leaf.physics_coverage && leafCovers(leaf, x, y);
                }))
                return false;
        }
    return true;
}

bool overlaps(const MapGlobeQuadtreeLeaf &a, const MapGlobeQuadtreeLeaf &b)
{
    const int z = std::min(a.zoom, b.zoom);
    return (a.tile_x >> (a.zoom-z)) == (b.tile_x >> (b.zoom-z))
        && (a.tile_y >> (a.zoom-z)) == (b.tile_y >> (b.zoom-z));
}

std::unordered_map<quint64, quint64> protectedRevisions(const MapGlobeSurfacePreparation &surface)
{
    std::unordered_map<quint64, quint64> revisions;
    for (const MapGlobeSurfaceTile &tile : surface.windowTiles())
        if (tile.physics_coverage)
            revisions.emplace(MapGlobeSurfaceScene::positionKey(tile.zoom, tile.tile_x, tile.tile_y),
                              tile.collision_revision);
    return revisions;
}
}

// Cloth gets vertices in between, its simulated ones stay first.
int testRefinedCloth()
{
    MapGlobeVehicleAsset asset;
    MapGlobeVehiclePrimitive square;
    const std::array<QVector3D, 4> corners{QVector3D(0, 0, 0), QVector3D(1, 0, 0), QVector3D(0, 1, 0), QVector3D(1, 1, 0)};
    for (const QVector3D &corner : corners)
    {
        square.vertices.append({corner, QVector3D(0, 0, 1), QVector2D(corner.x(), corner.y())});
        square.joints.push_back({0, std::uint8_t(corner.x() > 0.5f ? 1 : 0), 0, 0});
        square.weights.push_back({corner.x() > 0.5f ? 0.0f : 1.0f, corner.x() > 0.5f ? 1.0f : 0.0f, 0.0f, 0.0f});
        square.clothFreedom.push_back(corner.y());
    }
    square.indices = {0, 1, 2, 2, 1, 3};
    MapGlobeVehiclePrimitive plain = square;
    plain.clothFreedom.clear();
    asset.meshes = {{square, plain}};
    mapGlobeRefineCloth(asset);
    const MapGlobeVehiclePrimitive &finer = asset.meshes[0][0];
    CHECK(finer.vertices.size() == 9 && finer.indices.size() == 24 && finer.clothFreedom.size() == 9 && finer.joints.size() == 9);
    CHECK(finer.clothBetween.size() == 5 && finer.clothTriangles.size() == 6 && asset.meshes[0][1].vertices.size() == 4);
    for (std::size_t i = 0; i < finer.clothBetween.size(); ++i)
    {
        const QVector3D half = 0.5f * (corners[finer.clothBetween[i][0]] + corners[finer.clothBetween[i][1]]);
        CHECK((finer.vertices[qsizetype(4 + i)].position - half).length() < 1e-6f);
        CHECK(std::abs(finer.weights[4 + i][0] + finer.weights[4 + i][1] - 1.0f) < 1e-6f);
    }
    mapGlobeRefineCloth(asset);
    CHECK(asset.meshes[0][0].vertices.size() == 9);
    return 0;
}

int main()
{
    CHECK(testRefinedCloth() == 0);
    const QSize viewport(1280, 720);
    constexpr double lon = 8.6821, lat = 50.1109;
    MapModel model;
    model.setCenter(lon, lat);
    model.setViewMode(MapViewMode::Globe, viewport);
    model.setViewGlobeDistanceM(5000.0);

    const GeoWgs84Ellipsoid::EcefPositionD ecef =
        GeoWgs84Ellipsoid::geodeticToEcefD(lon, lat, 2.0);
    MapGlobeEyePose eye;
    eye.eye = ecef;
    eye.ground_walk = true;
    model.setGlobeEyePose(eye);
    MapGlobeSurfacePreparation surface(&model);
    surface.setRenderOriginEcef(ecef);
    MapGlobeTerrainPhysics physics;
    CHECK(MapGlobeTerrainPhysics::enabled());
    MapGlobeWalking walking(lon, lat, 2.0, 0.0);
    using Step = MapGlobeWalkingStep;
    const auto distance = [](const auto &a, const auto &b) {
        return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
    };
    CHECK(physics.advanceWalking(surface, walking, 0, 1, 1, false) == Step::Waiting);
    CHECK(walking.latitudeDeg() == lat && walking.groundHeightM() == 2.0);
    CHECK(!physics.sync(surface, eye));
    CHECK(physics.bodyCount() == 0);
    CHECK(surface.prepareVisibleWindow(viewport));

    // The full retained window may be far larger than the collision radius.
    // The real Jolt world must accept nearby flattened terrain meshes.
    const auto settle = [&]() {
        for (std::size_t i = 0; i <= MapGlobeTerrainBodyCache::MaximumBodies /
                                      MapGlobeTerrainBodyCache::BuildBudget; ++i)
            if (!physics.sync(surface, eye)) return true;
        return false;
    };
    CHECK(settle());
    const std::size_t count = physics.bodyCount();
    CHECK(count > 0 && count <= MapGlobeTerrainBodyCache::MaximumBodies);
    CHECK(physics.coverageReady());
    CHECK(!physics.sync(surface, eye) && physics.bodyCount() == count);

    const auto revisions = protectedRevisions(surface);
    CHECK(revisions.size() == count);
    // Compare the actual retained collision tile IDs and revisions while
    // looking in the opposite direction: no body replacement is needed.
    eye.orientation = QQuaternion::fromAxisAndAngle(0.0f, 1.0f, 0.0f, 180.0f);
    model.setGlobeEyePose(eye);
    surface.prepareVisibleWindow(viewport);
    CHECK(protectedRevisions(surface) == revisions);
    CHECK(!physics.sync(surface, eye) && physics.bodyCount() == count && physics.coverageReady());

    // Spawn on the retained collider, not at the provisional camera height.
    CHECK(physics.advanceWalking(surface, walking, 0, 0, 0, false) == Step::Moved);
    CHECK(std::abs(walking.groundHeightM()) < 0.15);
    for (int i = 0; i < 60; ++i)
        CHECK(physics.advanceWalking(surface, walking, 0, 0, 1.0/60.0, false) != Step::Waiting);
    const auto standing = walking.feetPosition();
    for (int i = 0; i < 60; ++i)
        CHECK(physics.advanceWalking(surface, walking, 0, 1, 1.0/60.0, false) != Step::Waiting);
    CHECK(walking.latitudeDeg() > lat);
    CHECK(std::abs(distance(standing, walking.feetPosition()) - MapGlobeWalking::WalkSpeedMps) < 0.2);

    walking.look(90.0, 40.0);
    const auto before_run = walking.feetPosition();
    const double lon_before_run = walking.longitudeDeg();
    for (int i = 0; i < 60; ++i)
        CHECK(physics.advanceWalking(surface, walking, 0, 1, 1.0/60.0, true) != Step::Waiting);
    CHECK(walking.longitudeDeg() > lon_before_run);
    CHECK(std::abs(distance(before_run, walking.feetPosition()) - MapGlobeWalking::RunSpeedMps) < 0.25);
    CHECK(walking.headingDeg() == 90.0 && walking.elevationDeg() == 40.0);
    eye = walking.eyePose();
    double eye_lon = 0.0, eye_lat = 0.0, eye_height = 0.0;
    CHECK(GeoWgs84Ellipsoid::ecefToGeodetic(eye.eye, &eye_lon, &eye_lat, &eye_height));
    CHECK(std::abs(eye_height - walking.groundHeightM() - MapGlobeWalking::EyeHeightM) < 0.001);

    // Render-origin rebasing invalidates old retained positions, not the
    // fixed physics anchor. No bodies may survive an invalid window.
    model.setGlobeEyePose(eye);
    const auto before_pause = walking.feetPosition();
    CHECK(surface.setRenderOriginEcef({ecef.x + 10, ecef.y, ecef.z}));
    CHECK(physics.advanceWalking(surface, walking, 0, 1, 1.0, true) == Step::Waiting);
    CHECK(!physics.sync(surface, eye) && physics.bodyCount() == 0);
    CHECK(physics.advanceWalking(surface, walking, 0, 1, 1.0, true) == Step::Waiting);
    CHECK(distance(before_pause, walking.feetPosition()) < 1e-6);
    CHECK(surface.prepareVisibleWindow(viewport));
    CHECK(protectedRevisions(surface) != revisions);
    CHECK(settle() && physics.bodyCount() > 0 && physics.coverageReady());
    // Waiting seconds were not queued; the next step is at normal speed.
    CHECK(physics.advanceWalking(surface, walking, 0, 1, 1.0/60.0, true) != Step::Waiting);
    CHECK(distance(before_pause, walking.feetPosition()) < 0.2);

    // A real Jolt body for a spawned vehicle, with heading 90 degrees:
    // asset length is now along east. The walker must stop at its end.
    const MapGlobeVehicleBounds bounds{{-0.8,0,-2},{0.8,2.4,2}};
    const auto before_vehicle = walking.feetPosition();
    double vehicle_lon = 0.0, vehicle_lat = 0.0;
    CHECK(GeoWgs84Ellipsoid::offsetGeodetic(walking.longitudeDeg(), walking.latitudeDeg(),
        5.0, 0.0, &vehicle_lon, &vehicle_lat));
    double far_lon = 0.0, far_lat = 0.0;
    CHECK(GeoWgs84Ellipsoid::offsetGeodetic(walking.longitudeDeg(), walking.latitudeDeg(),
        500.0, 0.0, &far_lon, &far_lat));
    std::vector<MapGlobeVehiclePlacement> vehicles{
        {1, vehicle_lon, vehicle_lat, 0, 90}, {2, far_lon, far_lat, 0, 90}};
    eye = walking.eyePose();
    physics.syncVehicleColliders(surface, vehicles, bounds, eye);
    CHECK(physics.vehicleColliderCount() == 1);
    CHECK(physics.captureVehicleStates(vehicles));
    CHECK(vehicles[0].physical_state.has_value() && !vehicles[1].physical_state);
    CHECK(vehicles[0].wheel_states.has_value() && !vehicles[1].wheel_states);
    const auto heightOf = [](const aowis::physics::BodyState &state) {
        double lon = 0, lat = 0, height = 0;
        const auto center = state.center;
        if (!GeoWgs84Ellipsoid::ecefToGeodetic(
            GeoWgs84Ellipsoid::EcefPositionD{center.x,center.y,center.z}, &lon,&lat,&height))
            return std::numeric_limits<double>::quiet_NaN();
        return height;
    };
    const double spawn_height = heightOf(*vehicles[0].physical_state);
    CHECK(spawn_height > 1.3);
    // With no movement input the car is still advanced and published.
    for (int i = 0; i < 180; ++i)
    {
        CHECK(physics.advanceWalking(surface, walking, 0, 0, 1.0/60.0, false) != Step::Waiting);
        physics.captureVehicleStates(vehicles);
    }
    const double rest_height = heightOf(*vehicles[0].physical_state);
    CHECK(rest_height < spawn_height - 0.05);
    CHECK(std::abs(rest_height - 1.2) < 0.2);
    CHECK(!vehicles[1].physical_state); // outside the simulated footprint
    // Repeated inventory sync must retain exactly one nearby body.
    physics.syncVehicleColliders(surface, vehicles, bounds, eye);
    CHECK(physics.vehicleColliderCount() == 1);
    CHECK(!physics.setVehicleDriveInput(2, {1,0})); // outside local world
    CHECK(!physics.setVehicleDriveInput(1, {2,0})); // invalid demand
    CHECK(physics.setVehicleDriveInput(1, {1,0}));
    // Do not advance this command before the rebase. The interruption
    // must park the vehicle; otherwise it will drive away on resume.
    // A render-origin rebase drops stale terrain geometry, not the
    // fixed-world vehicle body. No duplicate is made after rebuilding.
    model.setGlobeEyePose(eye);
    CHECK(surface.setRenderOriginEcef({eye.eye.x + 5.0, eye.eye.y, eye.eye.z}));
    CHECK(!physics.sync(surface, eye) && !physics.coverageReady());
    CHECK(physics.vehicleColliderCount() == 1);
    CHECK(!physics.setVehicleDriveInput(1, {1,0})); // cannot queue drive
    const auto paused_vehicle = *vehicles[0].physical_state;
    CHECK(physics.advanceWalking(surface, walking, 0, 0, 1.0, false) == Step::Waiting);
    CHECK(!physics.captureVehicleStates(vehicles));
    CHECK(distance(paused_vehicle.center,vehicles[0].physical_state->center) < 1e-6);
    CHECK(surface.prepareVisibleWindow(viewport));
    CHECK(settle() && physics.coverageReady());
    physics.syncVehicleColliders(surface, vehicles, bounds, eye);
    CHECK(physics.vehicleColliderCount() == 1);
    for (int i = 0; i < 120; ++i)
    {
        CHECK(physics.advanceWalking(surface, walking, 0, 1, 1.0/60.0, true) != Step::Waiting);
        physics.captureVehicleStates(vehicles);
    }
    const double blocked_distance = distance(before_vehicle, walking.feetPosition());
    CHECK(blocked_distance > 2.1 && blocked_distance < 3.2);
    CHECK(std::abs(walking.groundHeightM()) < 0.2);

    // Clearing the placement removes the blocking body before the next step.
    physics.clearVehicleColliders();
    CHECK(physics.vehicleColliderCount() == 0);
    CHECK(!physics.setVehicleDriveInput(1, {1,0}));
    for (int i = 0; i < 90; ++i)
        CHECK(physics.advanceWalking(surface, walking, 0, 1, 1.0/60.0, true) != Step::Waiting);
    CHECK(distance(before_vehicle, walking.feetPosition()) > 7.5);
    // Recreate from the retained physical state, not the original spawn.
    const auto saved_vehicle = *vehicles[0].physical_state;
    physics.syncVehicleColliders(surface, vehicles, bounds, walking.eyePose());
    CHECK(physics.vehicleColliderCount() == 1);
    physics.syncVehicleColliders(surface, {}, bounds, walking.eyePose());
    CHECK(physics.vehicleColliderCount() == 0);
    physics.syncVehicleColliders(surface, vehicles, bounds, walking.eyePose());
    CHECK(physics.vehicleColliderCount() == 1);

    eye.ground_walk = false;
    CHECK(!physics.sync(surface, eye) && physics.bodyCount() == 0 && !physics.coverageReady());
    CHECK(physics.vehicleColliderCount() == 0);
    CHECK(physics.advanceWalking(surface, walking, 0, 1, 1.0, false) == Step::Waiting);
    eye.ground_walk = true;
    CHECK(settle() && physics.bodyCount() > 0);
    physics.syncVehicleColliders(surface, vehicles, bounds, eye);
    CHECK(physics.vehicleColliderCount() == 1);
    physics.captureVehicleStates(vehicles);
    CHECK(distance(vehicles[0].physical_state->center,saved_vehicle.center) < 0.002);
    CHECK(distance(vehicles[0].physical_state->axisY,saved_vehicle.axisY) < 0.001);
    CHECK(distance(vehicles[0].physical_state->linearVelocity,saved_vehicle.linearVelocity) < 0.001);
    // Spawn real grounded characters at the side and front in turn.
    // The old instant side-entry shortcut must not work even with both
    // animated entrances available. Reset to place a fresh capsule,
    // rather than teleporting only the published walking camera.
    const auto walkerAt = [&](aowis::physics::Vector point) {
        const auto feet = MapGlobeBoarding::fromModel(*vehicles[0].physical_state,bounds,point);
        double lon=0,lat=0,height=0;
        GeoWgs84Ellipsoid::ecefToGeodetic(
            GeoWgs84Ellipsoid::EcefPositionD{feet.x,feet.y,feet.z},&lon,&lat,&height);
        return MapGlobeWalking(lon,lat,height,90);
    };
    const auto spawnWalker = [&](MapGlobeWalking &walker) {
        physics.reset();
        eye = walker.eyePose();
        model.setGlobeEyePose(eye);
        surface.prepareVisibleWindow(viewport);
        if (!settle() || !physics.coverageReady()) return false;
        physics.syncVehicleColliders(surface,vehicles,bounds,eye);
        for (int i=0;i<120;++i)
        {
            if (physics.advanceWalking(surface,walker,0,0,1.0/60.0,false) == Step::Waiting)
                return false;
            physics.captureVehicleStates(vehicles);
        }
        return true;
    };
    MapGlobeWalking sideWalker = walkerAt({1.8,.05,0});
    CHECK(spawnWalker(sideWalker));
    const std::function<bool(const MapGlobeWalking &,bool)> sherpInReach = [&](const MapGlobeWalking &who,bool rig) {
        return physics.vehicleInReach(who,bounds,vehicles,MapGlobeVehicleKind::Sherp,rig,rig);
    };
    CHECK(!sherpInReach(sideWalker,true));
    CHECK(!physics.toggleDriving(surface,sideWalker,bounds,true,vehicles,true));
    CHECK(!physics.drivingVehicle() && !sideWalker.drivingVehicle() && !sideWalker.boardingVehicle());
    MapGlobeWalking driver = walkerAt({MapGlobeBoarding::EntranceX,.05,MapGlobeBoarding::StagingForward});
    CHECK(spawnWalker(driver));
    // Missing rigs no longer allow instant access, even from the front.
    CHECK(!sherpInReach(driver,false) && sherpInReach(driver,true));
    CHECK(!physics.toggleDriving(surface,driver,bounds,false,vehicles,false));
    CHECK(physics.toggleDriving(surface,driver,bounds,true,vehicles,true));
    CHECK(!sherpInReach(driver,true));
    CHECK(driver.boardingVehicle() && !driver.drivingVehicle());
    for (int i=0;i<360 && driver.boardingVehicle();++i)
    {
        const auto sample=physics.boardingSample();
        CHECK(sample && !sample->rear);
        CHECK(physics.advanceWalking(surface,driver,0,0,1.0/60.0,false) == Step::Moved);
        physics.captureVehicleStates(vehicles);
    }
    CHECK(driver.drivingVehicle() && physics.drivingVehicle() && !driver.boardingVehicle() && driver.cockpitCamera());
    CHECK(!physics.takeBoardingInterrupted());
    driver.toggleDrivingCamera();
    CHECK(physics.advanceWalking(surface,driver,0,0,1.0/60.0,false) != Step::Waiting);
    const MapGlobeChaseDiagnostics initial_camera = physics.chaseDiagnostics();
    CHECK(initial_camera.coverage_ready && initial_camera.radial_casts > 0);
    CHECK(initial_camera.mode == MapGlobeChaseMode::Chase ||
          initial_camera.mode == MapGlobeChaseMode::Retracted ||
          initial_camera.mode == MapGlobeChaseMode::Raised);
    CHECK(initial_camera.requested_distance_m >= initial_camera.minimum_distance_m);
    CHECK(initial_camera.published_distance_m >= initial_camera.minimum_distance_m-1e-6);
    CHECK(initial_camera.terrain_samples == 0 && initial_camera.unknown_samples == 0);
    driver.toggleDrivingCamera();
    CHECK(physics.advanceWalking(surface,driver,0,0,1.0/60.0,false) != Step::Waiting);
    CHECK(physics.chaseDiagnostics().mode == MapGlobeChaseMode::Cockpit);
    CHECK(physics.chaseDiagnostics().radial_casts == 0 && physics.chaseDiagnostics().sweep_casts == 0);
    driver.toggleDrivingCamera();
    CHECK(physics.advanceWalking(surface,driver,0,0,1.0/60.0,false) != Step::Waiting);
    CHECK(physics.chaseDiagnostics().mode == MapGlobeChaseMode::Chase ||
          physics.chaseDiagnostics().mode == MapGlobeChaseMode::Retracted ||
          physics.chaseDiagnostics().mode == MapGlobeChaseMode::Raised);
    // Interrupt retained terrain while seated. The latest status must
    // become waiting, not report the preceding collision solve as fresh.
    eye = driver.eyePose();
    model.setGlobeEyePose(eye);
    CHECK(surface.setRenderOriginEcef({eye.eye.x+12,eye.eye.y,eye.eye.z}));
    CHECK(physics.advanceWalking(surface,driver,0,0,1.0/60.0,false) == Step::Waiting);
    CHECK(physics.chaseDiagnostics().mode == MapGlobeChaseMode::Waiting);
    CHECK(!physics.chaseDiagnostics().coverage_ready && physics.chaseDiagnostics().radial_casts == 0);
    CHECK(!physics.sync(surface,eye) && !physics.coverageReady());
    CHECK(surface.prepareVisibleWindow(viewport));
    CHECK(settle() && physics.coverageReady());
    physics.syncVehicleColliders(surface,vehicles,bounds,eye);
    CHECK(physics.advanceWalking(surface,driver,0,0,1.0/60.0,false) != Step::Waiting);
    CHECK(physics.chaseDiagnostics().coverage_ready && physics.chaseDiagnostics().radial_casts > 0);
    physics.captureVehicleStates(vehicles);
    const auto boarded = *vehicles[0].physical_state;
    bool spun = false;
    for (int i=0; i<120; ++i)
    {
        CHECK(physics.advanceWalking(surface,driver,0,1,1.0/60.0,false) != Step::Waiting);
        physics.captureVehicleStates(vehicles);
        CHECK(vehicles[0].wheel_states);
        spun = spun || std::any_of(vehicles[0].wheel_states->begin(),vehicles[0].wheel_states->end(),
            [](const aowis::physics::VehicleWheelState &wheel) { return std::abs(wheel.angularVelocity)>0.1; });
    }
    CHECK(distance(boarded.center,vehicles[0].physical_state->center) > 0.5);
    CHECK(spun);
    // Released controls coast to a stop instead of applying the parking brake.
    for (int i=0; i<360; ++i)
    {
        CHECK(physics.advanceWalking(surface,driver,0,0,1.0/60.0,false) != Step::Waiting);
        physics.captureVehicleStates(vehicles);
    }
    // Exit from the chase view into the scripted cockpit sequence.
    // Retry after cancellation must free the first reserved capsule.
    CHECK(physics.toggleDriving(surface,driver,bounds,true,vehicles,true));
    CHECK(physics.drivingVehicle() && driver.drivingVehicle() && driver.boardingVehicle() && driver.cockpitCamera());
    CHECK(physics.boardingSample() && !physics.boardingSample()->rear
        && physics.boardingSample()->stage == MapGlobeBoarding::Stage::ExitOpen);
    CHECK(!physics.setVehicleDriveInput(vehicles[0].id,{1,0}));
    for (int i=0;i<30;++i)
        CHECK(physics.advanceWalking(surface,driver,0,1,1.0/60.0,false) == Step::Moved);
    CHECK(physics.toggleDriving(surface,driver,bounds,true,vehicles,true));
    CHECK(physics.drivingVehicle() && driver.drivingVehicle() && !driver.boardingVehicle());
    CHECK(!physics.boardingSample());
    CHECK(physics.toggleDriving(surface,driver,bounds,true,vehicles,true));
    bool descending = false;
    int exit_ticks = 0;
    for (;exit_ticks<240 && driver.boardingVehicle();++exit_ticks)
    {
        const auto current = physics.boardingSample();
        CHECK(current && physics.drivingVehicle());
        descending = descending || current->stage == MapGlobeBoarding::Stage::Descend;
        if (current->stage == MapGlobeBoarding::Stage::Descend)
            CHECK(current->door_seconds == MapGlobeEntranceTimes.back());
        const auto previous_eye = driver.eyePose().eye;
        CHECK(physics.advanceWalking(surface,driver,0,0,1.0/60.0,false) == Step::Moved);
        if (!driver.boardingVehicle())
            CHECK(distance(previous_eye,driver.headPose().eye) < .02);
        physics.captureVehicleStates(vehicles);
    }
    CHECK(descending && exit_ticks <= 211 && !driver.boardingVehicle() && !physics.drivingVehicle());
    CHECK(!physics.takeBoardingInterrupted() && !driver.drivingVehicle() && !physics.boardingSample());
    const auto exited = driver.feetPosition();
    CHECK(vehicles[0].physical_state);
    const auto exit_local = MapGlobeBoarding::toModel(*vehicles[0].physical_state,bounds,
        {exited.x,exited.y,exited.z});
    CHECK(std::abs(exit_local.x-MapGlobeBoarding::EntranceX)<.5
          && std::abs(exit_local.z-MapGlobeBoarding::StagingForward)<.5);
    CHECK(std::abs(driver.groundHeightM()) < .2);
    const QVector3D look = driver.eyePose().orientation.rotatedVector(QVector3D(0,0,-1));
    const double facing = MapGlobeBoarding::dot({look.x(),look.y(),look.z()},vehicles[0].physical_state->axisZ);
    CHECK(facing > .55 && facing < .86);
    // He drove in the chase view, so the camera now follows him on foot.
    CHECK(driver.followCamera());
    for (int i=0;i<90;++i)
        CHECK(physics.advanceWalking(surface,driver,0,0,1.0/60.0,false) != Step::Waiting);
    CHECK(!physics.playerAirborne() && driver.playerFigureVisible());
    // From behind him over flat ground nothing limits the camera ...
    CHECK(driver.followDistanceM() > 3.3);
    // ... looking up steeply, the ground does.
    CHECK(driver.look(0,70));
    CHECK(physics.advanceWalking(surface,driver,0,0,1.0/60.0,false) == Step::Moved);
    CHECK(driver.followDistanceM() > 1.0 && driver.followDistanceM() < 1.6);
    CHECK(driver.look(0,-70));
    for (int i=0;i<120;++i)
        physics.advanceWalking(surface,driver,0,0,1.0/60.0,false);
    CHECK(driver.followDistanceM() > 3.3);
    // With his back to the vehicle the camera stays in front of its hull.
    double closest = 10.0;
    for (int i=0;i<24;++i)
    {
        CHECK(driver.look(15,0));
        physics.advanceWalking(surface,driver,0,0,1.0/60.0,false);
        closest = std::min(closest,driver.followDistanceM());
    }
    CHECK(closest > .1 && closest < 2.0);
    driver.toggleWalkingCamera();
    CHECK(!driver.followCamera() && distance(driver.eyePose().eye,driver.headPose().eye) < 1e-6);
    // Immediately after the landing, walk away from the partly faced
    // vehicle without waiting for the independent entrance closure.
    for (int i=0;i<6;++i)
        CHECK(physics.advanceWalking(surface,driver,0,-1,1.0/60.0,false) != Step::Waiting);
    CHECK(distance(exited,driver.feetPosition()) > .05);
    // Non-articulated assets must not bypass the entrance animation.
    CHECK(!physics.toggleDriving(surface,driver,bounds));
    CHECK(!driver.drivingVehicle() && !physics.drivingVehicle() && !driver.boardingVehicle());
    CHECK(physics.chaseDiagnostics().mode == MapGlobeChaseMode::Inactive);
    CHECK(std::abs(driver.groundHeightM()) < 0.2);

    physics.reset();
    CHECK(physics.bodyCount() == 0 && !physics.coverageReady() && physics.vehicleColliderCount() == 0);

    // Spawn a fresh walker behind the retained stopped vehicle. The
    // rear entrance must reserve the real ground character, open the
    // rear leaf only, traverse the cabin, and arrive at the cockpit.
    CHECK(vehicles[0].physical_state);
    const auto rearFeet = MapGlobeBoarding::fromModel(*vehicles[0].physical_state,bounds,
        {0,.05,MapGlobeBoarding::RearStagingForward});
    double rear_lon=0.0,rear_lat=0.0,rear_height=0.0;
    CHECK(GeoWgs84Ellipsoid::ecefToGeodetic(
        GeoWgs84Ellipsoid::EcefPositionD{rearFeet.x,rearFeet.y,rearFeet.z},
        &rear_lon,&rear_lat,&rear_height));
    MapGlobeWalking rearWalker(rear_lon,rear_lat,rear_height,0);
    eye = rearWalker.eyePose();
    model.setGlobeEyePose(eye);
    surface.prepareVisibleWindow(viewport);
    CHECK(settle() && physics.coverageReady());
    physics.syncVehicleColliders(surface,vehicles,bounds,eye);
    for (int i=0;i<120;++i)
    {
        CHECK(physics.advanceWalking(surface,rearWalker,0,0,1.0/60.0,false) != Step::Waiting);
        physics.captureVehicleStates(vehicles);
    }
    CHECK(physics.toggleDriving(surface,rearWalker,bounds,true,vehicles,true));
    CHECK(rearWalker.boardingVehicle() && !rearWalker.drivingVehicle());
    CHECK(physics.boardingSample() && physics.boardingSample()->rear);
    // Cancel partway through the approach, then retry with a clear path.
    for (int i=0;i<20;++i)
        CHECK(physics.advanceWalking(surface,rearWalker,0,0,1.0/60.0,false) == Step::Moved);
    CHECK(physics.toggleDriving(surface,rearWalker,bounds,true,vehicles,true));
    CHECK(!rearWalker.boardingVehicle() && !physics.drivingVehicle());
    CHECK(!physics.boardingSample());
    CHECK(physics.toggleDriving(surface,rearWalker,bounds,true,vehicles,true));
    bool traversed = false, rearOpened = false;
    for (int i=0;i<360 && rearWalker.boardingVehicle();++i)
    {
        const auto sample = physics.boardingSample();
        CHECK(sample && sample->rear);
        rearOpened = rearOpened || sample->door_seconds >= MapGlobeRearEntranceSeconds-1e-6;
        traversed = traversed || sample->stage == MapGlobeBoarding::Stage::Traverse;
        CHECK(physics.advanceWalking(surface,rearWalker,0,0,1.0/60.0,false) == Step::Moved);
        physics.captureVehicleStates(vehicles);
    }
    CHECK(rearOpened && traversed && !rearWalker.boardingVehicle()
        && rearWalker.drivingVehicle() && physics.drivingVehicle() && rearWalker.cockpitCamera());
    CHECK(!physics.takeBoardingInterrupted());
    const auto rearEye = rearWalker.eyePose().eye;
    const auto seatEye = MapGlobeBoarding::fromModel(*vehicles[0].physical_state,bounds,MapGlobeBoarding::DriverEye.eye);
    CHECK(distance(rearEye,seatEye) < .02);
    // Two actual stopped vehicle bodies block the front and rear landing
    // areas. Neither exit may alter occupancy, camera or reservation.
    const auto addBlocker = [&](std::uint64_t id,double z) {
        const auto position = MapGlobeBoarding::fromModel(*vehicles[0].physical_state,bounds,{0,0,z});
        double lon=0,lat=0,height=0;
        if (!GeoWgs84Ellipsoid::ecefToGeodetic(
            GeoWgs84Ellipsoid::EcefPositionD{position.x,position.y,position.z},&lon,&lat,&height))
            return false;
        vehicles.push_back({id,lon,lat,0,vehicles[0].heading});
        return true;
    };
    CHECK(addBlocker(3,5.1) && addBlocker(4,-5.35));
    physics.syncVehicleColliders(surface,vehicles,bounds,rearWalker.eyePose());
    CHECK(physics.vehicleColliderCount() == 3);
    for (int i=0;i<180;++i)
    {
        CHECK(physics.advanceWalking(surface,rearWalker,0,0,1.0/60.0,false) != Step::Waiting);
        physics.captureVehicleStates(vehicles);
    }
    const auto blockedEye = rearWalker.eyePose().eye;
    CHECK(!physics.toggleDriving(surface,rearWalker,bounds,true,vehicles,true));
    CHECK(physics.drivingVehicle() && rearWalker.drivingVehicle() && !rearWalker.boardingVehicle());
    CHECK(!physics.boardingSample() && distance(blockedEye,rearWalker.eyePose().eye)<1e-6);
    // Remove only the rear blocker. The front is still unavailable,
    // so one Enter must start the rear exit without releasing occupancy.
    vehicles.pop_back();
    physics.syncVehicleColliders(surface,vehicles,bounds,rearWalker.eyePose());
    CHECK(physics.vehicleColliderCount() == 2);
    CHECK(!physics.toggleDriving(surface,rearWalker,bounds,true,vehicles,false));
    CHECK(physics.toggleDriving(surface,rearWalker,bounds,true,vehicles,true));
    CHECK(physics.boardingSample() && physics.boardingSample()->rear);
    CHECK(physics.boardingSample()->stage == MapGlobeBoarding::Stage::ExitOpen);
    CHECK(physics.drivingVehicle() && rearWalker.boardingVehicle());
    const auto initialRearExitEye = rearWalker.eyePose().eye;
    for (int i=0;i<20;++i)
        CHECK(physics.advanceWalking(surface,rearWalker,0,0,1.0/60.0,false) == Step::Moved);
    CHECK(physics.boardingSample() && physics.boardingSample()->stage == MapGlobeBoarding::Stage::ExitOpen);
    CHECK(physics.boardingSample()->door_seconds > 0.0 && physics.boardingSample()->door_seconds < MapGlobeRearEntranceSeconds);
    CHECK(distance(initialRearExitEye,rearWalker.eyePose().eye) > .10);
    // Cancellation frees the reservation so the same rear exit can retry.
    CHECK(physics.toggleDriving(surface,rearWalker,bounds,true,vehicles,true));
    CHECK(physics.drivingVehicle() && !rearWalker.boardingVehicle() && !physics.boardingSample());
    CHECK(physics.toggleDriving(surface,rearWalker,bounds,true,vehicles,true));
    bool rearDescending = false;
    int rearExitTicks = 0;
    for (;rearExitTicks<240 && rearWalker.boardingVehicle();++rearExitTicks)
    {
        const auto sample = physics.boardingSample();
        CHECK(sample && sample->rear && physics.drivingVehicle());
        if (sample->stage == MapGlobeBoarding::Stage::Descend)
        {
            rearDescending = true;
            CHECK(sample->door_seconds == MapGlobeRearEntranceSeconds);
        }
        const auto previous_eye = rearWalker.eyePose().eye;
        CHECK(physics.advanceWalking(surface,rearWalker,0,0,1.0/60.0,false) == Step::Moved);
        if (!rearWalker.boardingVehicle())
            CHECK(distance(previous_eye,rearWalker.eyePose().eye) < .02);
        physics.captureVehicleStates(vehicles);
    }
    CHECK(rearExitTicks <= 217);
    CHECK(rearDescending && !rearWalker.boardingVehicle() && !rearWalker.drivingVehicle() && !physics.drivingVehicle());
    CHECK(!physics.takeBoardingInterrupted());
    const auto rearExited = rearWalker.feetPosition();
    const auto rearExitLocal = MapGlobeBoarding::toModel(*vehicles[0].physical_state,bounds,
        {rearExited.x,rearExited.y,rearExited.z});
    CHECK(std::abs(rearExitLocal.x)<.5 && std::abs(rearExitLocal.z-MapGlobeBoarding::RearStagingForward)<.5);
    const QVector3D rearLook = rearWalker.eyePose().orientation.rotatedVector(QVector3D(0,0,-1));
    const double rearFacing = MapGlobeBoarding::dot({rearLook.x(),rearLook.y(),rearLook.z()},vehicles[0].physical_state->axisZ);
    CHECK(rearFacing < -.55 && rearFacing > -.86);
    for (int i=0;i<6;++i)
        CHECK(physics.advanceWalking(surface,rearWalker,0,-1,1.0/60.0,false) != Step::Waiting);
    CHECK(distance(rearExited,rearWalker.feetPosition()) > .05);
    physics.reset();

    // Mixed inventory: a two-wheel bike and a SHERP share one physics
    // session; side mount selects the bike, then toggles the rider with C.
    const MapGlobeVehicleBounds bikeBounds{{-.487,.002,-1.142},{.487,1.510,1.168}};
    aowis::physics::VehicleCollisionShape motorcycle;
    motorcycle.motorcycle = true;
    motorcycle.chassisCenter = {0,.025,.053};
    motorcycle.chassisHalfExtent = {.30,.37,.62};
    motorcycle.wheels[0] = {{0,-.391,-.792},.363,.090};
    motorcycle.wheels[1] = {{0,-.407,.808},.347,.125};
    motorcycle.characterBoxes = {{{0,.464,-.347},{.45,.09,.13},0}};
    double side_lon=lon,side_lat=lat,car_lon=lon,car_lat=lat;
    CHECK(GeoWgs84Ellipsoid::offsetGeodetic(lon,lat,1.1,-.4,&side_lon,&side_lat));
    CHECK(GeoWgs84Ellipsoid::offsetGeodetic(lon,lat,9.0,0,&car_lon,&car_lat));
    MapGlobeWalking rider(side_lon,side_lat,.05,270);
    eye = rider.eyePose();
    model.setCenter(lon,lat);
    model.setGlobeEyePose(eye);
    CHECK(surface.prepareVisibleWindow(viewport));
    CHECK(settle() && physics.coverageReady());
    vehicles = {{20,lon,lat,0,0},{21,car_lon,car_lat,0,0}};
    vehicles[0].kind = MapGlobeVehicleKind::Motorbike;
    physics.syncVehicleColliders(surface,vehicles,bounds,eye,nullptr,bikeBounds,&motorcycle);
    CHECK(physics.vehicleColliderCount()==2);
    for (int i=0;i<240;++i)
    {
        CHECK(physics.advanceWalking(surface,rider,0,0,1.0/60,false)!=Step::Waiting);
        physics.captureVehicleStates(vehicles);
    }
    CHECK(vehicles[0].wheel_states && (*vehicles[0].wheel_states)[0].grounded
        && (*vehicles[0].wheel_states)[1].grounded && !(*vehicles[0].wheel_states)[2].grounded);
    CHECK(physics.vehicleInReach(rider,bikeBounds,vehicles,MapGlobeVehicleKind::Motorbike)
        && !physics.vehicleInReach(rider,bikeBounds,vehicles,MapGlobeVehicleKind::Buggy));
    CHECK(physics.toggleMotorbikeDriving(surface,rider,bikeBounds,vehicles));
    CHECK(!physics.vehicleInReach(rider,bikeBounds,vehicles,MapGlobeVehicleKind::Motorbike));
    CHECK(rider.drivingVehicle() && rider.cockpitCamera() && physics.occupiedMotorbike()
        && physics.occupiedVehicleId()==20 && !physics.seatedFigureVisible());
    rider.toggleDrivingCamera();
    CHECK(physics.advanceWalking(surface,rider,0,0,1.0/60,false)!=Step::Waiting);
    CHECK(!rider.cockpitCamera() && physics.seatedFigureVisible());
    rider.toggleDrivingCamera();
    CHECK(physics.advanceWalking(surface,rider,0,0,1.0/60,false)!=Step::Waiting);
    CHECK(rider.cockpitCamera() && !physics.seatedFigureVisible());
    for (int i=0;i<60;++i)
        CHECK(physics.advanceWalking(surface,rider,0,0,1.0/60,false)!=Step::Waiting);
    CHECK(physics.toggleMotorbikeDriving(surface,rider,bikeBounds,vehicles));
    CHECK(!rider.drivingVehicle() && !physics.drivingVehicle() && !physics.seatedFigureVisible());
    CHECK(physics.advanceWalking(surface,rider,0,0,1.0/60,false)!=Step::Waiting);

    // The companion turns up beside the player, follows and crouches with him.
    // On the motorbike he sits behind the driver, and he is back on his feet afterwards.
    using Place = MapGlobeTerrainPhysics::Companion::Place;
    const std::function<double()> apart = [&]() {
        const GeoWgs84Ellipsoid::EcefPositionD a = physics.companions()[0].feet, b = rider.feetPosition();
        return std::hypot(a.x-b.x,a.y-b.y,a.z-b.z);
    };
    const std::function<bool(int,double,bool)> walk = [&](int steps,double forward,bool running) {
        for (int i=0;i<steps;++i)
            if (physics.advanceWalking(surface,rider,0,forward,1.0/60,running)==Step::Waiting) return false;
        return true;
    };
    CHECK(physics.companions().empty() && !physics.dismissCompanion());
    CHECK(physics.callCompanion());
    CHECK(walk(30,0,false) && physics.companions().size()==1 && physics.companions()[0].place==Place::OnFoot && physics.companions()[0].arrivals==1);
    CHECK(apart()>1.0 && apart()<3.5 && !physics.companions()[0].airborne);
    CHECK(physics.toggleMotorbikeDriving(surface,rider,bikeBounds,vehicles) && walk(5,0,false));
    CHECK(physics.companions()[0].place==Place::Riding);
    for (int i=0;i<60;++i) CHECK(physics.advanceWalking(surface,rider,0,0,1.0/60,false)!=Step::Waiting);
    CHECK(physics.toggleMotorbikeDriving(surface,rider,bikeBounds,vehicles));
    CHECK(walk(420,1,false) && apart()>1.2 && apart()<4.5 && physics.companions()[0].place==Place::OnFoot && physics.companions()[0].arrivals==2);
    rider.setCrouch(true);
    CHECK(walk(60,0,false) && rider.crouchShare()==1.0 && physics.companions()[0].crouched);
    const GeoWgs84Ellipsoid::EcefPositionD before = rider.feetPosition();
    CHECK(walk(60,-1,true)); // away from the parked SHERP
    const GeoWgs84Ellipsoid::EcefPositionD after = rider.feetPosition();
    CHECK(std::abs(std::hypot(after.x-before.x,after.y-before.y,after.z-before.z)-MapGlobeWalkingMotion::CrouchSpeedMps)<.1);
    rider.setCrouch(false);
    CHECK(walk(60,0,false) && rider.crouchShare()==0.0 && !physics.companions()[0].crouched);
    for (const std::pair<MapGlobeStance,double> &low : {std::pair{MapGlobeStance::AllFours,MapGlobeWalkingMotion::AllFoursSpeedMps},
                                                        std::pair{MapGlobeStance::Prone,MapGlobeWalkingMotion::ProneSpeedMps}})
    {
        rider.setStance(low.first);
        CHECK(walk(120,0,false) && rider.takenStance()==low.first && rider.posture().low()==1.0);
        CHECK(physics.companions()[0].stance==low.first && !physics.companions()[0].crouched);
        const GeoWgs84Ellipsoid::EcefPositionD from = rider.feetPosition();
        CHECK(walk(60,-1,false));
        const GeoWgs84Ellipsoid::EcefPositionD to = rider.feetPosition();
        CHECK(std::abs(std::hypot(to.x-from.x,to.y-from.y,to.z-from.z)-low.second)<.08);
        CHECK(std::abs(physics.playerGroundNormal().length()-1.0f)<1e-3f);
    }
    rider.setStance(MapGlobeStance::Upright);
    CHECK(walk(120,0,false) && rider.takenStance()==MapGlobeStance::Upright && rider.posture().low()==0.0);
    // Several: none stands in another one, and they come along together.
    while (physics.callCompanion()) continue;
    CHECK(physics.companions().size()==MapGlobeTerrainPhysics::MaximumCompanions);
    CHECK(walk(60,0,false) && walk(300,-1,false) && walk(240,0,false));
    for (const MapGlobeTerrainPhysics::Companion &one : physics.companions())
    {
        CHECK(one.place==Place::OnFoot && one.arrivals==(one.id==physics.companions()[0].id ? 2 : 1));
        const GeoWgs84Ellipsoid::EcefPositionD player = rider.feetPosition();
        CHECK(std::hypot(one.feet.x-player.x,one.feet.y-player.y,one.feet.z-player.z)<9.0);
        for (const MapGlobeTerrainPhysics::Companion &other : physics.companions())
            CHECK(one.id==other.id || std::hypot(one.feet.x-other.feet.x,one.feet.y-other.feet.y,one.feet.z-other.feet.z)>.55);
    }
    // Seen from behind among all of them: never from inside anybody.
    rider.toggleWalkingCamera();
    CHECK(rider.followCamera());
    double nearest = 10.0;
    int near_misses = 0;
    for (int i=0;i<900;++i)
    {
        CHECK(rider.look(2.0,i%180<90 ? .3 : -.3));
        CHECK(physics.advanceWalking(surface,rider,0,i%300<150 ? 1 : 0,1.0/60,false)!=Step::Waiting);
        const GeoWgs84Ellipsoid::EcefPositionD camera = rider.eyePose().eye;
        double longitude=0,latitude=0,height=0;
        CHECK(GeoWgs84Ellipsoid::ecefToGeodetic(camera,&longitude,&latitude,&height));
        for (const MapGlobeTerrainPhysics::Companion &one : physics.companions())
        {
            const GeoWgs84Ellipsoid::LocalFrame at = GeoWgs84Ellipsoid::localFrameAtGeodetic(longitude,latitude,0);
            const QVector3D away(float(camera.x-one.feet.x),float(camera.y-one.feet.y),float(camera.z-one.feet.z));
            const double up = QVector3D::dotProduct(away,at.up);
            const double beside = (away-at.up*float(up)).length();
            if (up > 0 && up < 1.8) { nearest = std::min(nearest,beside); near_misses += beside < 1.0; }
        }
    }
    std::printf("camera among companions: %.2f m beside the nearest, %d near ones\n",nearest,near_misses);
    CHECK(nearest > .40 && near_misses > 0);
    rider.toggleWalkingCamera();
    const int last = physics.companions().back().id;
    CHECK(physics.dismissCompanion() && physics.companions().size()==MapGlobeTerrainPhysics::MaximumCompanions-1
        && physics.companions().back().id!=last);
    physics.dismissCompanions();
    CHECK(walk(2,0,false) && physics.companions().empty());
    // Left where they are: one stands like a post, one strolls about near by.
    using Behaviour = MapGlobeTerrainPhysics::Companion::Behaviour;
    const std::function<double(const GeoWgs84Ellipsoid::EcefPositionD &,const GeoWgs84Ellipsoid::EcefPositionD &)> between =
        [](const GeoWgs84Ellipsoid::EcefPositionD &a,const GeoWgs84Ellipsoid::EcefPositionD &b) { return std::hypot(a.x-b.x,a.y-b.y,a.z-b.z); };
    const std::function<GeoWgs84Ellipsoid::EcefPositionD(double,double)> beside = [&](double east,double north) {
        double at_lon=0,at_lat=0;
        (void)GeoWgs84Ellipsoid::offsetGeodetic(rider.longitudeDeg(),rider.latitudeDeg(),east,north,&at_lon,&at_lat);
        return GeoWgs84Ellipsoid::geodeticToEcefD(at_lon,at_lat,.05);
    };
    const double ahead = qDegreesToRadians(rider.headingDeg());
    const int post = physics.addCompanion(QStringLiteral("a"),beside(1.8*std::sin(ahead),1.8*std::cos(ahead)));
    CHECK(post!=0 && physics.companions()[0].behaviour==Behaviour::Stand && physics.companions()[0].model==QStringLiteral("a"));
    CHECK(walk(60,0,false) && physics.companionInReach(rider)==post);
    CHECK(rider.look(90,0) && physics.companionInReach(rider)==0 && rider.look(-90,0));
    const GeoWgs84Ellipsoid::EcefPositionD stood = physics.companions()[0].feet;
    CHECK(walk(300,-1,false) && between(stood,physics.companions()[0].feet)<.03 && !physics.companions()[0].looks_at
        && between(stood,rider.feetPosition())>5.0 && physics.companionInReach(rider)==0);
    const int walker = physics.addCompanion(QStringLiteral("b"),beside(-2.5*std::sin(ahead),-2.5*std::cos(ahead)));
    CHECK(walker!=0 && physics.setCompanionBehaviour(walker,Behaviour::Roam) && !physics.setCompanionBehaviour(999,Behaviour::Roam));
    const GeoWgs84Ellipsoid::EcefPositionD home = physics.companions()[1].home;
    double farthest = 0.0, gone = 0.0;
    for (int i=0;i<7200;++i)
    {
        CHECK(walk(1,0,false));
        farthest = std::max(farthest,between(home,physics.companions()[1].feet));
    }
    std::printf("left to himself: up to %.1f m from where he was left\n",farthest);
    CHECK(farthest>2.0 && farthest<MapGlobeStroller::RadiusM+2.0);
    CHECK(between(stood,physics.companions()[0].feet)<.6); // others may brush against him
    {
        // Carried he is where he is held, and nobody bumps into him. Then he stands there.
        const GeoWgs84Ellipsoid::EcefPositionD was = physics.companions()[1].feet, there = beside(6.0*std::sin(ahead+1.57),6.0*std::cos(ahead+1.57));
        CHECK(physics.carryCompanion(walker,there) && walk(60,0,false) && between(there,physics.companions()[1].feet)<1e-6);
        physics.releaseCompanion(walker,true);
        CHECK(walk(120,0,false) && between(there,physics.companions()[1].feet)<.15 && physics.companions()[1].behaviour==Behaviour::Stand
            && between(there,physics.companions()[1].home)<1e-6);
        CHECK(physics.carryCompanion(walker,was));
        physics.releaseCompanion(walker,false);
        CHECK(!physics.companions()[1].carried && !physics.carryCompanion(999,was) && physics.setCompanionBehaviour(walker,Behaviour::Roam) && walk(5,0,false));
    }
    // He stops for who talks to him, and goes on afterwards.
    physics.attendCompanion(walker);
    CHECK(walk(30,0,false) && physics.companions()[1].looks_at);
    const GeoWgs84Ellipsoid::EcefPositionD talking = physics.companions()[1].feet;
    CHECK(walk(1200,0,false) && between(talking,physics.companions()[1].feet)<.05);
    physics.attendCompanion(0);
    for (int i=0;i<3600;++i) { CHECK(walk(1,0,false)); gone = std::max(gone,between(talking,physics.companions()[1].feet)); }
    CHECK(gone>1.0);
    {
        // Nobody walks through anybody: against the post, then past him.
        const GeoWgs84Ellipsoid::EcefPositionD post_at = physics.companions()[0].feet;
        double least = 100.0;
        for (int i=0;i<900;++i)
        {
            const GeoWgs84Ellipsoid::EcefPositionD player = rider.feetPosition();
            double to_lon=0,to_lat=0;
            CHECK(GeoWgs84Ellipsoid::ecefToGeodetic(post_at,&to_lon,&to_lat));
            const GeoWgs84Ellipsoid::LocalFrame at = GeoWgs84Ellipsoid::localFrameAtGeodetic(rider.longitudeDeg(),rider.latitudeDeg(),0);
            const QVector3D way(float(post_at.x-player.x),float(post_at.y-player.y),float(post_at.z-player.z));
            const double bearing = qRadiansToDegrees(std::atan2(double(QVector3D::dotProduct(way,at.east)),double(QVector3D::dotProduct(way,at.north))));
            rider.look(std::remainder(bearing-rider.headingDeg(),360.0),0);
            CHECK(walk(1,1,i>300));
            least = std::min(least,between(rider.feetPosition(),physics.companions()[0].feet));
        }
        std::printf("walking against somebody: %.2f m apart, pushed him %.2f m\n",least,between(post_at,physics.companions()[0].feet));
        CHECK(least>.62 && between(post_at,physics.companions()[0].feet)<.3);
    }
    CHECK(physics.setCompanionBehaviour(walker,Behaviour::Follow) && walk(600,0,false)
        && between(rider.feetPosition(),physics.companions()[1].feet)<5.0);
    // From the middle, and they outlive the walk.
    CHECK(physics.setCompanionBehaviour(walker,Behaviour::Stand) && physics.dismissCompanion(post) && !physics.dismissCompanion(post));
    const GeoWgs84Ellipsoid::EcefPositionD left = physics.companions()[0].feet;
    physics.reset();
    CHECK(physics.companions().size()==1 && physics.companions()[0].place==Place::OnFoot && between(left,physics.companions()[0].feet)<1e-6);
    physics.dismissCompanions();

    // All types coexist. Board each buggy from the open driver's side,
    // verify its own cockpit and chase visibility, then reserve a clear landing.
    const MapGlobeVehicleBounds buggyBounds{{-1.149,-.003,-1.971},{1.149,2.141,2.030}};
    aowis::physics::VehicleCollisionShape buggy;
    buggy.buggy = true;
    buggy.chassisCenter = {0,-.249,.0295};
    buggy.chassisHalfExtent = {.61,.46,1.48};
    buggy.wheels = {{{{-.915,-.634,-1.2705},.438,.145},{{.915,-.634,-1.2705},.438,.145},
        {{-.970,-.614,1.3295},.458,.164},{{.970,-.614,1.3295},.458,.164}}};
    buggy.characterBoxes = {{{0,.78,.32},{.64,.08,.54},0}};
    double other_lon=lon,other_lat=lat;
    CHECK(GeoWgs84Ellipsoid::offsetGeodetic(lon,lat,-1.28,-.12,&side_lon,&side_lat));
    CHECK(GeoWgs84Ellipsoid::offsetGeodetic(lon,lat,-9.0,0,&other_lon,&other_lat));
    const MapGlobeVehicleBounds desertBounds{{-1.059,-0.005,-2.205},{1.059,1.841,1.849}};
    aowis::physics::VehicleCollisionShape desert;
    desert.buggy = true;
    desert.chassisCenter = {0,-0.278,-0.078};
    desert.chassisHalfExtent = {.61,.28,1.15};
    desert.wheels = {{{{-.90,-0.538,-1.598},.385,.124},{{.90,-0.538,-1.598},.385,.124},
        {{-.90,-0.498,1.242},.425,.159},{{.90,-0.498,1.242},.425,.159}}};
    desert.characterBoxes = {{{0,0.542,0.112},{.53,.04,.44},0}};
    for (const MapGlobeVehicleKind kind : {MapGlobeVehicleKind::Buggy,MapGlobeVehicleKind::DesertBuggy})
    {
        const MapGlobeVehicleBounds &kindBounds = kind==MapGlobeVehicleKind::Buggy ? buggyBounds : desertBounds;
        MapGlobeWalking carDriver(side_lon,side_lat,.05,90);
        eye = carDriver.eyePose();
        model.setCenter(lon,lat);
        model.setGlobeEyePose(eye);
        // The second round finds the window unchanged.
        CHECK(surface.prepareVisibleWindow(viewport) || kind==MapGlobeVehicleKind::DesertBuggy);
        CHECK(settle() && physics.coverageReady());
        vehicles = {{30,lon,lat,0,0},{31,car_lon,car_lat,0,0},{32,other_lon,other_lat,0,0}};
        vehicles[0].kind = kind;
        vehicles[2].kind = MapGlobeVehicleKind::Motorbike;
        physics.syncVehicleColliders(surface,vehicles,bounds,eye,nullptr,bikeBounds,&motorcycle,buggyBounds,&buggy,
            desertBounds,&desert);
        CHECK(physics.vehicleColliderCount()==3);
        for (int i=0;i<240;++i)
        {
            CHECK(physics.advanceWalking(surface,carDriver,0,0,1.0/60,false)!=Step::Waiting);
            physics.captureVehicleStates(vehicles);
        }
        CHECK(vehicles[0].wheel_states);
        for (const auto &wheel : *vehicles[0].wheel_states) CHECK(wheel.grounded);
        CHECK(physics.toggleSideEntryDriving(surface,carDriver,kindBounds,vehicles,kind));
        CHECK(carDriver.cockpitCamera() && physics.occupiedBuggy() && physics.occupiedKind()==kind && physics.occupiedVehicleId()==30
            && !physics.occupiedMotorbike() && !physics.seatedFigureVisible());
        carDriver.toggleDrivingCamera();
        CHECK(physics.advanceWalking(surface,carDriver,0,0,1.0/60,false)!=Step::Waiting);
        CHECK(!carDriver.cockpitCamera() && physics.seatedFigureVisible());
        carDriver.toggleDrivingCamera();
        CHECK(physics.advanceWalking(surface,carDriver,0,0,1.0/60,false)!=Step::Waiting);
        CHECK(carDriver.cockpitCamera() && !physics.seatedFigureVisible());
        // The companion rides in the other seat and gets off with the driver.
        CHECK(physics.callCompanion() && physics.callCompanion());
        CHECK(physics.advanceWalking(surface,carDriver,0,0,1.0/60,false)!=Step::Waiting);
        CHECK(physics.companions()[0].place==Place::Riding && physics.companions()[1].place!=Place::Riding);
        CHECK(physics.toggleSideEntryDriving(surface,carDriver,kindBounds,vehicles,kind));
        CHECK(!physics.drivingVehicle() && !carDriver.drivingVehicle());
        CHECK(physics.advanceWalking(surface,carDriver,0,0,1.0/60,false)!=Step::Waiting);
        CHECK(physics.companions()[0].place==Place::OnFoot);
        physics.reset();
        CHECK(physics.companions()[0].place==Place::OnFoot);
        physics.dismissCompanions();
    }

    // A highly magnified, high-latitude view crossing the date line must
    // retain the whole footprint without overlapping ordinary leaves.
    constexpr double seam_lon = 179.9999, seam_lat = 80.0;
    eye.eye = GeoWgs84Ellipsoid::geodeticToEcefD(seam_lon, seam_lat, 2.0);
    eye.magnification = 8.0;
    model.setCenter(seam_lon, seam_lat);
    model.setGlobeEyePose(eye);
    MapGlobeSurfaceScene scene;
    const auto leaves = scene.selectVisibleLeaves(model, viewport, nullptr, {});
    CHECK(coversFootprint(leaves, seam_lon, seam_lat));
    std::size_t protected_count = 0;
    for (qsizetype i = 0; i < leaves.size(); ++i)
    {
        if (!leaves.at(i).physics_coverage) continue;
        ++protected_count;
        for (qsizetype j = 0; j < leaves.size(); ++j)
            if (i != j) CHECK(!overlaps(leaves.at(i), leaves.at(j)));
    }
    CHECK(protected_count > 0 && protected_count <= MapGlobeTerrainBodyCache::MaximumBodies);
    return 0;
}
