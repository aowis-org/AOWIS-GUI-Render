#include "map/render/map_globe_walking.h"
#include "map/render/map_globe_walking_zoom.h"
#include "map/render/map_globe_vehicle_spawn.h"

#include <functional>
#include <array>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <optional>
#include <limits>

namespace
{
int failures = 0;

void check(bool condition, const char *description)
{
    if (!condition)
    {
        ++failures;
        std::fprintf(stderr, "FAIL: %s\n", description);
    }
}

double displacementM(const MapGlobeWalking &a, const MapGlobeWalking &b)
{
    const GeoWgs84Ellipsoid::EcefPositionD pa = GeoWgs84Ellipsoid::geodeticToEcefD(
        a.longitudeDeg(), a.latitudeDeg(), 0.0);
    const GeoWgs84Ellipsoid::EcefPositionD pb = GeoWgs84Ellipsoid::geodeticToEcefD(
        b.longitudeDeg(), b.latitudeDeg(), 0.0);
    return std::hypot(pa.x - pb.x, pa.y - pb.y, pa.z - pb.z);
}

bool near(double actual, double expected, double tolerance = 0.0001)
{
    return std::isfinite(actual) && std::abs(actual - expected) < tolerance;
}
}

int main()
{
    const MapGlobeWalking origin(8.0, 50.0, 400.0, 0.0);
    const MapGlobeEyePose initial_pose = origin.eyePose();
    double longitude = 0.0, latitude = 0.0, height = 0.0;
    check(GeoWgs84Ellipsoid::ecefToGeodetic(initial_pose.eye, &longitude, &latitude, &height),
          "explicit eye is valid WGS84");
    check(near(longitude, 8.0) && near(latitude, 50.0), "eye stays above feet");
    check(near(height, 400.0 + MapGlobeWalking::EyeHeightM), "standing eye height above ground");
    {
        MapGlobeWalking small = origin;
        const std::function<double()> eyes = [&small]()
        {
            double x = 0.0, y = 0.0, z = 0.0;
            GeoWgs84Ellipsoid::ecefToGeodetic(small.eyePose().eye, &x, &y, &z);
            return z;
        };
        small.setEyeHeightM(1.2);
        check(near(eyes(), 401.2) && near(small.groundHeightM(), 400.0) && near(small.figureScale(), 1.2 / 1.7), "another eye height");
        small.setEyeHeightM(99.0);
        check(near(small.eyeHeightM(), MapGlobeWalking::HighestEyesM), "within limits");
        small.setDrivingCamera(small.eyePose().eye, 0.0, 0.0);
        const double seated = eyes();
        small.setEyeHeightM(1.0);
        check(near(eyes(), seated), "not in a vehicle");
    }
    check(initial_pose.ground_walk && initial_pose.magnification < 1.0, "wide first-person pose");

    const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(8.0, 50.0, 400.0);
    const QVector3D north = initial_pose.orientation.rotatedVector(QVector3D(0, 0, -1));
    const QVector3D east = initial_pose.orientation.rotatedVector(QVector3D(1, 0, 0));
    check(QVector3D::dotProduct(north, frame.north) > 0.99999f, "zero heading looks north");
    check(QVector3D::dotProduct(east, frame.east) > 0.99999f, "right is east");

    MapGlobeWalking north_walk = origin;
    check(north_walk.move(0.0, 1.0, 1.0, false), "walking advances");
    check(north_walk.latitudeDeg() > origin.latitudeDeg(), "north movement increases latitude");
    check(near(displacementM(origin, north_walk), MapGlobeWalking::WalkSpeedMps), "walking metric speed");

    MapGlobeWalking diagonal = origin;
    diagonal.move(1.0, 1.0, 1.0, false);
    check(diagonal.longitudeDeg() > origin.longitudeDeg() && diagonal.latitudeDeg() > origin.latitudeDeg(),
          "right and forward moves north-east");
    check(near(displacementM(origin, diagonal), MapGlobeWalking::WalkSpeedMps),
          "diagonal input does not increase speed");

    MapGlobeWalking runner = origin;
    runner.look(90.0, 60.0);
    check(runner.move(0.0, 1.0, 1.0, true), "running advances");
    check(runner.longitudeDeg() > origin.longitudeDeg(), "right turn changes heading");
    check(near(displacementM(origin, runner), MapGlobeWalking::RunSpeedMps),
          "looking up does not reduce horizontal speed");
    const GeoWgs84Ellipsoid::LocalFrame runner_frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(
        runner.longitudeDeg(), runner.latitudeDeg(), runner.groundHeightM());
    const QVector3D look_up = runner.eyePose().orientation.rotatedVector(QVector3D(0, 0, -1));
    check(QVector3D::dotProduct(look_up, runner_frame.up) > 0.8f, "positive elevation looks up");

    MapGlobeWalking fixed_step = origin;
    for (int i = 0; i < 50; ++i)
        fixed_step.move(0.0, 1.0, 0.02, false);
    check(displacementM(fixed_step, north_walk) < 0.001, "speed independent of frame duration");
    check(!fixed_step.move(0, 0, 1, false), "no input does not move");
    check(!fixed_step.move(1, 0, -1, false), "negative frame duration rejected");

    MapGlobeWalking terrain = origin;
    check(terrain.setGroundHeightM(425.0), "terrain height can update while stationary");
    GeoWgs84Ellipsoid::ecefToGeodetic(terrain.eyePose().eye, &longitude, &latitude, &height);
    check(near(height, 425.0 + MapGlobeWalking::EyeHeightM), "eye follows new terrain");
    check(!terrain.setGroundHeightM(std::numeric_limits<double>::quiet_NaN()),
          "invalid elevation does not corrupt pose");
    terrain.look(0, 1000);
    check(near(terrain.elevationDeg(), MapGlobeWalking::MaxElevationDeg), "upward pitch clamped");
    terrain.look(0, -1000);
    check(near(terrain.elevationDeg(), -MapGlobeWalking::MaxElevationDeg), "downward pitch clamped");

    // A simulator-produced feet pose must never overwrite mouse-look.
    MapGlobeWalking simulated = runner;
    const auto target_feet = GeoWgs84Ellipsoid::geodeticToEcefD(8.001, 50.002, 398.25);
    check(simulated.setFeetPosition(target_feet), "physics can publish feet in ECEF");
    check(near(simulated.longitudeDeg(), 8.001) && near(simulated.latitudeDeg(), 50.002)
          && near(simulated.groundHeightM(), 398.25), "physics feet transferred to WGS84");
    check(simulated.headingDeg() == runner.headingDeg() &&
          simulated.elevationDeg() == runner.elevationDeg(), "physics does not overwrite look");
    check(!simulated.setFeetPosition(target_feet), "unchanged physics pose does not redraw");
    check(!simulated.setFeetPosition({std::numeric_limits<double>::quiet_NaN(), 0, 0}),
          "nonfinite physics pose rejected");

    MapGlobeWalking boarding = origin;
    const auto reserved_feet = boarding.feetPosition();
    const auto boarding_eye = GeoWgs84Ellipsoid::geodeticToEcefD(8.002,50.003,407.0);
    boarding.beginBoardingCamera();
    check(boarding.boardingVehicle() && !boarding.drivingVehicle(), "boarding reserves the walking capsule");
    check(boarding.setBoardingCamera(boarding_eye,90,-25), "publish a separate boarding camera");
    check(GeoWgs84Ellipsoid::ecefToGeodetic(boarding.eyePose().eye,&longitude,&latitude,&height)
          && near(height,407.0), "boarding camera follows the authored eye");
    const auto feet_during = boarding.feetPosition();
    check(std::hypot(feet_during.x-reserved_feet.x,feet_during.y-reserved_feet.y,feet_during.z-reserved_feet.z)<1e-6,
          "path does not teleport the capsule");
    check(!boarding.move(0,1,1,false) && !boarding.look(5,5), "boarding consumes movement and look");
    boarding.clearBoardingCamera();
    check(!boarding.boardingVehicle() && !boarding.drivingVehicle(), "cancel returns to ground camera");
    const auto restored = boarding.eyePose().eye;
    const auto original_eye = origin.eyePose().eye;
    check(std::hypot(restored.x-original_eye.x,restored.y-original_eye.y,restored.z-original_eye.z)<1e-6,
          "cancel restores the original eye");
    boarding.beginBoardingCamera();
    check(boarding.setDrivingCamera(boarding_eye,90,-25) && boarding.drivingVehicle() && !boarding.boardingVehicle(),
          "seat handoff clears the boarding camera");

    boarding.toggleDrivingCamera();
    const auto seated_eye = boarding.eyePose().eye;
    boarding.beginExitCamera();
    check(boarding.boardingVehicle() && boarding.drivingVehicle(), "exit reserves occupancy");
    check(boarding.setBoardingCamera(target_feet,90,-20), "exit publishes a separate head pose");
    check(!boarding.move(0,1,1,false) && !boarding.look(5,5), "exit consumes movement and look");
    boarding.toggleDrivingCamera();
    check(boarding.cockpitCamera(), "camera toggle ignored during exit");
    boarding.requestJump();
    check(!boarding.takeJumpRequest(), "exit cannot jump");
    boarding.clearBoardingCamera();
    const auto cancelled_exit = boarding.eyePose().eye;
    check(boarding.drivingVehicle() && !boarding.boardingVehicle()
          && std::hypot(cancelled_exit.x-seated_eye.x,cancelled_exit.y-seated_eye.y,
                        cancelled_exit.z-seated_eye.z)<1e-6,
          "cancel exit restores the occupied eye");

    MapGlobeWalking driving = origin;
    const auto chase_eye = GeoWgs84Ellipsoid::geodeticToEcefD(8.002,50.003,407.0);
    check(driving.setDrivingCamera(chase_eye,90,-25), "install chase camera");
    check(driving.drivingVehicle(), "seated state follows camera not capsule");
    check(GeoWgs84Ellipsoid::ecefToGeodetic(driving.eyePose().eye,&longitude,&latitude,&height)
          && near(height,407.0), "driving camera retains its exact height");
    check(near(driving.headingDeg(),90) && near(driving.elevationDeg(),-25), "chase orientation");
    check(!driving.move(0,1,1,false) && driving.look(5,5), "seated state allows mouse-look only");
    check(near(driving.drivingYaw(),5) && near(driving.drivingPitch(),5), "driving look offsets");
    driving.zoomChaseCamera(2);
    driving.advanceCamera(10.0);
    check(driving.chaseDistanceScale() < 1.0, "wheel zoom moves chase camera closer");
    driving.setChaseNearestScale(0.45);
    driving.zoomChaseCamera(100);
    driving.advanceCamera(10.0);
    check(near(driving.chaseDistanceScale(),0.45), "as close as the vehicle allows");
    driving.zoomChaseCamera(-100);
    driving.advanceCamera(10.0);
    check(near(driving.chaseDistanceScale(),MapGlobeWalking::ChaseFarthestScale), "and far out");
    driving.zoomChaseCamera(18);
    driving.advanceCamera(10.0);
    driving.resetChaseCamera();
    check(driving.advanceChaseCamera(0.1) && driving.drivingYaw() > 0 && driving.drivingYaw() < 5, "reset animates orbit");
    driving.advanceChaseCamera(2.0);
    check(near(driving.chaseDistanceScale(),1) && near(driving.drivingYaw(),0) && near(driving.drivingPitch(),0), "reset restores default chase pose");
    driving.setChaseCorrection(30.0);
    const double recovery = driving.chaseRecoveryAngle(0.0, 0.1);
    check(recovery > 0.0 && recovery < 30.0, "automatic angle recovers smoothly");
    check(near(driving.chaseRecoveryAngle(40.0, 0.1),40.0), "urgent correction is immediate");
    check(near(driving.chaseRecoveryAngle(0.0, 0.0),30.0), "zero time preserves correction");
    check(near(driving.drivingPitch(),0), "automatic correction preserves requested pitch");
    driving.holdChaseEmergency(45.0);
    check(!driving.releaseChaseEmergency(0.1), "emergency orbit retained during brief clearance");
    driving.holdChaseEmergency(45.0);
    check(!driving.releaseChaseEmergency(0.1) && !driving.releaseChaseEmergency(0.1),
          "obstruction restarts clearance timer");
    check(driving.releaseChaseEmergency(0.1) && near(driving.chaseEmergencyYaw(),0),
          "sustained clearance releases emergency orbit");
    // Hosts must commit timer-only state during a stationary emergency
    // hold, otherwise the accumulated clearance never reaches the threshold.
    driving.holdChaseEmergency(45.0);
    const MapGlobeWalking before_hold = driving;
    check(!driving.releaseChaseEmergency(0.1) && driving.chaseStateChanged(before_hold),
          "clearance timer advances even without a new eye pose");
    driving.holdChaseEmergency(0.0);
    check(!driving.chaseTransitionNeeded(45.0), "first exterior publication cuts directly");
    driving.recordChaseExterior(45.0,false);
    check(!driving.chaseTransitionNeeded(45.0) && driving.chaseTransitionNeeded(0.0),
          "only a changed emergency orbit starts a transition");
    driving.recordChaseExterior(0.0,true);
    const MapGlobeWalking mid_transition = driving;
    check(driving.chaseTransitionNeeded(0.0), "transition continues with unchanged target");
    driving.look(1.0,0.0);
    check(!driving.chaseTransitionNeeded(0.0) && driving.chaseStateChanged(mid_transition),
          "manual look cancels active transition");
    driving.clearChaseTransition();
    check(!driving.chaseTransitionNeeded(-45.0), "cockpit fallback does not interpolate into exterior");
    driving.recordChaseExterior(45.0,true);
    driving.holdChaseEmergency(-45.0);
    driving.toggleDrivingCamera();
    check(near(driving.chaseEmergencyYaw(),0), "camera toggle clears emergency orbit");
    check(!driving.chaseTransitionNeeded(45.0), "camera toggle clears transition history");
    check(near(driving.chaseRecoveryAngle(0.0,0.0),0), "camera toggle clears correction");
    driving.zoomChaseCamera(2);
    check(near(driving.chaseDistanceScale(),1), "cockpit ignores chase zoom");
    check(driving.cockpitCamera() && near(driving.drivingYaw(),0), "cockpit toggle resets look");
    check(!driving.setDrivingCamera(chase_eye,90,-25), "unchanged chase pose");
    driving = origin;
    check(!driving.drivingVehicle(), "fresh walking state leaves seat");

    MapGlobeWalking antimeridian(179.99999, 0.0, 0.0, 90.0);
    check(antimeridian.move(0.0, 1.0, 1.0, true), "antimeridian step succeeds");
    check(antimeridian.longitudeDeg() < -179.9, "antimeridian wraps longitude");

    for (double heading : {0.0, 90.0, -90.0, 180.0})
    {
        MapGlobeWalking player(8.0, 50.0, 400.0, heading);
        const auto level = mapGlobeVehicleSpawnAhead(player.eyePose(), 8.0);
        check(level.has_value(), "vehicle spawn resolves cardinal heading");
        if (!level)
            continue;
        MapGlobeWalking destination(level->longitude_deg, level->latitude_deg, 0.0, 0.0);
        check(near(displacementM(player, destination), 8.0, 0.002), "vehicle spawn distance");
        check(near(std::remainder(level->heading_deg - heading, 360.0), 0.0, 0.001),
              "vehicle spawn heading");
        for (double pitch : {89.0, -89.0})
        {
            player.look(0.0, pitch - player.elevationDeg());
            const auto tilted = mapGlobeVehicleSpawnAhead(player.eyePose(), 8.0);
            check(tilted && near(tilted->longitude_deg, level->longitude_deg, 1e-8)
                  && near(tilted->latitude_deg, level->latitude_deg, 1e-8),
                  "vehicle spawn independent of camera pitch");
        }
    }
    MapGlobeEyePose nonwalking = origin.eyePose();
    nonwalking.ground_walk = false;
    check(!mapGlobeVehicleSpawnAhead(nonwalking, 8.0), "nonwalking spawn rejected");
    for (double distance : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                            std::numeric_limits<double>::infinity()})
        check(!mapGlobeVehicleSpawnAhead(origin.eyePose(), distance), "invalid spawn distance rejected");
    const MapGlobeWalking edge(179.99999, 0.0, 0.0, 90.0);
    const auto across = mapGlobeVehicleSpawnAhead(edge.eyePose(), 8.0);
    check(across && across->longitude_deg < -179.9, "vehicle spawn wraps antimeridian");

    // Following the player from behind.
    MapGlobeWalking followed(8.0, 50.0, 400.0, 30.0);
    followed.look(0.0, -11.0);
    const MapGlobeEyePose eyes = followed.eyePose();
    followed.toggleWalkingCamera();
    check(followed.followCamera() && followed.outsideView() && !followed.chaseCamera(), "camera follows on foot");
    check(followed.playerFigureVisible(), "figure visible in the follow camera");
    const MapGlobeEyePose behind = followed.eyePose();
    double (*const separation)(const GeoWgs84Ellipsoid::EcefPositionD &, const GeoWgs84Ellipsoid::EcefPositionD &) =
        [](const GeoWgs84Ellipsoid::EcefPositionD &a, const GeoWgs84Ellipsoid::EcefPositionD &b) {
        return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
    };
    check(near(separation(behind.eye, followed.followPivot()), MapGlobeWalking::FollowDistanceM, 1e-3), "follow distance");
    check(near(separation(followed.headPose().eye, eyes.eye), 0.0, 1e-6), "eyes stay with the player");
    check(behind.ground_walk && near(behind.behind_player_m, MapGlobeWalking::FollowDistanceM * std::cos(20.0 * std::numbers::pi / 180.0), 1e-6),
          "horizontal distance to the player");
    const std::optional<MapGlobeVehicleSpawn> from_eyes = mapGlobeVehicleSpawnAhead(eyes, 8.0);
    const std::optional<MapGlobeVehicleSpawn> from_behind = mapGlobeVehicleSpawnAhead(behind, 8.0 + behind.behind_player_m);
    check(from_eyes && from_behind && near(displacementM(MapGlobeWalking(from_eyes->longitude_deg, from_eyes->latitude_deg, 0, 0),
        MapGlobeWalking(from_behind->longitude_deg, from_behind->latitude_deg, 0, 0)), 0.0, 0.01), "vehicles spawn ahead of the player");
    check(followed.resolveFollowDistance(1.0, 0.016) && near(followed.followDistanceM(), 1.0, 1e-9), "obstacle pulls the camera in at once");
    check(followed.resolveFollowDistance(100.0, 0.016) && followed.followDistanceM() < 1.5, "camera returns smoothly");
    for (int i = 0; i < 200; ++i)
        followed.resolveFollowDistance(100.0, 0.016);
    check(near(followed.followDistanceM(), MapGlobeWalking::FollowDistanceM, 1e-9), "camera returns fully");
    followed.zoomChaseCamera(100.0);
    followed.advanceCamera(10.0);
    check(near(followed.followDistanceM(), 0.51, 1e-3), "nearest zoom");
    {
        // Close it is to the right of the player.
        const MapGlobeEyePose close = followed.eyePose();
        const GeoWgs84Ellipsoid::EcefPositionD middle = followed.followPivot();
        const QVector3D away(float(close.eye.x - middle.x), float(close.eye.y - middle.y), float(close.eye.z - middle.z));
        const double aside = double(QVector3D::dotProduct(away, close.orientation.rotatedVector(QVector3D(1, 0, 0))));
        check(aside > 0.30 && near(away.length(), 0.51, 1e-3), "beside the player");
    }
    check(followed.playerFigureVisible(), "still seen from there");
    followed.zoomChaseCamera(-100.0);
    followed.advanceCamera(10.0);
    check(near(followed.followRequestedDistanceM(), 60.0, 1e-9), "farthest zoom");
    followed.resetChaseCamera();
    followed.advanceCamera(10.0);
    followed.resolveFollowDistance(0.4, 0.016);
    check(followed.playerFigureVisible(), "figure still drawn when squeezed against it");
    for (const double squeezed : {0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1, 0.0})
    {
        followed.resolveFollowDistance(squeezed, 0.016);
        const GeoWgs84Ellipsoid::EcefPositionD eye = followed.eyePose().eye;
        const GeoWgs84Ellipsoid::EcefPositionD head = followed.headPose().eye;
        check(std::hypot(eye.x - head.x, eye.y - head.y, eye.z - head.z) > 0.3, "camera never inside the head");
    }
    // People around the camera: past them in one step, never inside.
    {
        using MapGlobeCameraClearance::Range;
        const std::optional<Range> somebody = MapGlobeCameraClearance::range({0, 1.5, 0}, {0, 0, 1},
            MapGlobeCameraClearance::body({0, 0, 3}, MapGlobeStance::Upright, false));
        check(somebody && near(0.5 * (somebody->from + somebody->to), 3.0, 1e-9) && somebody->to - somebody->from > 1.0
              && somebody->to - somebody->from < 1.4, "somebody on the way");
        check(!MapGlobeCameraClearance::range({0, 1.5, 0}, {0, 0, 1}, MapGlobeCameraClearance::body({1, 0, 3}, MapGlobeStance::Upright, false))
              && !MapGlobeCameraClearance::range({0, 1.5, 0}, {0, 0, 1}, MapGlobeCameraClearance::body({0, 0, -3}, MapGlobeStance::Upright, false))
              && !MapGlobeCameraClearance::range({0, 1.5, 0}, {0, 0, 1}, MapGlobeCameraClearance::body({0, 0, 3}, MapGlobeStance::Prone, false)),
              "not beside, on the other side or below");
        check(MapGlobeCameraClearance::merged({{4, 5}, {1, 2}, {1.5, 3}}).size() == 2, "overlapping bodies are one");
        MapGlobeWalking crowded(8.0, 50.0, 400.0, 0.0);
        crowded.toggleWalkingCamera();
        for (int i = 0; i < 100; ++i)
            crowded.resolveFollowDistance(5.0, 0.016);
        // Somebody walks through the camera from behind it to the player, and back.
        double largest = 0.0, before = crowded.followDistanceM();
        int cuts = 0;
        bool clear = true;
        for (int i = -400; i <= 400; ++i)
        {
            const double centre = 0.9 + 0.01 * std::abs(i);
            crowded.resolveFollowDistance(5.0, 0.016, {{centre - 0.6, centre + 0.6}});
            const double now = crowded.followDistanceM();
            clear = clear && (now <= centre - 0.6 + 1e-6 || now >= centre + 0.6 - 1e-6);
            cuts += std::abs(now - before) > 0.3 ? 1 : 0;
            largest = std::max(largest, now);
            before = now;
        }
        check(clear, "camera never inside somebody");
        check(cuts <= 3, "without jumping to and fro");
        check(largest <= MapGlobeWalking::FollowDistanceM + MapGlobeWalking::FollowBeyondM + 1e-6, "not far beyond the asked distance");
        // Standing still at the edge, a little forwards and backwards.
        cuts = 0;
        for (int i = 0; i < 400; ++i)
        {
            const double centre = MapGlobeWalking::FollowDistanceM - 0.6 + 0.05 * std::sin(0.3 * i);
            crowded.resolveFollowDistance(5.0, 0.016, {{centre - 0.6, centre + 0.6}});
            cuts += std::abs(crowded.followDistanceM() - before) > 0.3 ? 1 : 0;
            before = crowded.followDistanceM();
        }
        check(cuts <= 1, "calm beside somebody who moves a little");
        // Out of his own body, or over the shoulder if a wall is there.
        crowded.zoomChaseCamera(100.0);
    crowded.advanceCamera(10.0);
        crowded.resolveFollowDistance(5.0, 0.016, {}, 1.4);
        check(near(crowded.followDistanceM(), 1.4, 1e-9), "outside his own body");
        crowded.resolveFollowDistance(1.2, 0.016, {}, 1.4);
        check(near(crowded.followDistanceM(), 0.0, 1e-9), "over the shoulder without room");
        // The point it turns about.
        MapGlobeWalking turned(8.0, 50.0, 400.0, 0.0);
        const GeoWgs84Ellipsoid::EcefPositionD first = turned.followPivot();
        turned.raiseFollowPivot(4.0);
        check(near(separation(turned.followPivot(), first), 0.0, 1e-9), "only when following");
        turned.toggleWalkingCamera();
        turned.raiseFollowPivot(4.0);
        turned.advanceCamera(10.0);
        check(near(separation(turned.followPivot(), first), 0.2, 1e-6), "pivot raised");
        turned.raiseFollowPivot(-1000.0);
    turned.advanceCamera(10.0);
        check(near(separation(turned.followPivot(), first), MapGlobeWalking::FollowPivotHeightM - MapGlobeWalking::FollowPivotLowestM, 1e-6),
              "lowest pivot");
        turned.resetChaseCamera();
    turned.advanceCamera(10.0);
        check(near(separation(turned.followPivot(), first), 0.0, 1e-9), "pivot reset");
        // Sideways by the wheel. Then the distance only moves it straight along
        // its view, in and out again.
        const std::function<std::array<double, 2>()> seat = [&turned]()
        {
            const MapGlobeEyePose pose = turned.eyePose();
            const GeoWgs84Ellipsoid::EcefPositionD pivot = turned.followPivot();
            const QVector3D away(float(pose.eye.x - pivot.x), float(pose.eye.y - pivot.y), float(pose.eye.z - pivot.z));
            return std::array<double, 2>{double(QVector3D::dotProduct(away, pose.orientation.rotatedVector(QVector3D(1, 0, 0)))),
                                         double(QVector3D::dotProduct(away, pose.orientation.rotatedVector(QVector3D(0, 0, 1))))};
        };
        const std::function<void(double)> settle = [&turned](double clicks)
        {
            turned.zoomChaseCamera(clicks);
            turned.advanceCamera(10.0);
            turned.resolveFollowDistance(100.0, 10.0);
        };
        for (const double steps : {-8.0, 4.0})
        {
            settle(8.0); // near first, as somebody does who looks over a shoulder
            turned.shiftFollowCamera(steps);
            settle(0.0);
            const double side = seat()[0];
            check(steps < 0.0 ? side < -0.05 : side > 0.2, "to the side asked for");
            double least = 100.0, most = 0.0, off = 0.0;
            for (int i = 0; i < 900; ++i)
            {
                if (i % 20 == 0)
                    turned.zoomChaseCamera(i < 460 ? -1.0 : 1.0);
                turned.advanceCamera(1.0 / 60.0);
                turned.resolveFollowDistance(100.0, 1.0 / 60.0);
                if (std::abs(side) < seat()[1] - 1e-4)
                    off = std::max(off, std::abs(seat()[0] - side));
                least = std::min(least, seat()[1]);
                most = std::max(most, seat()[1]);
            }
            check(least < 1.1 && most > 15.0 && off < 1e-3, "zooms straight along its view");
            // From far aside it comes closer only to keep the player in the picture, and goes back out there.
            settle(-25.0);
            turned.shiftFollowCamera(20.0);
            settle(0.0);
            const double wide = seat()[0];
            settle(24.0);
            check(near(seat()[0], MapGlobeWalking::FollowSideMost * seat()[1], 1e-3), "the player stays in the picture");
            settle(-24.0);
            check(wide > 2.0 && near(seat()[0], wide, 1e-3), "as far aside as before");
            turned.resetChaseCamera();
            settle(0.0);
        }
        turned.resetChaseCamera();
        turned.advanceCamera(10.0);
        turned.resolveFollowDistance(100.0, 10.0);
        check(near(seat()[0], 0.0, 1e-4), "straight behind again");
        // One click of the wheel is no jump, neither on foot nor in a vehicle.
        double jump = 0.0, last = turned.followRequestedDistanceM();
        turned.zoomChaseCamera(-1.0);
        for (int i = 0; i < 120; ++i)
        {
            turned.advanceCamera(1.0 / 60.0);
            jump = std::max(jump, std::abs(turned.followRequestedDistanceM() - last));
            last = turned.followRequestedDistanceM();
        }
        check(jump < 0.10 && near(last, MapGlobeWalking::FollowDistanceM * std::exp(0.15), 1e-6) && !turned.advanceCamera(1.0 / 60.0),
              "glides to the new distance and stops there");
    }
    // The wheel while standing still: every step works on a copy, which the
    // host keeps only when the step reports a change.
    MapGlobeWalking standing(8.0, 50.0, 400.0, 0.0);
    standing.toggleWalkingCamera();
    const std::function<bool()> step = [&standing]()
    {
        MapGlobeWalking state = standing;
        const bool changed = state.resolveFollowDistance(state.followRequestedDistanceM(), 0.05);
        if (changed)
            standing = state;
        return changed;
    };
    check(step() && !step(), "first distance is kept, then nothing changes");
    standing.zoomChaseCamera(5.0);
    standing.advanceCamera(10.0);
    check(step() && !step(), "zooming in while standing still moves the camera");
    standing.zoomChaseCamera(-10.0);
    standing.advanceCamera(10.0);
    check(step(), "zooming out while standing still moves the camera");
    for (int i = 0; i < 200; ++i)
        step();
    check(near(standing.followDistanceM(), standing.followRequestedDistanceM(), 1e-9) && !step(), "up to the asked distance");
    // Zooming in from behind goes past the player's shoulder.
    MapGlobeWalkingZoom zoom;
    check(!zoom.advance(0.1) && near(zoom.factor(), 1.0) && near(zoom.share(), 0.0), "not zoomed at first");
    zoom.setHeld(true);
    check(zoom.advance(0.02) && zoom.factor() > 1.0 && zoom.factor() < MapGlobeWalkingZoom::DefaultFactor, "zooms in smoothly");
    for (int i = 0; i < 100; ++i)
        zoom.advance(0.02);
    check(near(zoom.factor(), MapGlobeWalkingZoom::DefaultFactor, 1e-9) && near(zoom.share(), 1.0) && !zoom.advance(0.02), "zoomed in");
    zoom.turn(2.0);
    check(zoom.chosenFactor() > MapGlobeWalkingZoom::DefaultFactor && zoom.advance(0.02), "the wheel zooms further");
    zoom.turn(1000.0);
    check(near(zoom.chosenFactor(), MapGlobeWalkingZoom::FarthestFactor), "largest zoom");
    zoom.turn(-1000.0);
    check(near(zoom.chosenFactor(), MapGlobeWalkingZoom::NearestFactor), "smallest zoom");
    zoom.setHeld(false);
    for (int i = 0; i < 100; ++i)
        zoom.advance(0.02);
    check(near(zoom.factor(), 1.0) && near(zoom.share(), 0.0), "back when released");
    check(near(zoom.chosenFactor(), MapGlobeWalkingZoom::NearestFactor), "chosen zoom is remembered");
    MapGlobeWalking zoomed(8.0, 50.0, 400.0, 30.0);
    zoomed.toggleWalkingCamera();
    check(zoomed.playerFigureVisible() && zoomed.eyePose().behind_player_m > 3.0, "followed before zooming");
    zoomed.setEyesShare(1.0);
    const MapGlobeEyePose zoomed_pose = zoomed.eyePose();
    const MapGlobeEyePose eyes_pose = zoomed.headPose();
    check(near(std::hypot(zoomed_pose.eye.x - eyes_pose.eye.x, zoomed_pose.eye.y - eyes_pose.eye.y,
                          zoomed_pose.eye.z - eyes_pose.eye.z), MapGlobeWalking::FollowShoulderAsideM, 1e-6)
              && qFuzzyCompare(zoomed_pose.orientation, eyes_pose.orientation) && near(zoomed_pose.behind_player_m, 0.0),
          "zoomed camera is at the shoulder");
    check(zoomed.playerFigureVisible(), "figure is never hidden while zoomed");
    zoomed.setEyesShare(0.0);
    check(zoomed.playerFigureVisible(), "figure is back after zooming");
    // Without obstacle queries: not below level ground.
    MapGlobeWalking level_ground(8.0, 50.0, 400.0, 0.0);
    level_ground.toggleWalkingCamera();
    level_ground.look(0.0, 89.0);
    double follow_lon = 0.0, follow_lat = 0.0, follow_height = 0.0;
    GeoWgs84Ellipsoid::ecefToGeodetic(level_ground.eyePose().eye, &follow_lon, &follow_lat, &follow_height);
    check(follow_height > 400.2, "follow camera above level ground");
    // The choice survives a drive.
    check(level_ground.setDrivingCamera(eyes.eye, 0.0, 0.0) && level_ground.chaseCamera() && !level_ground.followCamera(), "outside view in a vehicle");
    level_ground.toggleDrivingCamera();
    check(!level_ground.outsideView() && level_ground.cockpitCamera(), "inside view chosen in a vehicle");

    // On the ground: lower eyes, slower still, a little faster in a hurry.
    MapGlobeWalking crawling(8.0, 50.0, 400.0, 0.0);
    const GeoWgs84Ellipsoid::EcefPositionD standing_eye = crawling.eyePose().eye;
    crawling.setStance(MapGlobeStance::Prone);
    check(crawling.stance() == MapGlobeStance::Prone && crawling.posture().low() == 0.0, "stance wanted");
    for (int i = 0; i < 120; ++i)
        crawling.advancePosture(MapGlobeStance::AllFours, 1.0 / 60);
    check(near(separation(standing_eye, crawling.eyePose().eye), MapGlobeWalking::AllFoursEyeDropM, 1e-6), "eyes on all fours");
    check(near(crawling.stride(0.0, 1.0, 1.0, false)->north_m, MapGlobeWalkingMotion::AllFoursSpeedMps, 1e-9)
          && near(crawling.stride(0.0, 1.0, 1.0, true)->north_m, MapGlobeWalkingMotion::AllFoursHurryMps, 1e-9), "pace on all fours");
    for (int i = 0; i < 120; ++i)
        crawling.advancePosture(MapGlobeStance::Prone, 1.0 / 60);
    check(crawling.takenStance() == MapGlobeStance::Prone
          && near(separation(standing_eye, crawling.eyePose().eye), MapGlobeWalking::ProneEyeDropM, 1e-6), "eyes near the ground");
    check(near(crawling.stride(0.0, 1.0, 0.5, false)->north_m, 0.5 * MapGlobeWalkingMotion::ProneSpeedMps, 1e-9), "pace when prone");
    crawling.setDrivingCamera(standing_eye, 0.0, 0.0);
    check(crawling.stance() == MapGlobeStance::Upright && crawling.posture().low() == 0.0, "sits upright in a vehicle");
    // Crouching: lower eyes, slow pace, no running; ends when driving.
    MapGlobeWalking crouching(8.0, 50.0, 400.0, 0.0);
    crouching.setCrouch(true);
    check(crouching.crouchHeld() && crouching.crouchShare() == 0.0, "crouch key held");
    const GeoWgs84Ellipsoid::EcefPositionD upright_eye = crouching.eyePose().eye;
    for (int i = 0; i < 30; ++i)
        crouching.advanceCrouch(true, 1.0 / 60);
    check(crouching.crouchShare() == 1.0 && !crouching.advanceCrouch(true, 1.0 / 60), "down");
    check(near(separation(upright_eye, crouching.eyePose().eye), MapGlobeWalking::CrouchEyeDropM, 1e-6), "eyes come down");
    const std::optional<MapGlobeWalkingMotion::Offset> creep = crouching.stride(0.0, 1.0, 1.0, true);
    check(creep && near(creep->north_m, MapGlobeWalkingMotion::CrouchSpeedMps, 1e-9), "slow while crouching");
    crouching.setDrivingCamera(eyes.eye, 0.0, 0.0);
    check(!crouching.crouchHeld() && crouching.crouchShare() == 0.0, "no crouching in a vehicle");

    if (failures == 0)
        std::puts("Globe walking tests passed");
    return failures == 0 ? 0 : 1;
}
