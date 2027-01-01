#include "map/render/map_globe_vehicle_collision.h"
#include "map/render/map_globe_vehicle_access.h"
#include "map/render/map_globe_vehicle_wheels.h"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numbers>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Vehicle collision geometry failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; \
} } while (false)

namespace
{
bool near(double a, double b) { return std::abs(a - b) < 1e-7; }
bool near(aowis::physics::Vector a, aowis::physics::Vector b)
{
    return near(a.x,b.x) && near(a.y,b.y) && near(a.z,b.z);
}
}

int main()
{
    using Vector = aowis::physics::Vector;
    const Vector origin{6378137.0, 0.0, 0.0};
    const auto frame = MapGlobePhysicsFrame::fromEcefOrigin(origin, 0, 0);
    CHECK(frame);
    // An asymmetric asset origin must not be treated as its box centre.
    const MapGlobeVehicleBounds bounds{{-1,0,-2},{2,2.4,4}};
    const auto north = mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, 0, bounds);
    CHECK(north);
    CHECK(near(north->center, {0.5,1.2,-1.0}));
    CHECK(near(north->half_extent, {1.5,1.2,3.0}));
    CHECK(near(north->yaw_rad, 0));

    const auto east = mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, 90, bounds);
    CHECK(east);
    CHECK(near(east->center, {1.0,1.2,0.5}));
    CHECK(near(east->half_extent, north->half_extent));
    CHECK(near(east->yaw_rad, -std::numbers::pi / 2));
    const auto west = mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, -90, bounds);
    CHECK(west && near(west->center, {-1.0,1.2,-0.5}));
    CHECK(near(west->yaw_rad, std::numbers::pi / 2));
    const auto south = mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, 180, bounds);
    CHECK(south && near(south->center, {-0.5,1.2,1.0}));
    CHECK(near(std::cos(south->yaw_rad), -1.0));

    // Rebuilding a physics frame changes local coordinates but not the
    // asset's absolute box center. This matters when walking kilometres.
    const auto rebased_frame = MapGlobePhysicsFrame::fromEcefOrigin(
        frame->toEcef({1500,5,-100}), 0.013, 0.001);
    CHECK(rebased_frame);
    const auto rebased = mapGlobeVehicleCollisionBox(*rebased_frame, origin, 0, 0, 90, bounds);
    CHECK(rebased);
    CHECK(near(rebased_frame->toEcef(rebased->center), frame->toEcef(east->center)));

    // The model's original origin must stay fixed when the centred box
    // is first created, including at a nonzero heading.
    const auto initial = mapGlobeVehicleInitialBodyState(*east);
    CHECK(near(mapGlobeVehicleModelOrigin(initial,bounds), {0,0,0}));
    // A tilted body must export all three axes and both velocities through
    // an ECEF round trip, including after changing its local physics frame.
    aowis::physics::BodyState tilted;
    tilted.center = {5,4,-3};
    tilted.axisX = {1,0,0};
    tilted.axisY = {0,0,1};
    tilted.axisZ = {0,-1,0};
    tilted.linearVelocity = {3,-2,1};
    tilted.angularVelocity = {0.5,0.1,-0.2};
    const auto absolute = mapGlobeVehicleBodyToEcef(*frame,tilted);
    const auto migrated = mapGlobeVehicleBodyToLocal(*rebased_frame,absolute);
    const auto restored = mapGlobeVehicleBodyToEcef(*rebased_frame,migrated);
    CHECK(near(restored.center,absolute.center));
    CHECK(near(restored.axisX,absolute.axisX) && near(restored.axisY,absolute.axisY)
          && near(restored.axisZ,absolute.axisZ));
    CHECK(near(restored.linearVelocity,absolute.linearVelocity));
    CHECK(near(restored.angularVelocity,absolute.angularVelocity));
    const auto local_model_origin = mapGlobeVehicleModelOrigin(tilted,bounds);
    CHECK(near(local_model_origin,{4.5,3,-4.2}));
    CHECK(near(mapGlobeVehicleModelOrigin(absolute,bounds),frame->toEcef(local_model_origin)));
    CHECK(near(mapGlobeVehicleModelOrigin(absolute,bounds),mapGlobeVehicleModelOrigin(restored,bounds)));

    // The asymmetric GLB still produces a symmetric physics proxy around
    // the original bounds centre. All four tires meet the original bottom,
    // leaving a gap between axles and real clearance under the chassis.
    const MapGlobeVehicleBounds sherpBounds{{-1.26,0,-1.7},{1.26,2.52,1.75}};
    const auto fenders = mapGlobeSherpMudguards(sherpBounds);
    CHECK(fenders.size() == 14);
    CHECK(near(fenders[1].center, {-0.926,0.46,-0.895}));
    CHECK(near(fenders[1].halfExtent.x,0.226));
    CHECK(near(fenders[1].pitchRadians,0));
    CHECK(fenders[0].pitchRadians < 0 && fenders[2].pitchRadians > 0);
    CHECK(near(fenders[3].center.y,0.23));
    CHECK(near(fenders[8].center.x,0.926));
    const auto shape = mapGlobeSherpCollisionShape(bounds);
    CHECK(shape);
    const auto extent = north->half_extent;
    const auto &front_left = shape->wheels[0];
    const auto &front_right = shape->wheels[1];
    const auto &rear_left = shape->wheels[2];
    const auto &rear_right = shape->wheels[3];
    for (const auto &wheel : shape->wheels)
    {
        CHECK(wheel.radius > 0 && wheel.halfWidth > 0);
        CHECK(near(std::abs(wheel.center.x) + wheel.halfWidth, extent.x));
        CHECK(near(std::abs(wheel.center.z) + wheel.radius, extent.z));
        CHECK(near(wheel.center.y - wheel.radius, -extent.y));
        CHECK(wheel.center.y + wheel.radius < extent.y);
        const auto suspension = aowis::physics::vehicleWheelSuspension(wheel.radius);
        CHECK(suspension.minLength > 0 && suspension.nominalLength > suspension.minLength);
        CHECK(suspension.maxLength > suspension.nominalLength);
        CHECK(suspension.maxLength - suspension.minLength < 0.48 * wheel.radius);
        CHECK(std::abs(wheel.center.z) > wheel.radius);
    }
    CHECK(near(front_left.center, {-front_right.center.x, front_right.center.y, front_right.center.z}));
    CHECK(near(front_left.center, {rear_left.center.x, rear_left.center.y, -rear_left.center.z}));
    CHECK(near(front_right.center, {rear_right.center.x, rear_right.center.y, -rear_right.center.z}));
    CHECK(front_left.center.x < 0 && front_left.center.z < 0);
    CHECK(near(shape->chassisCenter.y + shape->chassisHalfExtent.y, extent.y));
    CHECK(shape->chassisCenter.y - shape->chassisHalfExtent.y > -extent.y + 0.1);
    CHECK(shape->chassisHalfExtent.x < extent.x);
    CHECK(shape->chassisHalfExtent.z < extent.z);
    const auto translated_shape = mapGlobeSherpCollisionShape({{2,4,8},{5,6.4,14}});
    CHECK(translated_shape);
    CHECK(near(translated_shape->chassisCenter,shape->chassisCenter));
    CHECK(near(translated_shape->chassisHalfExtent,shape->chassisHalfExtent));
    for (std::size_t i = 0; i < shape->wheels.size(); ++i)
        CHECK(near(translated_shape->wheels[i].center,shape->wheels[i].center));
    // Short, tall models must not have front/rear tire intersection.
    const auto short_shape = mapGlobeSherpCollisionShape({{-1,0,-0.5},{1,4,0.5}});
    CHECK(short_shape && std::abs(short_shape->wheels[0].center.z) > short_shape->wheels[0].radius);
    CHECK(!mapGlobeSherpCollisionShape({{0,0,0},{1,0,1}}));
    CHECK(!mapGlobeSherpCollisionShape({{0,0,0},{0.002,1,1}}));

    // Raw Jolt wheel phases are forward-positive. In the baked ENU
    // mesh frame forward rolling is a negative rotation about +X.
    const auto travel = aowis::physics::vehicleWheelSuspension(0.8);
    aowis::physics::VehicleWheelState wheel;
    wheel.suspensionLength = travel.nominalLength;
    wheel.rotationAngle = std::numbers::pi / 2;
    auto motion = mapGlobeWheelMotion(0.8, wheel);
    CHECK(motion && near(motion->up_m,0) && near(motion->radians,-std::numbers::pi/2));
    wheel.suspensionLength = travel.minLength;
    wheel.rotationAngle = -std::numbers::pi / 2;
    motion = mapGlobeWheelMotion(0.8, wheel);
    CHECK(motion && near(motion->up_m,travel.nominalLength-travel.minLength)
          && near(motion->radians,std::numbers::pi/2));
    wheel.suspensionLength = travel.maxLength;
    wheel.rotationAngle = 6.0 * std::numbers::pi;
    motion = mapGlobeWheelMotion(0.8, wheel);
    CHECK(motion && motion->up_m < 0 && near(motion->radians,0));
    aowis::physics::VehicleWheelStates a{}, b{};
    CHECK(!mapGlobeWheelPoseChanged(a,b));
    b[3].rotationAngle = 0.1;
    CHECK(mapGlobeWheelPoseChanged(a,b));
    b = a;
    b[1].suspensionLength = 0.1;
    CHECK(mapGlobeWheelPoseChanged(a,b));
    CHECK(!mapGlobeWheelMotion(0.0, wheel));
    wheel.rotationAngle = std::numeric_limits<double>::quiet_NaN();
    CHECK(!mapGlobeWheelMotion(0.8, wheel));

    // Chase camera and access distances operate in metric tangent axes.
    aowis::physics::BodyState access;
    access.center = {0,1.2,0};
    const Vector access_extent{0.8,1.2,2.0};
    CHECK(near(mapGlobeChaseMinimumDistance(access_extent,0.3), std::hypot(0.8,1.2,2.0)+0.3));
    CHECK(near(mapGlobeVehicleAccessDistance({0,0,-3},access,access_extent),1.0));
    CHECK(near(mapGlobeVehicleAccessDistance({1.8,0,0},access,access_extent),1.0));
    CHECK(near(mapGlobeVehicleAccessDistance({0,0,-10},access,access_extent),8.0));
    CHECK(mapGlobeVehicleAccessStopped(access));
    access.linearVelocity = {0,0,1};
    CHECK(!mapGlobeVehicleAccessStopped(access));
    access.linearVelocity = {};
    auto chase = mapGlobeVehicleChaseCamera(access,access_extent);
    CHECK(near(chase.heading_deg,0) && chase.eye.z > 5 && chase.eye.y > 3 && chase.elevation_deg < 0);
    access.axisX = {0,0,1};
    access.axisZ = {-1,0,0};
    chase = mapGlobeVehicleChaseCamera(access,access_extent);
    CHECK(near(chase.heading_deg,90) && chase.eye.x < -5 && near(chase.eye.z,0));
    const auto below = mapGlobeVehicleChaseCamera(access,access_extent,0,80);
    CHECK(below.eye.y < access.center.y && below.elevation_deg > 0);
    const auto zoomed = mapGlobeVehicleChaseCamera(access,access_extent,0,0,2.0);
    CHECK(near(zoomed.eye.x-access.center.x,2.0*(chase.eye.x-access.center.x)));
    const auto orbit = mapGlobeVehicleChaseCamera(access,access_extent,90,0);
    CHECK(near(orbit.heading_deg,180) && orbit.eye.z < -5);
    const MapGlobeVehicleBounds cockpit_bounds{{-0.8,0,-2},{0.8,2.4,2}};
    const auto cockpit = mapGlobeVehicleCockpitCamera(access,cockpit_bounds,0,0);
    CHECK(near(cockpit.heading_deg,90) && cockpit.eye.x > access.center.x);
    CHECK(near(cockpit.eye, {0.98,1.87,-0.36}));
    const auto rear = mapGlobeVehicleCockpitCamera(access,cockpit_bounds,180,0);
    CHECK(near(std::abs(rear.heading_deg),90) && rear.heading_deg < 0);
    CHECK(near(rear.eye.x,cockpit.eye.x) && near(rear.eye.y,cockpit.eye.y));
    CHECK(near(mapGlobeChaseTerrainDistance(4.0, 0.3,
        [](double) -> std::optional<double> { return std::nullopt; }), 4.0));
    CHECK(near(mapGlobeChaseTerrainDistance(4.0, 0.3,
        [](double t) -> std::optional<double> { return t >= 0.5 ? 0.0 : 1.0; }), 1.75));
    CHECK(near(mapGlobeChaseTerrainDistance(4.0, 0.3,
        [](double) -> std::optional<double> { return 0.0; }), 0.0));
    // Emergency transitions use an angular orbit around the current body,
    // not a straight interpolation through its cabin.
    const Vector center{1,2,3};
    const Vector old_eye{1,2,9};
    const MapGlobeVehicleChase target{{1,2,-3},180,0};
    const auto clear = [](Vector) { return true; };
    const auto clear_path = [](Vector,Vector) { return true; };
    CHECK(!mapGlobeChaseSegmentOutside(center,old_eye,target.eye,3.0));
    CHECK(mapGlobeChaseSegmentOutside(center,old_eye,{7,2,3},3.0));
    CHECK(!mapGlobeChaseSegmentOutside(center,center,center,3.0));
    CHECK(mapGlobeChaseSegmentOutside(center,old_eye,old_eye,3.0));
    auto step = mapGlobeChaseTransition(center,old_eye,target,3.0,0.016,clear,clear_path);
    CHECK(step && std::abs(step->heading_deg) > 0 && std::abs(step->heading_deg) < 180);
    CHECK(near(std::hypot(step->eye.x-center.x,step->eye.y-center.y,step->eye.z-center.z),6));
    CHECK(mapGlobeChaseSegmentOutside(center,old_eye,step->eye,3.0));
    // Reject a blocked intermediate, an invalid previous eye, or a wall
    // between individually unobstructed endpoints.
    CHECK(!mapGlobeChaseTransition(center,old_eye,target,3.0,0.016,
        [&](Vector point) { return near(point,old_eye); },clear_path));
    CHECK(!mapGlobeChaseTransition(center,old_eye,target,3.0,0.016,
        [&](Vector point) { return !near(point,old_eye); },clear_path));
    CHECK(!mapGlobeChaseTransition(center,old_eye,target,3.0,0.016,clear,
        [](Vector,Vector) { return false; }));
    CHECK(!mapGlobeChaseTransition(center,center,target,3.0,0.016,clear,clear_path));
    CHECK(!mapGlobeChaseTransition(center,target.eye,target,3.0,0.016,clear,clear_path));
    // Even an angular step at the minimum distance may cut the corner
    // through the clearance sphere: refuse that chord.
    CHECK(!mapGlobeChaseTransition(center,{1,2,6},{{1,2,0},180,0},3.0,0.016,clear,clear_path));
    const auto paused = mapGlobeChaseTransition(center,old_eye,target,3.0,0.0,clear,clear_path);
    CHECK(paused && near(paused->eye,old_eye));
    const auto stalled = mapGlobeChaseTransition(center,old_eye,target,3.0,10.0,clear,clear_path);
    const auto bounded = mapGlobeChaseTransition(center,old_eye,target,3.0,0.1,clear,clear_path);
    CHECK(stalled && bounded && near(stalled->eye,bounded->eye));

    // The angular path wraps across +/-180 degrees by the short way.
    aowis::physics::BodyState wrap_body;
    const auto before_wrap = mapGlobeVehicleChaseCamera(wrap_body,access_extent,179);
    const auto after_wrap = mapGlobeVehicleChaseCamera(wrap_body,access_extent,-179);
    const auto wrapped_step = mapGlobeChaseTransition(wrap_body.center,before_wrap.eye,
        after_wrap,3.0,0.016,clear,clear_path);
    CHECK(wrapped_step && wrapped_step->heading_deg > 179 && wrapped_step->heading_deg < 181);
    // Frame-to-frame recovery converges without a blind final interpolation.
    Vector current = old_eye;
    int steps = 0;
    for (; steps < 200; ++steps)
    {
        const auto next = mapGlobeChaseTransition(center,current,target,3.0,0.016,clear,clear_path);
        if (!next)
            break;
        CHECK(mapGlobeChaseSegmentOutside(center,current,next->eye,3.0));
        current = next->eye;
    }
    CHECK(steps > 1 && steps < 200);
    CHECK(std::hypot(current.x-target.eye.x,current.y-target.eye.y,current.z-target.eye.z) < 0.01);

    const MapGlobeVehicleBounds bikeBounds{{-.487,.002,-1.142},{.487,1.510,1.168}};
    const auto bikeBox = mapGlobeVehicleCollisionBox(*frame,origin,0,0,0,bikeBounds);
    CHECK(bikeBox);
    const auto bikeBody = mapGlobeVehicleInitialBodyState(*bikeBox);
    const auto riderEye = mapGlobeVehicleCockpitCamera(bikeBody,bikeBounds,0,0,MapGlobeVehicleKind::Motorbike);
    CHECK(near(riderEye.eye,{0,1.64,.145}) && near(riderEye.heading_deg,0));
    CHECK(mapGlobeMotorbikeApproach({.85,.05,-.4}));
    CHECK(mapGlobeMotorbikeApproach({-.85,.05,-.4}));
    CHECK(!mapGlobeMotorbikeApproach({0,.05,1.3}));
    CHECK(!mapGlobeMotorbikeApproach({1,1.3,-.4}));
    CHECK(!mapGlobeMotorbikeApproach({2.6,.05,-.4}));
    const MapGlobeVehicleBounds buggyBounds{{-1.149,-.003,-1.971},{1.149,2.141,2.030}};
    const auto buggyBox = mapGlobeVehicleCollisionBox(*frame,origin,0,0,0,buggyBounds);
    CHECK(buggyBox);
    const auto buggyBody = mapGlobeVehicleInitialBodyState(*buggyBox);
    const auto buggyEye = mapGlobeVehicleCockpitCamera(buggyBody,buggyBounds,0,0,MapGlobeVehicleKind::Buggy);
    CHECK(near(buggyEye.eye, {-.34,1.52,.12}) && near(buggyEye.heading_deg,0));
    const MapGlobeVehicleBounds desertBounds{{-1.059,-0.005,-2.205},{1.059,1.841,1.849}};
    const std::optional<MapGlobeVehicleCollisionBox> desertBox = mapGlobeVehicleCollisionBox(*frame,origin,0,0,0,desertBounds);
    CHECK(desertBox);
    const MapGlobeVehicleChase desertEye = mapGlobeVehicleCockpitCamera(mapGlobeVehicleInitialBodyState(*desertBox),
        desertBounds,0,0,MapGlobeVehicleKind::DesertBuggy);
    CHECK(near(desertEye.eye, {-.31,1.29,.325}) && near(desertEye.heading_deg,0));
    CHECK(mapGlobeBuggyApproach({-1.15,.05,-.10}));
    CHECK(mapGlobeBuggyApproach({1.15,.05,.10}));
    CHECK(!mapGlobeBuggyApproach({1.15,.05,1.30}));
    CHECK(!mapGlobeBuggyApproach({.55,.05,0}));
    CHECK(!mapGlobeBuggyApproach({2.6,.05,0}));
    const auto buggyTravel = aowis::physics::vehicleWheelSuspension(.438,true);
    const auto normalTravel = aowis::physics::vehicleWheelSuspension(.438);
    CHECK(buggyTravel.maxLength-buggyTravel.minLength > 2*(normalTravel.maxLength-normalTravel.minLength));
    aowis::physics::VehicleWheelState buggyWheel;
    buggyWheel.suspensionLength = buggyTravel.nominalLength;
    const auto wheelMotion = mapGlobeWheelMotion(.438,buggyWheel,true);
    CHECK(wheelMotion && near(wheelMotion->up_m,0.0));
    aowis::physics::VehicleWheelStates beforeSteer{}, afterSteer{};
    afterSteer[0].steerAngle=.2;
    CHECK(mapGlobeWheelPoseChanged(beforeSteer,afterSteer));

    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(!mapGlobeSherpCollisionShape({{0,nan,0},{1,1,1}}));
    CHECK(!mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, nan, bounds));
    CHECK(!mapGlobeVehicleCollisionBox(*frame, origin, 0, 91, 0, bounds));
    CHECK(!mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, 0, {{0,0,0},{1,0,1}}));
    CHECK(!mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, 0, {{1,1,1},{0,0,0}}));
    CHECK(!mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, 0, {{0,0,nan},{1,1,1}}));
    return EXIT_SUCCESS;
}
