#include "map/render/map_globe_vehicle_boarding.h"

#include <cstdlib>
#include <iostream>
#include <limits>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "SHERP boarding check failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; \
} } while (false)

namespace
{
bool near(double a,double b) { return std::abs(a-b) < 1e-8; }
bool near(aowis::physics::Vector a,aowis::physics::Vector b)
{
    return near(a.x,b.x) && near(a.y,b.y) && near(a.z,b.z);
}
}

int main()
{
    using namespace MapGlobeBoarding;
    const MapGlobeVehicleBounds bounds{{-1.28,0,-1.7},{1.32,2.4,1.96}};
    const Vector front{.05,0,2.75};
    CHECK(frontApproach(front,bounds));
    CHECK(!frontApproach({1.55,0,0},bounds));
    CHECK(!frontApproach({0,0,-2.5},bounds));
    CHECK(!frontApproach({.05,1,2.75},bounds));
    CHECK(!frontApproach({.05,0,5},bounds));
    CHECK(!frontApproach({std::numeric_limits<double>::quiet_NaN(),0,3},bounds));
    BodyState body{};
    body.center = {20,3,-50};
    body.axisX = {0,0,-1};
    body.axisY = {0,1,0};
    body.axisZ = {1,0,0};
    CHECK(near(toModel(body,bounds,fromModel(body,bounds,front)),front));
    CHECK(near(directionFromModel(body,{0,0,1}),Vector{-1,0,0}));
    CHECK(frontApproach(toModel(body,bounds,fromModel(body,bounds,front)),bounds));
    CHECK(stable(body));
    BodyState moved = body;
    moved.center.x += .41;
    CHECK(!stayedNear(body,moved));
    moved = body;
    moved.linearVelocity.x = .3;
    CHECK(!stable(moved));
    moved = body;
    moved.axisY = {0,.8,.6};
    CHECK(!stable(moved));
    CHECK(!stayedNear(body,moved));

    const Camera initial{{.30,1.7,3.40},-179,12};
    for (double initialDoor : {0.0,1.0,MapGlobeEntranceTimes.back()})
    {
        const Path path(initial,1.7,initialDoor);
        const auto start = path.sample(0);
        CHECK(start.stage == Stage::Align);
        CHECK(near(start.camera.eye,initial.eye));
        CHECK(near(start.door_seconds,initialDoor));
        const auto climb = path.sample(path.climbStart()+.01);
        CHECK(climb.stage == Stage::Climb);
        CHECK(near(climb.door_seconds,MapGlobeEntranceTimes.back()));
        CHECK(near(path.sample(path.closingStart()-.01).door_seconds,MapGlobeEntranceTimes.back()));
        CHECK(path.sample(path.closingStart()+.01).stage == Stage::Seat);
        CHECK(path.sample(path.closingStart()+.01).camera.eye.z <= 1.24);
        CHECK(path.sample(path.closingStart()+.01).door_seconds < MapGlobeEntranceTimes.back());
        const auto end = path.sample(path.duration());
        CHECK(end.stage == Stage::Complete);
        CHECK(near(end.camera.eye,DriverEye.eye));
        CHECK(near(direction(end.camera),Vector{0,0,1}));
        CHECK(near(end.door_seconds,0));
        Camera previous = start.camera;
        for (double t=.01; t<path.duration(); t+=.01)
        {
            const auto pose = path.sample(t);
            CHECK(finite(pose.camera.eye));
            CHECK(length(subtract(pose.camera.eye,previous.eye)) < .04);
            CHECK(std::abs(std::remainder(pose.camera.yaw-previous.yaw,360.0)) < 5);
            CHECK(pose.door_seconds >= 0 && pose.door_seconds <= MapGlobeEntranceTimes.back());
            previous = pose.camera;
        }
    }
    MapGlobeEntranceMotion motion;
    motion.synchronizeBoarding(2.0,10.0);
    CHECK(near(motion.positionSeconds(),2.0));
    motion.setOpen(false,10.0);
    motion.advanceTo(10.5);
    CHECK(near(motion.positionSeconds(),1.5));
    motion.advanceTo(12.0);
    CHECK(motion.pose().closed());
    return EXIT_SUCCESS;
}
