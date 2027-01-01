#include "map/render/map_globe_vehicle_boarding.h"
#include "map/render/map_globe_vehicle_access.h"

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
    CHECK(rearApproach({0,0,-2.5},bounds));
    CHECK(!rearApproach(front,bounds));
    CHECK(!rearApproach({1.55,0,0},bounds));
    CHECK(!rearApproach({0,1,-2.5},bounds));
    CHECK(!rearApproach({0,0,-5},bounds));
    CHECK(boardingSide(front,bounds,true,true) == MapGlobeEntranceSide::Front);
    CHECK(boardingSide({0,0,-2.5},bounds,true,true) == MapGlobeEntranceSide::Rear);
    for (bool frontAvailable : {false,true})
        for (bool rearAvailable : {false,true})
        {
            CHECK(!boardingSide({1.55,0,0},bounds,frontAvailable,rearAvailable));
            CHECK(!boardingSide({-1.55,0,0},bounds,frontAvailable,rearAvailable));
            CHECK(boardingSide(front,bounds,frontAvailable,rearAvailable).has_value() == frontAvailable);
            CHECK(boardingSide({0,0,-2.5},bounds,frontAvailable,rearAvailable).has_value() == rearAvailable);
            // Exercise every exit selection outcome (including missing
            // rig support), with front precedence and no side fallback.
            for (bool frontClear : {false,true})
                for (bool rearClear : {false,true})
                {
                    int frontAttempts = 0, rearAttempts = 0;
                    const bool exited = tryExit(frontAvailable,rearAvailable,[&](bool rear) {
                        if (rear) { ++rearAttempts; return rearClear; }
                        ++frontAttempts;
                        return frontClear;
                    });
                    CHECK(exited == ((frontAvailable && frontClear) || (rearAvailable && rearClear)));
                    CHECK(frontAttempts == int(frontAvailable));
                    CHECK(rearAttempts == int(rearAvailable && !(frontAvailable && frontClear)));
                }
        }
    // A low obstacle can block a ladder even if the head can pass over it.
    CHECK(!exitLowerCorridorClear(bounds,false,{EntranceX,1.7,StagingForward},
        [](Vector a,Vector b,double r) { return !(a.z < 2.3 && b.z > 2.3 && a.y-r < 1.0); }));
    CHECK(exitLowerCorridorClear(bounds,true,{0,1.7,RearStagingForward},
        [](Vector a,Vector b,double r) { return !(a.z < 2.3 && b.z > 2.3 && a.y-r < 1.0); }));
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
    moved.center.x += .81;
    CHECK(!stayedNear(body,moved));
    moved = body;
    moved.linearVelocity.x = .6;
    CHECK(!stable(moved) && slow(moved));
    moved.linearVelocity.x = 4.0;
    CHECK(!slow(moved));
    moved = body;
    moved.axisY = {0,.8,.6};
    CHECK(stable(moved));
    CHECK(!stayedNear(body,moved));
    moved.axisY = {0,.6,.8};
    CHECK(!standing(moved) && !stable(moved));

    const Camera initial{{.30,1.7,3.40},-179,12};
    for (double initialDoor : {0.0,1.0,MapGlobeEntranceTimes.back()})
    {
        const Path path(initial,1.7,initialDoor);
        // Preserve the exact old authored time, played at double speed.
        const double oldAlign = std::clamp(.65+.45*length(subtract(initial.eye,Vector{EntranceX,1.7,StagingForward})),.65,1.60);
        const double oldDuration = oldAlign+(MapGlobeEntranceTimes.back()-initialDoor)
            +ClearEntranceSeconds+MapGlobeEntranceTimes.back();
        CHECK(near(path.duration(),oldDuration*.5));
        CHECK(near(path.alignEnd(),oldAlign*.5));
        CHECK(near(path.climbStart()-path.alignEnd(),(MapGlobeEntranceTimes.back()-initialDoor)*.5));
        if (initialDoor < MapGlobeEntranceTimes.back())
        {
            const double halfOpening = (path.climbStart()+path.alignEnd())*.5;
            CHECK(near(path.sample(halfOpening).door_seconds,
                (initialDoor+MapGlobeEntranceTimes.back())*.5));
        }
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
        // A rotated, off-centre body must publish exactly the same eye
        // after boarding as the first frame of the occupied cockpit.
        const auto cockpit = mapGlobeVehicleCockpitCamera(body,bounds,0,0);
        CHECK(near(cockpit.eye,fromModel(body,bounds,end.camera.eye)));
        CHECK(near(direction(end.camera),Vector{0,0,1}));
        CHECK(end.door_seconds == 0.0);
        CHECK(near(path.sample((path.closingStart()+path.duration())*.5).door_seconds,
            MapGlobeEntranceTimes.back()*.5));

        // The intermediate climb/seat points are pass-through knots,
        // not individual eased moves. Verify nonzero forward velocity
        // and continuity of BOTH its first and second derivatives.
        constexpr double h = .00001;
        const auto delta = [](const Camera &a,const Camera &b) {
            return std::array<double,5>{a.eye.x-b.eye.x,a.eye.y-b.eye.y,a.eye.z-b.eye.z,
                std::remainder(a.yaw-b.yaw,360.0),a.pitch-b.pitch};
        };
        for (const double knot : {.46,.95,1.42,1.89,2.34,2.80,3.30,SeatSeconds})
        {
            const double t = path.climbStart()+knot/PlaybackRate;
            const auto v0 = delta(path.sample(t-h).camera,path.sample(t-2*h).camera);
            const auto vl = delta(path.sample(t).camera,path.sample(t-h).camera);
            const auto vr = delta(path.sample(t+h).camera,path.sample(t).camera);
            const auto v1 = delta(path.sample(t+2*h).camera,path.sample(t+h).camera);
            if (knot < SeatSeconds)
                CHECK(vl[2]/h < -.15 && vr[2]/h < -.15);
            else
                CHECK(std::abs(vl[2]/h) < .001 && std::abs(vr[2]/h) < .001);
            for (std::size_t i=0;i<vl.size();++i)
            {
                const double velocityTolerance = i<3 ? .001 : .03;
                const double accelerationTolerance = i<3 ? .04 : 1.0;
                CHECK(std::abs((vl[i]-vr[i])/h) < velocityTolerance);
                CHECK(std::abs(((vl[i]-v0[i])-(v1[i]-vr[i]))/(h*h)) < accelerationTolerance);
            }
        }

        // At alignment/wait/climb boundaries translation and orientation
        // ease all the way to rest, even for an already-open entrance.
        for (double t : {path.alignEnd(),path.climbStart()})
        {
            const auto left = delta(path.sample(t).camera,path.sample(t-h).camera);
            const auto right = delta(path.sample(t+h).camera,path.sample(t).camera);
            for (std::size_t i=0;i<left.size();++i)
                CHECK(std::abs(left[i]/h) < .001 && std::abs(right[i]/h) < .001);
        }

        Camera previous = start.camera;
        for (double t=.01; t<path.duration(); t+=.01)
        {
            const auto pose = path.sample(t);
            CHECK(finite(pose.camera.eye));
            CHECK(length(subtract(pose.camera.eye,previous.eye)) < .08);
            if (t > path.climbStart()+.01)
                CHECK(pose.camera.eye.z <= previous.eye.z+1e-9);
            CHECK(std::abs(std::remainder(pose.camera.yaw-previous.yaw,360.0)) < 5);
            CHECK(pose.door_seconds >= 0 && pose.door_seconds <= MapGlobeEntranceTimes.back());
            previous = pose.camera;
        }
    }
    const Camera rearInitial{{.25,1.70,-2.65},170,-5};
    for (double initialDoor : {0.0,.8,MapGlobeRearEntranceSeconds})
    {
        const RearPath path(rearInitial,1.70,initialDoor);
        const auto start = path.sample(0);
        CHECK(start.rear && start.stage == Stage::Align);
        CHECK(near(start.camera.eye,rearInitial.eye) && near(start.door_seconds,initialDoor));
        CHECK(near(path.sample(path.climbStart()).door_seconds,MapGlobeRearEntranceSeconds));
        CHECK(path.sample(path.climbStart()+1.3).stage == Stage::Traverse);
        // The camera climbs over the engine enclosure and then drops
        // into the lower cockpit; it is not a flat walk through the cab.
        const auto overEngine = path.sample(path.climbStart()+4.35/PlaybackRate).camera.eye;
        CHECK(overEngine.y > 2.15 && overEngine.z > -.4 && overEngine.z < .4);
        CHECK(overEngine.y > path.sample(path.climbStart()+5.15/PlaybackRate).camera.eye.y+.15);
        CHECK(near(path.sample(path.closingStart()).door_seconds,MapGlobeRearEntranceSeconds));
        CHECK(path.sample(path.closingStart()+.2).door_seconds < MapGlobeRearEntranceSeconds);
        CHECK(path.sample(path.duration()-.5).stage == Stage::Seat);
        const auto end = path.sample(path.duration());
        CHECK(end.rear && end.stage == Stage::Complete && end.door_seconds == 0);
        CHECK(near(end.camera.eye,DriverEye.eye) && near(direction(end.camera),direction(DriverEye)));
        auto prev = start;
        for (double t=.01; t<=path.duration(); t+=.01)
        {
            const auto pose = path.sample(t);
            CHECK(pose.rear && finite(pose.camera.eye));
            CHECK(length(subtract(pose.camera.eye,prev.camera.eye)) < .08);
            CHECK(std::abs(std::remainder(pose.camera.yaw-prev.camera.yaw,360.0)) < 10);
            CHECK(pose.door_seconds >= 0 && pose.door_seconds <= MapGlobeRearEntranceSeconds);
            prev = pose;
        }
        constexpr double h=.00001;
        for (double knot : RearClimbTimes)
        {
            const double t=path.climbStart()+knot/PlaybackRate;
            const auto left=path.sample(t-h).camera;
            const auto mid=path.sample(t).camera;
            const auto right=path.sample(t+h).camera;
            CHECK(length(subtract(subtract(mid.eye,left.eye),subtract(right.eye,mid.eye)))/h < .001);
        }
    }

    const Camera seated{DriverEye.eye,65,-20};
    // Non-nominal landing orientation/height also ends exactly at the
    // real ground camera; the authored corridor itself is shared.
    const Camera landing{{.08,1.76,2.88},ExitLookBackDegrees-3,4};
    for (double initialDoor : {0.0,1.0,MapGlobeEntranceTimes.back()})
    {
        ExitPath path(seated,landing,initialDoor);
        const auto start = path.sample(0);
        CHECK(start.stage == Stage::ExitOpen && isExitStage(start.stage));
        CHECK(near(start.camera.eye,seated.eye));
        CHECK(near(start.camera.yaw,seated.yaw));
        CHECK(near(start.camera.pitch,seated.pitch));
        CHECK(near(start.door_seconds,initialDoor));
        if (initialDoor == 0.0)
            CHECK(near(path.duration(),3.5));
        // The view turns toward the actual central hatch while it opens.
        const auto hatch = path.sample(path.descentStart()).camera;
        const auto expected = cameraAt(DriverEye.eye,subtract({EntranceX,1.63,1.48},DriverEye.eye));
        CHECK(near(direction(hatch),direction(expected)));
        CHECK(hatch.yaw > 30 && hatch.pitch < -10);
        const auto departure = path.sample(path.descentStart()+.01);
        CHECK(departure.stage == Stage::LeaveSeat);
        CHECK(near(departure.door_seconds,MapGlobeEntranceTimes.back()));
        const auto descent = path.sample(path.descentStart()+1.0);
        CHECK(descent.stage == Stage::Descend);
        CHECK(descent.camera.eye.z > DriverEye.eye.z && descent.camera.pitch < 0);
        CHECK(near(path.sample(path.duration()-.01).door_seconds,MapGlobeEntranceTimes.back()));
        const auto end = path.sample(path.duration());
        CHECK(end.stage == Stage::Complete && !isExitStage(end.stage));
        CHECK(near(end.door_seconds,MapGlobeEntranceTimes.back()));
        CHECK(direction(end.camera).z < -.6);
        CHECK(direction(end.camera).z > -.85);

        // Grounded walking is enabled at this sample. The independent
        // door motion starts fully open, closes at the scripted rate,
        // and can still be reversed using the original preview rate.
        MapGlobeEntranceMotion closure;
        closure.synchronizeBoarding(end.door_seconds,10.0);
        closure.setOpen(false,10.0,PlaybackRate);
        CHECK(closure.moving() && !closure.targetOpen());
        CHECK(near(closure.positionSeconds(),end.door_seconds));
        closure.advanceTo(10.0+end.door_seconds/PlaybackRate*.5);
        CHECK(near(closure.positionSeconds(),end.door_seconds*.5));
        closure.advanceTo(10.0+end.door_seconds/PlaybackRate+.01);
        CHECK(!closure.moving() && closure.pose().closed());
        closure.synchronizeBoarding(end.door_seconds,20.0);
        closure.setOpen(false,20.0,PlaybackRate);
        closure.advanceTo(20.5);
        CHECK(near(closure.positionSeconds(),end.door_seconds-0.5*PlaybackRate));
        closure.setOpen(true,20.5);
        closure.advanceTo(20.75);
        CHECK(near(closure.positionSeconds(),end.door_seconds-0.5*PlaybackRate+.25));
        CHECK(near(end.camera.eye,landing.eye) && near(end.camera.yaw,landing.yaw) &&
            near(end.camera.pitch,landing.pitch));

        // The entire exit must trace the same, continuously moving
        // spatial trajectory without per-knot easing to a stop.
        for (double t=.001;t<SeatSeconds;t+=.001)
        {
            const auto pose = path.sample(path.descentStart()+t/PlaybackRate);
            CHECK(near(pose.camera.eye,climbEyeAt(landing.eye,SeatSeconds-t)));
            CHECK(near(pose.door_seconds,MapGlobeEntranceTimes.back()));
        }
        constexpr double h=.00001;
        for (double knot : ClimbTimes)
        {
            const double t=path.descentStart()+(SeatSeconds-knot)/PlaybackRate;
            const auto left=path.sample(t-h).camera;
            const auto mid=path.sample(t).camera;
            const auto right=path.sample(t+h).camera;
            const Vector vl=subtract(mid.eye,left.eye), vr=subtract(right.eye,mid.eye);
            CHECK(length(subtract(vl,vr))/h < .001);
            CHECK(std::abs(std::remainder(mid.yaw-left.yaw,360.0)
                -std::remainder(right.yaw-mid.yaw,360.0))/h < .03);
            if (knot>0 && knot<SeatSeconds)
                CHECK(vl.z/h > .15 && vr.z/h > .15);
        }

        // Real reserved ground may settle during the opening. The final
        // sample is then the updated horizontal walking eye, not a cut.
        const Camera settled{{.075,1.71,2.88},ExitLookBackDegrees-3.1,3.8};
        path.setLanding(settled);
        CHECK(near(path.sample(path.duration()).camera.eye,settled.eye));
        CHECK(near(direction(path.sample(path.duration()).camera),direction(settled)));
    }
    const Camera rearLanding{{.02,1.72,-3.12},-45,2};
    CHECK(validExitLanding(rearLanding,true) && !validExitLanding(rearLanding,false));
    CHECK(validExitLanding(landing,false) && !validExitLanding(landing,true));
    CHECK(!validExitLanding({{1.8,1.72,-3.12},-45,2},true));
    CHECK(!validExitLanding({{0,1.72,-1.4},-45,2},true));
    CHECK(!validExitLanding({{0,1.72,-5.0},-45,2},true));
    for (double initialDoor : {0.0,1.0,MapGlobeRearEntranceSeconds})
    {
        ExitPath path(seated,rearLanding,initialDoor,true);
        const auto start = path.sample(0);
        CHECK(path.rearExit() && start.rear);
        CHECK(start.stage == (initialDoor < MapGlobeRearEntranceSeconds ? Stage::ExitOpen : Stage::LeaveSeat));
        CHECK(near(start.camera.eye,seated.eye) && near(direction(start.camera),direction(seated)));
        CHECK(near(start.door_seconds,initialDoor));
        CHECK(near(path.descentStart(),0.0));
        CHECK(near(path.duration(),RearSeatSeconds/PlaybackRate));
        CHECK(path.groundRequiredTime() >= .35);
        const auto turn = path.sample(.45);
        CHECK(length(subtract(turn.camera.eye,seated.eye)) > .10);
        CHECK(std::abs(std::remainder(turn.camera.yaw-seated.yaw,360.0)) > 20);
        if (initialDoor == 0.0)
            CHECK(turn.stage == Stage::ExitOpen && turn.door_seconds > 0.0 && turn.door_seconds < MapGlobeRearEntranceSeconds);
        const auto facingRear = path.sample(.9);
        CHECK(direction(facingRear.camera).z < -.90);
        const auto engine = path.sample((RearSeatSeconds-4.35)/PlaybackRate);
        CHECK(engine.camera.eye.y > 2.15 && std::abs(engine.camera.eye.z-.10) < 1e-8);
        const double clearTime = (RearSeatSeconds-RearClearSeconds)/PlaybackRate;
        CHECK(near(path.sample(clearTime).door_seconds,MapGlobeRearEntranceSeconds));
        const auto end = path.sample(path.duration());
        CHECK(end.rear && end.stage == Stage::Complete);
        CHECK(near(end.camera.eye,rearLanding.eye) && near(direction(end.camera),direction(rearLanding)));
        CHECK(near(end.door_seconds,MapGlobeRearEntranceSeconds) && direction(end.camera).z > .6);

        Camera previous = start.camera;
        for (double t=.01; t<path.duration(); t+=.01)
        {
            const auto pose = path.sample(t);
            CHECK(pose.rear && isExitStage(pose.stage));
            CHECK(length(subtract(pose.camera.eye,previous.eye)) < .08);
            CHECK(std::abs(std::remainder(pose.camera.yaw-previous.yaw,360.0)) < 12);
            CHECK(pose.door_seconds >= 0.0 && pose.door_seconds <= MapGlobeRearEntranceSeconds);
            CHECK(near(pose.camera.eye,rearClimbEyeAt(rearLanding.eye,RearSeatSeconds-t*PlaybackRate)));
            CHECK(near(pose.door_seconds,std::min(MapGlobeRearEntranceSeconds,initialDoor+t*PlaybackRate)));
            if (pose.stage == Stage::Descend)
                CHECK(near(pose.door_seconds,MapGlobeRearEntranceSeconds));
            // No stationary opening interval: even while the hatch moves,
            // the eye follows the same uninterrupted reverse spatial curve.
            CHECK(length(subtract(pose.camera.eye,seated.eye)) > 1e-8);
            previous = pose.camera;
        }
        constexpr double h=.00001;
        for (double knot : RearClimbTimes)
        {
            const double t=path.descentStart()+(RearSeatSeconds-knot)/PlaybackRate;
            const auto left=path.sample(t-h).camera, mid=path.sample(t).camera, right=path.sample(t+h).camera;
            CHECK(length(subtract(subtract(mid.eye,left.eye),subtract(right.eye,mid.eye)))/h < .001);
            CHECK(std::abs(std::remainder(mid.yaw-left.yaw,360.0)
                -std::remainder(right.yaw-mid.yaw,360.0))/h < .03);
        }
        if (initialDoor == 0.0)
        {
            const double t=MapGlobeRearEntranceSeconds/PlaybackRate;
            const auto left=path.sample(t-h).camera, mid=path.sample(t).camera, right=path.sample(t+h).camera;
            CHECK(length(subtract(mid.eye,left.eye))/h > .10);
            CHECK(length(subtract(subtract(mid.eye,left.eye),subtract(right.eye,mid.eye)))/h < .001);
        }
        const Camera settled{{.04,1.67,-3.13},-44,3};
        path.setLanding(settled);
        CHECK(near(path.sample(path.duration()).camera.eye,settled.eye));
        CHECK(near(direction(path.sample(path.duration()).camera),direction(settled)));
        // Front stays closed; rear starts closing on its independent clock
        // after occupancy/walking handoff, even from a partially open start.
        MapGlobeVehiclePlacement vehicle;
        MapGlobeEntranceMotion &closure = vehicle.entranceMotion(end.rear);
        closure.synchronizeBoarding(closure.duration(),10.0);
        closure.setOpen(false,10.0,PlaybackRate);
        CHECK(vehicle.entrance.pose().closed() && closure.moving());
        CHECK(near(closure.positionSeconds(),MapGlobeRearEntranceSeconds));
        closure.advanceTo(10.0+MapGlobeRearEntranceSeconds/PlaybackRate+.01);
        CHECK(!closure.moving() && closure.pose().rearClosed());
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
