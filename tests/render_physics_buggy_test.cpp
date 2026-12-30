#include "physics/physics_world.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <iostream>
using namespace aowis::physics;
#define CHECK(x) do { if (!(x)) { std::cerr << "Buggy physics failed at " << __LINE__ << ": " << #x << '\n'; return EXIT_FAILURE; } } while(false)
static int drive(const VehicleCollisionShape &buggy)
{
    World world;
    CHECK(world.addBox({0,-1,0},{250,1,250},false));
    BodyState initial;
    initial.center = {0,1.15,0};
    const auto car = world.addDynamicVehicleBody(buggy,initial,900);
    CHECK(car);
    VehicleWheelStates wheels;
    BodyState body;
    for (int i=0;i<240;++i) CHECK(world.advance(1.0/60));
    CHECK(world.vehicleWheelStates(car,wheels));
    for (const VehicleWheelState &wheel : wheels) CHECK(wheel.grounded);
    VehicleDriveState levers;
    CHECK(!world.vehicleDriveState(car,levers));
    CHECK(world.setVehicleDriveInput(car,{1,0,false}));
    for (int i=0;i<240;++i) CHECK(world.advance(1.0/60));
    CHECK(world.bodyState(car,body) && body.center.z < -2.0);
    CHECK(world.setVehicleDriveInput(car,{1,1,false}));
    for (int i=0;i<60;++i) CHECK(world.advance(1.0/60));
    CHECK(world.vehicleWheelStates(car,wheels));
    CHECK(std::abs(wheels[0].steerAngle)>.005 && std::abs(wheels[1].steerAngle)>.005);
    CHECK(std::abs(wheels[2].steerAngle)<.001 && std::abs(wheels[3].steerAngle)<.001);
    world.parkVehicles();
    for (int i=0;i<240;++i) CHECK(world.advance(1.0/60));
    CHECK(world.bodyState(car,body) && std::hypot(body.linearVelocity.x,body.linearVelocity.z)<.5);
    CHECK(world.remove(car));
    return EXIT_SUCCESS;
}

// The soft springs carry the buggy level at its nominal ride height, let it
// lean visibly but safely in a curve, and dive when it brakes.
static int suspension(const VehicleCollisionShape &buggy)
{
    constexpr double degrees = 57.295779513;
    World world;
    CHECK(world.addBox({0,-1,0},{900,1,900},false));
    BodyState initial, body;
    initial.center = {0,1.2,0};
    const World::Body car = world.addDynamicVehicleBody(buggy,initial,900);
    CHECK(car);
    for (int i=0;i<480;++i) CHECK(world.advance(1.0/60));
    VehicleWheelStates wheels;
    CHECK(world.vehicleWheelStates(car,wheels) && world.bodyState(car,body));
    for (std::size_t i=0;i<4;++i)
    {
        const WheelSuspensionGeometry travel = vehicleWheelSuspension(buggy.wheels[i].radius,true);
        CHECK(std::abs(wheels[i].suspensionLength-travel.nominalLength) < .02);
        CHECK(travel.nominalLength-travel.minLength > .15 && travel.maxLength-travel.nominalLength > .20);
    }
    CHECK(std::abs(body.axisZ.y)*degrees < .5);
    CHECK(world.setVehicleDriveInput(car,{1,0,true}));
    for (int i=0;i<3000 && std::hypot(body.linearVelocity.x,body.linearVelocity.z)<14.0;++i)
        CHECK(world.advance(1.0/60) && world.bodyState(car,body));
    // Right, then left at full lock.
    for (const double turn : {1.0,-1.0})
    {
        double lean = 0;
        CHECK(world.setVehicleDriveInput(car,{.6,turn,true}));
        for (int i=0;i<150;++i)
        {
            CHECK(world.advance(1.0/60) && world.bodyState(car,body));
            CHECK(body.axisY.y > .96);
            if (i>60) lean = std::max(lean,turn*std::asin(body.axisX.y)*degrees);
        }
        CHECK(lean > 4.0 && lean < 12.0); // outwards
    }
    CHECK(world.setVehicleDriveInput(car,{1,0,true}));
    for (int i=0;i<240;++i) CHECK(world.advance(1.0/60));
    double dive = 0;
    CHECK(world.setVehicleDriveInput(car,{-1,0,false}));
    for (int i=0;i<45;++i)
    {
        CHECK(world.advance(1.0/60) && world.bodyState(car,body));
        dive = std::max(dive,std::asin(body.axisZ.y)*degrees);
    }
    CHECK(dive > 2.0 && dive < 12.0); // nose down
    return EXIT_SUCCESS;
}

// Full power and full lock hold a drift instead of a spin, letting go of the
// keys ends it, and the low first gear climbs a 30 degree slope.
static int driftAndClimb(const VehicleCollisionShape &buggy)
{
    constexpr double degrees = 57.295779513;
    {
        World world;
        CHECK(world.addBox({0,-1,0},{900,1,900},false));
        BodyState initial, body;
        initial.center = {0,1.2,0};
        const World::Body car = world.addDynamicVehicleBody(buggy,initial,900);
        CHECK(car);
        const std::function<double()> slide = [&]() {
            const Vector &v = body.linearVelocity;
            return std::abs(std::atan2(v.x*body.axisX.x+v.z*body.axisX.z,-(v.x*body.axisZ.x+v.z*body.axisZ.z)))*degrees;
        };
        CHECK(world.setVehicleDriveInput(car,{1,0,true}));
        for (int i=0;i<3000 && std::hypot(body.linearVelocity.x,body.linearVelocity.z)<14.0;++i)
            CHECK(world.advance(1.0/60) && world.bodyState(car,body));
        double furthest = 0;
        for (int i=0;i<210;++i)
        {
            CHECK(world.setVehicleDriveInput(car,{1,1,true,i<30}));
            CHECK(world.advance(1.0/60) && world.bodyState(car,body));
            CHECK(body.axisY.y > .96);
            furthest = std::max(furthest,slide());
        }
        CHECK(furthest > 15.0 && furthest < 60.0);
        CHECK(std::hypot(body.linearVelocity.x,body.linearVelocity.z) > 5.0);
        CHECK(world.setVehicleDriveInput(car,{.5,0,true}));
        for (int i=0;i<150;++i) CHECK(world.advance(1.0/60) && world.bodyState(car,body));
        CHECK(slide() < 4.0);
    }
    World world;
    const double tilt = 30.0/degrees, size = 600, rise = size*std::tan(tilt);
    CHECK(world.addTerrainMesh({},{{-size,rise,-size},{-size,-rise,size},{size,-rise,size},{size,rise,-size}},{0,1,2,0,2,3}));
    BodyState initial, body;
    initial.center = {0,1.4,0};
    initial.axisY = {0,std::cos(tilt),std::sin(tilt)};
    initial.axisZ = {0,-std::sin(tilt),std::cos(tilt)};
    const World::Body car = world.addDynamicVehicleBody(buggy,initial,900);
    CHECK(car);
    for (int i=0;i<90;++i) CHECK(world.advance(1.0/60));
    CHECK(world.bodyState(car,body));
    const double start = body.center.y;
    CHECK(world.setVehicleDriveInput(car,{1,0}));
    for (int i=0;i<600;++i) CHECK(world.advance(1.0/60));
    CHECK(world.bodyState(car,body) && body.center.y > start+3.0);
    return EXIT_SUCCESS;
}

int main()
{
    VehicleCollisionShape buggy;
    buggy.buggy = true;
    buggy.chassisCenter = {0,-.25,0};
    buggy.chassisHalfExtent = {.61,.46,1.48};
    buggy.wheels = {{{{-.915,-.636,-1.27},.438,.145},{{.915,-.636,-1.27},.438,.145},
        {{-.970,-.616,1.33},.458,.164},{{.970,-.616,1.33},.458,.164}}};
    buggy.characterBoxes = {{{0,.78,.32},{.64,.08,.54},0},
        {{0,-.45,-1.82},{.49,.12,.17},0}};
    CHECK(drive(buggy) == EXIT_SUCCESS);
    CHECK(suspension(buggy) == EXIT_SUCCESS);
    CHECK(driftAndClimb(buggy) == EXIT_SUCCESS);

    VehicleCollisionShape desert;
    desert.buggy = true;
    desert.chassisCenter = {0,-0.278,-0.078};
    desert.chassisHalfExtent = {.61,.28,1.15};
    desert.wheels = {{{{-.90,-0.538,-1.598},.385,.124},{{.90,-0.538,-1.598},.385,.124},
        {{-.90,-0.498,1.242},.425,.159},{{.90,-0.498,1.242},.425,.159}}};
    desert.characterBoxes = {{{0,0.542,0.112},{.53,.04,.44},0},
        {{0,-0.258,-1.978},{.48,.18,.06},0}};
    CHECK(drive(desert) == EXIT_SUCCESS);
    CHECK(suspension(desert) == EXIT_SUCCESS);
    CHECK(driftAndClimb(desert) == EXIT_SUCCESS);
    return EXIT_SUCCESS;
}
