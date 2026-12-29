#include "physics/physics_world.h"

#include <cmath>
#include <cstdlib>
#include <iostream>

using namespace aowis::physics;
#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Motorcycle physics failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; } } while (false)

int main()
{
    World world;
    CHECK(world.addBox({0,-.5,0},{80,.5,80},false));
    VehicleCollisionShape bike;
    bike.motorcycle = true;
    bike.chassisCenter = {0,.025,.053};
    bike.chassisHalfExtent = {.30,.37,.62};
    bike.wheels[0] = {{0,-.391,-.792},.363,.09};
    bike.wheels[1] = {{0,-.407,.808},.347,.125};
    bike.characterBoxes = {{{0,.464,-.347},{.45,.09,.13},0}};
    BodyState starting;
    starting.center = {0,1.0,0};
    const auto body = world.addDynamicVehicleBody(bike,starting,320);
    CHECK(body != 0);

    // Keep an ordinary four-wheel vehicle in the same Jolt world. The
    // fixed-step driver must dispatch to the correct controller for each.
    VehicleCollisionShape sherp;
    sherp.chassisCenter = {0,.30,0};
    sherp.chassisHalfExtent = {.6,.75,1.5};
    sherp.wheels = {{{{-.9,-.30,-1.3},.7,.35},{{.9,-.30,-1.3},.7,.35},
                     {{-.9,-.30,1.3},.7,.35},{{.9,-.30,1.3},.7,.35}}};
    BodyState other;
    other.center = {8,1.25,0};
    const auto car = world.addDynamicVehicleBody(sherp,other,1500);
    CHECK(car != 0);
    for (int i=0;i<240;++i) CHECK(world.advance(1.0/60));
    BodyState parked;
    VehicleWheelStates wheels;
    CHECK(world.bodyState(body,parked) && world.vehicleWheelStates(body,wheels));
    CHECK(wheels[0].grounded && wheels[1].grounded);
    CHECK(!wheels[2].grounded && !wheels[3].grounded);
    CHECK(parked.axisY.y>.90 && parked.center.y>.45 && parked.center.y<1.10);
    VehicleDriveState drive;
    CHECK(world.vehicleDriveState(car,drive) && !world.vehicleDriveState(body,drive));

    // Character approaches the side of the solid parked chassis; it must
    // neither pass through the bike nor be moved by an invisible fourth wheel.
    const auto character = world.addCharacter({-2,.03,0});
    CHECK(character);
    CHECK(world.setCharacterVelocity(character,{1.5,0,0}));
    for (int i=0;i<100;++i) CHECK(world.advance(1.0/60));
    CharacterState player;
    CHECK(world.characterState(character,player));
    CHECK(world.bodyState(body,parked));
    CHECK(player.feet.x-parked.center.x<-.30 && player.feet.x>-1.6);
    CHECK(world.removeCharacter(character));

    world.parkVehicles();
    for (int i=0;i<180;++i) CHECK(world.advance(1.0/60));
    CHECK(world.bodyState(body,parked));
    CHECK(world.setVehicleDriveInput(body,{1,0,false}));
    bool spun = false;
    for (int i=0;i<120;++i)
    {
        CHECK(world.advance(1.0/60));
        CHECK(world.vehicleWheelStates(body,wheels));
        spun = spun || std::abs(wheels[1].angularVelocity)>.1;
    }
    BodyState riding;
    CHECK(world.bodyState(body,riding));
    const double forwardDistance = (parked.center.x-riding.center.x)*parked.axisZ.x
        +(parked.center.z-riding.center.z)*parked.axisZ.z;
    CHECK(spun && forwardDistance>.5);
    CHECK(riding.axisY.y>.65);

    // Steering should affect only the front wheel; the rear is driven.
    CHECK(world.setVehicleDriveInput(body,{.3,.4,false}));
    for (int i=0;i<15;++i) CHECK(world.advance(1.0/60));
    CHECK(world.vehicleWheelStates(body,wheels));
    CHECK(std::abs(wheels[0].steerAngle)>.001 && std::abs(wheels[1].steerAngle)<.001);
    CHECK(world.setVehicleDriveInput(body,{-1,0,false}));
    for (int i=0;i<180;++i) CHECK(world.advance(1.0/60));
    world.parkVehicles();
    for (int i=0;i<60;++i) CHECK(world.advance(1.0/60));
    CHECK(world.bodyState(body,riding));
    CHECK(std::hypot(riding.linearVelocity.x,riding.linearVelocity.z)<.7);
    CHECK(world.remove(body) && !world.vehicleWheelStates(body,wheels));
    CHECK(world.vehicleDriveState(car,drive));
    CHECK(world.remove(car));
    return EXIT_SUCCESS;
}
