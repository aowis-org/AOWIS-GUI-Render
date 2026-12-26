#include "physics/physics_world.h"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

using namespace aowis::physics;
#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Vehicle drive failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; \
} } while (false)

int main()
{
    World world;
    const auto ground = world.addBox({0,-0.5,0},{80,0.5,80},false);
    CHECK(ground != 0);
    VehicleCollisionShape shape;
    shape.chassisCenter = {0,0.25,0};
    shape.chassisHalfExtent = {0.6,0.75,1.8};
    shape.wheels = {{{{-0.9,-0.3,-1.3},0.7,0.35},
                     {{ 0.9,-0.3,-1.3},0.7,0.35},
                     {{-0.9,-0.3, 1.3},0.7,0.35},
                     {{ 0.9,-0.3, 1.3},0.7,0.35}}};
    BodyState initial;
    initial.center = {0,1.3,0};
    constexpr double dt = 1.0/60.0;
    for (const VehicleDriveInput input : {VehicleDriveInput{1,1}, {-1,-1}, {1,-1}, {-1,1}})
    {
        const auto vehicle = world.addDynamicVehicleBody(shape,initial,1500);
        CHECK(vehicle != 0);
        CHECK(!world.setVehicleDriveInput(ground,input));
        CHECK(!world.setVehicleDriveInput(vehicle,{2,0}));
        CHECK(!world.setVehicleDriveInput(vehicle,{0,std::numeric_limits<double>::quiet_NaN()}));
        // Every newly-created vehicle is parked, including old-world restores.
        for (int i=0; i<180; ++i) CHECK(world.advance(dt));
        BodyState before;
        CHECK(world.bodyState(vehicle,before));
        CHECK(std::hypot(before.center.x,before.center.z) < 0.2);
        VehicleWheelStates wheels;
        CHECK(world.vehicleWheelStates(vehicle,wheels));
        for (const auto &wheel : wheels) CHECK(wheel.grounded);

        CHECK(world.setVehicleDriveInput(vehicle,input));
        BodyState after;
        double yaw = 0;
        for (int i=0; i<180; ++i) {
            CHECK(world.advance(dt));
            CHECK(world.bodyState(vehicle,after));
            yaw += after.angularVelocity.y * dt;
        }
        CHECK(world.vehicleWheelStates(vehicle,wheels));
        std::cerr << "Drive (" << input.left << "," << input.right
                  << ") position " << after.center.x << "," << after.center.z
                  << " yaw " << yaw << '\n';
        if (input.left == input.right) {
            CHECK((before.center.z - after.center.z) * input.left > 0.8);
            CHECK(std::abs(after.center.x-before.center.x) < 1.0);
        } else {
            // With X right and Z back, left-forward/right-reverse is a
            // negative Y-axis turn. Integrate yaw to avoid wrap at +/-pi.
            CHECK(-yaw * input.left > 0.25);
            CHECK(std::hypot(after.center.x-before.center.x,after.center.z-before.center.z) < 4.0);
        }
        // Both wheels on each side must be coupled and spin together.
        CHECK(std::abs(wheels[0].angularVelocity-wheels[2].angularVelocity) < 0.25);
        CHECK(std::abs(wheels[1].angularVelocity-wheels[3].angularVelocity) < 0.25);

        world.parkVehicles();
        for (int i=0; i<240; ++i) CHECK(world.advance(dt));
        CHECK(world.bodyState(vehicle,after));
        CHECK(std::hypot(after.linearVelocity.x,after.linearVelocity.z) < 0.25);
        CHECK(std::abs(after.angularVelocity.y) < 0.2);
        CHECK(world.remove(vehicle));
        CHECK(!world.setVehicleDriveInput(vehicle,input));
        CHECK(world.advance(dt));
    }
    // Rebuilding a local physics world preserves the wheel spin phase,
    // but contacts and spring state are recomputed by the new constraint.
    VehicleWheelStates retained{};
    for (std::size_t i=0; i<retained.size(); ++i)
        retained[i].rotationAngle = 0.4 + double(i);
    const auto restored = world.addDynamicVehicleBody(shape,initial,1500,&retained);
    CHECK(restored != 0);
    VehicleWheelStates result;
    CHECK(world.vehicleWheelStates(restored,result));
    for (std::size_t i=0; i<result.size(); ++i)
        CHECK(std::abs(result[i].rotationAngle-retained[i].rotationAngle) < 1e-5);
    CHECK(world.remove(restored));
    return EXIT_SUCCESS;
}
