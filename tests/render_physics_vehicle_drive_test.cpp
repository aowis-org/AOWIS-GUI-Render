#include "physics/physics_world.h"
#include "physics/vehicle_tire_grip.h"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string_view>

using namespace aowis::physics;
#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Vehicle drive failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; \
} } while (false)

namespace {
double lateralSpeed(const BodyState &state)
{
    // Chassis-local sideways COM speed, not the yaw rate or longitudinal
    // wheel speed. A vehicle can stop rotating yet still slide sideways.
    return std::abs(state.linearVelocity.x * state.axisX.x +
                    state.linearVelocity.y * state.axisX.y +
                    state.linearVelocity.z * state.axisX.z);
}
}

int main(int argc, char **argv)
{
    const bool compact = argc == 2 && std::string_view(argv[1]) == "--compact";
    CHECK(argc == 1 || compact);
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
    // Keep the original long-wheelbase stress fixture. Run the same
    // assertions separately with the compact proportions of the SHERP's
    // axle centres, so one failure cannot hide the other result.
    if (compact) {
        for (std::size_t i=0; i<shape.wheels.size(); ++i) {
            shape.wheels[i].center.x = i%2 == 0 ? -0.95 : 0.95;
            shape.wheels[i].center.z = i<2 ? -0.90 : 0.90;
            shape.wheels[i].radius = 0.8;
        }
    }
    const double track = std::abs(shape.wheels[1].center.x-shape.wheels[0].center.x);
    const double wheelbase = std::abs(shape.wheels[2].center.z-shape.wheels[0].center.z);
    std::cerr << (compact ? "Compact" : "Long-wheelbase") << " test rig: track "
              << track << " m, wheelbase " << wheelbase << " m, steering scrub "
              << vehicleScrubGripForGeometry(track,wheelbase) << '\n';

    BodyState initial;
    initial.center = {0,1.3,0};
    constexpr double dt = 1.0/60.0;
    for (const VehicleDriveInput input : {VehicleDriveInput{1,1}, {-1,-1}, {1,0}, {0,1}})
    {
        const auto vehicle = world.addDynamicVehicleBody(shape,initial,1500);
        CHECK(vehicle != 0);
        CHECK(!world.setVehicleDriveInput(ground,input));
        CHECK(!world.setVehicleDriveInput(vehicle,{2,0}));
        CHECK(!world.setVehicleDriveInput(vehicle,{1,-1}));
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
        VehicleDriveState drive;
        CHECK(world.vehicleDriveState(vehicle,drive));
        CHECK(sameVehicleDrive(drive.requested,*vehicleTrackedDrive(input)));
        CHECK(sameVehicleDrive(drive.applied,drive.requested));
        BodyState after;
        double yaw = 0;
        double peakYaw = 0;
        for (int i=0; i<180; ++i) {
            CHECK(world.advance(dt));
            CHECK(world.bodyState(vehicle,after));
            yaw += after.angularVelocity.y * dt;
            peakYaw = std::max(peakYaw, std::abs(after.angularVelocity.y));
        }
        CHECK(world.vehicleWheelStates(vehicle,wheels));
        std::cerr << "Drive (" << input.left << "," << input.right
                  << ") position " << after.center.x << "," << after.center.z
                  << " yaw " << yaw << " peak yaw rate " << peakYaw << " rad/s\n";
        if (input.left == input.right) {
            CHECK((before.center.z - after.center.z) * input.left > 0.8);
            CHECK(std::abs(after.center.x-before.center.x) < 1.0);
        } else {
            // The slower inside side produces a turn without counter-drive.
            CHECK(-yaw * (input.left-input.right) > 0.15);
            // An unrestricted spin used to pass the turn-direction check.
            // A gentle keyboard turn on a flat floor should not complete
            // a pirouette within three seconds or reach extreme yaw rates.
            CHECK(std::abs(yaw) < 6.28318530718);
            CHECK(peakYaw < 2.5);
            // Releasing the steering key while continuing to drive must
            // remove the differential immediately and settle existing yaw.
            CHECK(world.setVehicleDriveInput(vehicle,{1,1}));
            double releaseYaw = 0;
            float peakRecoveryBrake = 0;
            float minimumRecoveryThrottle = 1;
            for (int i=0; i<120; ++i) {
                CHECK(world.advance(dt));
                CHECK(world.bodyState(vehicle,after));
                CHECK(world.vehicleDriveState(vehicle,drive));
                CHECK(drive.requested.throttle == 1 && drive.requested.brake == 0);
                CHECK(drive.applied.leftRatio == 1 && drive.applied.rightRatio == 1);
                CHECK(drive.applied.brake == 0 || drive.applied.throttle == 0);
                peakRecoveryBrake = std::max(peakRecoveryBrake,drive.applied.brake);
                minimumRecoveryThrottle = std::min(minimumRecoveryThrottle,drive.applied.throttle);
                releaseYaw += std::abs(after.angularVelocity.y) * dt;
            }
            std::cerr << "Steering release yaw travel " << releaseYaw
                      << " final yaw rate " << after.angularVelocity.y
                      << " rad/s; peak recovery brake " << peakRecoveryBrake
                      << ", minimum throttle " << minimumRecoveryThrottle
                      << ", final throttle " << drive.applied.throttle
                      << ", final brake " << drive.applied.brake << '\n';
            CHECK(releaseYaw < 1.5);
            CHECK(std::abs(after.angularVelocity.y) < 0.3);
            CHECK(world.vehicleWheelStates(vehicle,wheels));
        }
        // Both wheels on each side must be coupled and spin together.
        CHECK(std::abs(wheels[0].angularVelocity-wheels[2].angularVelocity) < 0.25);
        CHECK(std::abs(wheels[1].angularVelocity-wheels[3].angularVelocity) < 0.25);

        world.parkVehicles();
        CHECK(world.vehicleDriveState(vehicle,drive));
        CHECK(drive.requested.brake == 1 && drive.applied.brake == 1);
        CHECK(drive.applied.throttle == 0);
        for (int i=0; i<240; ++i) CHECK(world.advance(dt));
        CHECK(world.bodyState(vehicle,after));
        CHECK(std::hypot(after.linearVelocity.x,after.linearVelocity.z) < 0.25);
        CHECK(std::abs(after.angularVelocity.y) < 0.2);
        CHECK(world.remove(vehicle));
        CHECK(!world.vehicleDriveState(vehicle,drive));
        CHECK(!world.setVehicleDriveInput(vehicle,input));
        CHECK(world.advance(dt));
    }
    // Actual terrain rather than a box: accelerate straight, tap a
    // steering key and release it while still driving forward. This is
    // the case most likely to reveal runaway yaw after an input change.
    CHECK(world.remove(ground));
    const auto terrain = world.addTerrainMesh({},
        {{-80,0,-80},{-80,0,80},{80,0,80},{80,0,-80}}, {0,1,2,0,2,3});
    CHECK(terrain != 0);
    const auto movingVehicle = world.addDynamicVehicleBody(shape,initial,1500);
    CHECK(movingVehicle != 0);
    for (int i=0; i<180; ++i) CHECK(world.advance(dt));
    CHECK(world.setVehicleDriveInput(movingVehicle,{1,1}));
    for (int i=0; i<240; ++i) CHECK(world.advance(dt));
    BodyState moving;
    CHECK(world.bodyState(movingVehicle,moving));
    const double speedBefore = std::hypot(moving.linearVelocity.x,moving.linearVelocity.z);
    CHECK(speedBefore > 0.8);
    CHECK(world.setVehicleDriveInput(movingVehicle,{1,0}));
    double tapYaw = 0;
    double tapPeak = 0;
    double peakLateralSpeed = 0;
    for (int i=0; i<24; ++i) {
        CHECK(world.advance(dt));
        CHECK(world.bodyState(movingVehicle,moving));
        tapYaw += moving.angularVelocity.y * dt;
        tapPeak = std::max(tapPeak,std::abs(moving.angularVelocity.y));
        peakLateralSpeed = std::max(peakLateralSpeed,lateralSpeed(moving));
    }
    CHECK(world.setVehicleDriveInput(movingVehicle,{1,1}));
    double releaseTravel = 0;
    for (int i=0; i<120; ++i) {
        CHECK(world.advance(dt));
        CHECK(world.bodyState(movingVehicle,moving));
        releaseTravel += std::abs(moving.angularVelocity.y) * dt;
        peakLateralSpeed = std::max(peakLateralSpeed,lateralSpeed(moving));
    }
    std::cerr << "Terrain steering tap at " << speedBefore << " m/s; yaw "
              << tapYaw << " peak " << tapPeak << " release travel "
              << releaseTravel << " final yaw rate " << moving.angularVelocity.y
              << " peak lateral speed " << peakLateralSpeed
              << " final lateral speed " << lateralSpeed(moving) << " m/s\n";
    CHECK(tapPeak < 2.5);
    CHECK(std::abs(tapYaw) + releaseTravel < 1.8);
    CHECK(std::abs(moving.angularVelocity.y) < 0.3);
    CHECK(lateralSpeed(moving) < 0.5);
    CHECK(world.remove(movingVehicle));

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
