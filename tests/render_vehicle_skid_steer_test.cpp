#include "physics/vehicle_skid_steer.h"
#include "physics/vehicle_tire_grip.h"
#include <cstdlib>
#include <iostream>
#include <limits>

using namespace aowis::physics;
#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Skid steer input failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; \
} } while (false)

namespace {
constexpr double dt = 1.0/60.0;
// Hold a request for a while with an unchanging chassis motion.
VehicleLevers hold(VehicleDriver &driver, const VehicleDriverInput &input,
                   const VehicleMotion &motion, double seconds)
{
    VehicleLevers levers;
    for (double t = 0.0; t < seconds; t += dt) levers = driver.advance(input, motion, dt);
    return levers;
}
bool near(double a, double b, double tolerance = 1e-6) { return std::abs(a-b) < tolerance; }
}

int main()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(validVehicleDriverInput({1,-1}) && validVehicleDriverInput({}));
    CHECK(!validVehicleDriverInput({nan,0}) && !validVehicleDriverInput({0,nan}));
    CHECK(!validVehicleDriverInput({1.1,0}) && !validVehicleDriverInput({0,-1.1}));

    // The clutch opens completely before the brake starts to bite.
    CHECK(near(vehicleLeverClutch(0),1) && near(vehicleLeverBrake(0),0));
    CHECK(near(vehicleLeverClutch(0.2),0.5) && near(vehicleLeverBrake(0.2),0));
    CHECK(near(vehicleLeverClutch(0.4),0) && near(vehicleLeverBrake(0.4),0));
    CHECK(near(vehicleLeverClutch(1),0) && near(vehicleLeverBrake(1),1));

    // Tight at walking pace, wide at speed, gentler when turning uphill.
    CHECK(vehicleTargetYawRate(0,1.9) == 0);
    CHECK(near(3.0/vehicleTargetYawRate(3,1.9),2.6,0.1));
    CHECK(near(5.0/vehicleTargetYawRate(5,1.9),7.1,0.1));
    CHECK(near(9.0/vehicleTargetYawRate(9,1.9),23.1,0.1));
    CHECK(vehicleTargetYawRate(5,1.9,2.0) < vehicleTargetYawRate(5,1.9));
    CHECK(vehicleTargetYawRate(5,1.9,-2.0) == vehicleTargetYawRate(5,1.9));
    CHECK(vehicleTargetYawRate(5,1.9,50.0) > 0);

    // New vehicles are parked and stay so until there is a real request.
    VehicleDriver driver;
    VehicleMotion motion;
    VehicleLevers levers = hold(driver,{},motion,1);
    CHECK(driver.parked() && levers.leftBrake == 1 && levers.rightBrake == 1 && levers.throttle == 0);
    levers = hold(driver,{1,0},motion,1);
    CHECK(!driver.parked() && !driver.holding());
    CHECK(levers.throttle == 1 && levers.direction == 1);
    CHECK(levers.leftClutch == 1 && levers.rightClutch == 1 && levers.leftBrake == 0 && levers.rightBrake == 0);
    // Releasing the pedal at speed is not an emergency stop.
    motion.forwardMps = motion.drivelineMps = 6;
    hold(driver,{1,0},motion,1);
    levers = driver.advance({},motion,dt);
    levers = driver.advance({},motion,dt);
    CHECK(levers.leftBrake < 0.1 && levers.rightBrake < 0.1 && !driver.holding());
    // Stopped: brakes on, may sleep. Any key releases them again.
    motion.forwardMps = motion.drivelineMps = 0;
    levers = hold(driver,{},motion,0.1);
    CHECK(driver.holding() && levers.leftBrake == 1 && levers.rightBrake == 1 && levers.throttle == 0);
    driver.advance({1,0},motion,dt);
    CHECK(!driver.holding());
    // Opposite direction: brake first, change gear only when slow.
    motion.forwardMps = motion.drivelineMps = 5;
    levers = hold(driver,{-1,0},motion,0.5);
    CHECK(levers.throttle == 0 && levers.leftBrake > 0.5 && levers.rightBrake > 0.5);
    motion.forwardMps = motion.drivelineMps = 0.2;
    levers = hold(driver,{-1,0},motion,1);
    CHECK(levers.throttle > 0.9 && levers.direction == -1 && levers.leftBrake == 0);
    // Park wins immediately.
    driver.park();
    levers = driver.advance({},motion,dt);
    CHECK(driver.parked() && levers.leftBrake == 1 && levers.throttle == 0);

    // Steering alone at standstill locks the inside and drives the outside.
    motion = {};
    driver.park();
    levers = hold(driver,{0,1},motion,1);
    CHECK(levers.rightClutch == 0 && levers.rightBrake == 1);
    CHECK(levers.leftClutch == 1 && levers.leftBrake == 0 && levers.throttle > 0.9 && levers.direction == 1);
    // Changing over starts the other lever from its released position.
    for (int i=0; i<60; ++i) {
        const VehicleLevers next = driver.advance({0,-1},motion,dt);
        CHECK(next.leftClutch == 1 || next.rightClutch == 1);
        CHECK(std::abs(next.leftBrake-levers.leftBrake) < 1 && next.leftBrake*next.rightBrake == 0);
        levers = next;
    }
    CHECK(levers.leftClutch == 0 && levers.leftBrake == 1 && levers.rightClutch == 1 && levers.rightBrake == 0);

    // Whatever is pressed, controls stay in range, both sides share one gear,
    // and mirrored requests give exactly mirrored levers.
    for (double forward : {-1.0,-0.5,0.0,0.5,1.0})
        for (double turn : {0.25,0.5,1.0})
            for (double speed : {-5.0,-1.0,0.0,1.0,5.0,9.0}) {
                VehicleDriver one, two;
                VehicleMotion right, left;
                right.forwardMps = left.forwardMps = right.drivelineMps = left.drivelineMps = speed;
                right.yawRightRadPerSec = 0.3;
                left.yawRightRadPerSec = -0.3;
                right.sideGravityMps2 = -1.0;
                left.sideGravityMps2 = 1.0;
                for (int i=0; i<90; ++i) {
                    const VehicleLevers a = one.advance({forward,turn},right,dt);
                    const VehicleLevers b = two.advance({forward,-turn},left,dt);
                    for (float value : {a.throttle,a.leftClutch,a.rightClutch,a.leftBrake,a.rightBrake})
                        CHECK(value >= 0 && value <= 1);
                    CHECK(std::abs(a.direction) == 1 && a.leftClutch == 1);
                    CHECK(a.leftClutch == b.rightClutch && a.rightClutch == b.leftClutch);
                    CHECK(a.leftBrake == b.rightBrake && a.rightBrake == b.leftBrake);
                    CHECK(a.throttle == b.throttle && a.direction == b.direction);
                }
            }

    // One grip budget per tire: demand inside the ellipse is untouched, more
    // is scaled onto it, and wheelspin takes away side grip.
    TireImpulse tire = vehicleLimitTireImpulse({30,40},100,80);
    CHECK(near(tire.longitudinal,30) && near(tire.lateral,40));
    tire = vehicleLimitTireImpulse({1000,0},100,80);
    CHECK(near(tire.longitudinal,100,1e-3) && tire.lateral == 0);
    const float alone = vehicleLimitTireImpulse({0,500},100,80).lateral;
    const float spinning = vehicleLimitTireImpulse({500,500},100,80).lateral;
    CHECK(near(alone,80,1e-3) && near(spinning,0.78f*alone,0.1));
    tire = vehicleLimitTireImpulse({-500,-500},100,80);
    CHECK(tire.longitudinal < 0 && near(tire.lateral,-spinning,1e-3));
    tire = vehicleLimitTireImpulse({10,10},0,0);
    CHECK(tire.longitudinal == 0 && tire.lateral == 0);
    CHECK(near(vehicleCombinedGrip(0.8f,0.2f),0.4f,1e-6));
    CHECK(vehicleCombinedGrip(0.8f,0) == 0 && vehicleCombinedGrip(0.8f,-1) == 0);
    std::cout << "Virtual driver, steering levers and tire grip passed\n";
    return EXIT_SUCCESS;
}
