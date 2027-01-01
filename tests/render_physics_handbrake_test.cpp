// Space bar: the handbrake of every vehicle stops it without the throttle
// working against it, holds it on a slope, and lets the buggy swing round.
#include "physics/physics_world.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <optional>

using namespace aowis::physics;

namespace
{
constexpr double Step = 1.0 / 60.0;
constexpr double Degrees = 57.29577951308232;
int failures = 0;

void check(bool condition, const char *vehicle, const char *message, double value)
{
    if (condition)
        return;
    std::fprintf(stderr, "FAIL: %s: %s (%.2f)\n", vehicle, message, value);
    ++failures;
}

VehicleCollisionShape buggyShape()
{
    VehicleCollisionShape shape;
    shape.buggy = true;
    shape.chassisCenter = {0, -.25, 0};
    shape.chassisHalfExtent = {.61, .46, 1.48};
    shape.wheels = {{{{-.915, -.634, -1.2705}, .438, .145}, {{.915, -.634, -1.2705}, .438, .145},
                     {{-.970, -.614, 1.3295}, .458, .164}, {{.970, -.614, 1.3295}, .458, .164}}};
    return shape;
}

VehicleCollisionShape desertBuggyShape()
{
    VehicleCollisionShape shape;
    shape.buggy = true;
    shape.chassisCenter = {0, -0.278, -0.078};
    shape.chassisHalfExtent = {.61, .28, 1.15};
    shape.wheels = {{{{-.90, -0.538, -1.598}, .385, .124}, {{.90, -0.538, -1.598}, .385, .124},
                     {{-.90, -0.498, 1.242}, .425, .159}, {{.90, -0.498, 1.242}, .425, .159}}};
    return shape;
}

VehicleCollisionShape motorbikeShape()
{
    VehicleCollisionShape shape;
    shape.motorcycle = true;
    shape.chassisCenter = {0, .025, .053};
    shape.chassisHalfExtent = {.30, .37, .62};
    shape.wheels[0] = {{0, -.391, -.792}, .363, .09};
    shape.wheels[1] = {{0, -.407, .808}, .347, .125};
    return shape;
}

VehicleCollisionShape sherpShape()
{
    VehicleCollisionShape shape;
    shape.chassisCenter = {0, .45, 0};
    shape.chassisHalfExtent = {.60, .75, 1.50};
    for (std::size_t i = 0; i < 4; ++i)
        shape.wheels[i] = {{i % 2 == 0 ? -.95 : .95, -.30, i < 2 ? -.90 : .90}, .80, .30};
    return shape;
}

struct Drive
{
    World world;
    World::Body body = 0;
    BodyState state;
    VehicleWheelStates wheels;

    Drive(const VehicleCollisionShape &shape, double mass, double slope_degrees = 0.0, std::optional<double> parked_yaw = {})
    {
        constexpr double size = 1500.0;
        const double rise = size * std::tan(slope_degrees / Degrees);
        this->world.addTerrainMesh({}, {{-size, rise, -size}, {-size, -rise, size},
                                        {size, -rise, size}, {size, rise, -size}}, {0, 1, 2, 0, 2, 3});
        BodyState initial;
        initial.center = {0, 1.2, 0};
        if (parked_yaw)
        {
            const double yaw = *parked_yaw / Degrees;
            initial.center.y = 1.2 + 2.0 * std::tan(slope_degrees / Degrees);
            initial.axisX = {std::cos(yaw), 0, -std::sin(yaw)};
            initial.axisZ = {std::sin(yaw), 0, std::cos(yaw)};
        }
        this->body = this->world.addDynamicVehicleBody(shape, initial, mass);
        if (parked_yaw)
            this->world.parkVehicle(this->body);
        run({}, 2.0);
    }
    void run(const VehicleDriverInput &input, double seconds)
    {
        this->world.setVehicleDriveInput(this->body, input);
        for (int i = 0; i < int(seconds / Step + .5); ++i)
            this->world.advance(Step);
        this->world.bodyState(this->body, this->state);
        this->world.vehicleWheelStates(this->body, this->wheels);
    }
    void reach(double speed)
    {
        for (int i = 0; i < 3000 && this->speed() < speed; ++i)
            run({1, 0, true}, Step);
    }
    double speed() const { return std::hypot(this->state.linearVelocity.x, this->state.linearVelocity.z); }
    double upright() const { return this->state.axisY.y; }
    // Heading turned away from straight ahead, degrees.
    double heading() const { return std::atan2(this->state.axisZ.x, this->state.axisZ.z) * Degrees; }
};

void testStops(const char *name, const VehicleCollisionShape &shape, double mass, double speed,
               double longest_seconds)
{
    Drive drive(shape, mass);
    drive.reach(speed);
    check(drive.speed() >= speed, name, "reaches the test speed", drive.speed());
    // The throttle is still held: the handbrake wins.
    double seconds = 0.0;
    while (drive.speed() > .4 && seconds < 30.0)
    {
        drive.run({1, 0, false, true}, Step);
        seconds += Step;
    }
    std::printf("%s: %.0f km/h to a stop in %.1f s with the handbrake\n", name, speed * 3.6, seconds);
    check(seconds < longest_seconds, name, "handbrake stops the vehicle", seconds);
    check(drive.upright() > .95, name, "stays upright", drive.upright());
    // Released, it drives again.
    drive.run({1, 0}, 3.0);
    check(drive.speed() > 2.0, name, "drives on after release", drive.speed());
}

// The narrow motorbike creeps a few centimetres per second on such a slope,
// however hard it brakes.
void testHoldsOnSlope(const char *name, const VehicleCollisionShape &shape, double mass)
{
    Drive drive(shape, mass, 15.0);
    drive.run({1, 0}, 1.0);
    drive.run({0, 0, false, true}, 4.0);
    const Vector before = drive.state.center;
    drive.run({0, 0, false, true}, 4.0);
    const double moved = std::hypot(drive.state.center.x - before.x, drive.state.center.z - before.z);
    check(moved < (shape.motorcycle ? .20 : .05), name, "handbrake holds on a 15 degree slope", moved);
}

// Dropped onto a slope with nobody in it, in any direction.
void testStaysWhereItIsPut(const char *name, const VehicleCollisionShape &shape, double mass)
{
    for (const double slope : {10.0, 20.0, 30.0})
        for (const double yaw : {0.0, 45.0, 90.0, 180.0})
        {
            Drive drive(shape, mass, slope, yaw);
            const Vector before = drive.state.center;
            drive.run({}, 10.0);
            const double moved = std::hypot(drive.state.center.x - before.x, drive.state.center.z - before.z);
            check(moved < (shape.motorcycle ? .40 : .05), name, "stays on a slope", moved);
        }
}

void testParkedWhileRolling(const char *name, const VehicleCollisionShape &shape, double mass, double speed)
{
    Drive drive(shape, mass);
    drive.reach(speed);
    drive.world.parkVehicles();
    for (int i = 0; i < 300; ++i)
        drive.world.advance(Step);
    drive.world.bodyState(drive.body, drive.state);
    check(drive.speed() < .3, name, "a vehicle parked while rolling brakes to a stop", drive.speed());
}

void testBuggySwingsRound(const char *vehicle, const VehicleCollisionShape &shape)
{
    // The same bend at 50 km/h with and without a pull on the handbrake.
    double headings[2] = {};
    for (int pulled = 0; pulled < 2; ++pulled)
    {
        Drive drive(shape, 900);
        drive.reach(13.9);
        drive.run({0, 1, false, false}, .25);
        drive.run({0, 1, false, pulled == 1}, 1.6);
        headings[pulled] = std::abs(drive.heading());
        check(drive.upright() > .9, vehicle, "does not roll over in a handbrake turn", drive.upright());
    }
    std::printf("%s: 1.85 s of full lock turn it %.0f degrees, with the handbrake %.0f\n", vehicle,
                headings[0], headings[1]);
    check(headings[1] > headings[0] + 15.0, vehicle, "the handbrake swings the tail round",
          headings[1] - headings[0]);
}
}

int main()
{
    testStops("buggy", buggyShape(), 900, 13.9, 5.0);
    testStops("desert buggy", desertBuggyShape(), 900, 13.9, 5.0);
    testStops("motorbike", motorbikeShape(), 320, 11.0, 6.0);
    testStops("SHERP", sherpShape(), 1500, 7.0, 3.0);
    testHoldsOnSlope("buggy", buggyShape(), 900);
    testHoldsOnSlope("desert buggy", desertBuggyShape(), 900);
    testHoldsOnSlope("motorbike", motorbikeShape(), 320);
    testHoldsOnSlope("SHERP", sherpShape(), 1500);
    testStaysWhereItIsPut("buggy", buggyShape(), 900);
    testStaysWhereItIsPut("desert buggy", desertBuggyShape(), 900);
    testStaysWhereItIsPut("motorbike", motorbikeShape(), 320);
    testStaysWhereItIsPut("SHERP", sherpShape(), 1500);
    testParkedWhileRolling("buggy", buggyShape(), 900, 16.0);
    testParkedWhileRolling("desert buggy", desertBuggyShape(), 900, 16.0);
    testParkedWhileRolling("motorbike", motorbikeShape(), 320, 14.0);
    testParkedWhileRolling("SHERP", sherpShape(), 1500, 7.0);
    testBuggySwingsRound("buggy", buggyShape());
    testBuggySwingsRound("desert buggy", desertBuggyShape());
    if (failures == 0)
        std::puts("Handbrake physics passed");
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
