#include "physics/physics_world.h"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

using aowis::physics::BodyState;
using aowis::physics::Vector;
using aowis::physics::World;
using aowis::physics::VehicleCollisionShape;

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Dynamic vehicle body failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; \
} } while (false)

namespace
{
bool near(Vector a, Vector b, double tolerance = 0.001)
{
    return std::hypot(a.x-b.x,a.y-b.y,a.z-b.z) < tolerance;
}
}

int main()
{
    World world;
    CHECK(world.addBox({0,-0.5,0}, {20,0.5,20}, false) != 0);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    BodyState initial;
    initial.center = {0,5,0};
    initial.axisX = {0,0,1};
    initial.axisZ = {-1,0,0};
    initial.linearVelocity = {1,0,0};
    const Vector extent{0.8,1.0,2.0};
    CHECK(world.addDynamicBox(extent, initial, nan) == 0);
    CHECK(world.addDynamicBox(extent, initial, 0) == 0);
    BodyState invalid = initial;
    invalid.axisZ = {1,0,0}; // reflection
    CHECK(world.addDynamicBox(extent, invalid, 1500) == 0);
    invalid = initial;
    invalid.linearVelocity = {100,0,0};
    CHECK(world.addDynamicBox(extent, invalid, 1500) == 0);
    invalid = initial;
    invalid.axisX = {0,1,1}; // not orthonormal
    CHECK(world.addDynamicBox(extent, invalid, 1500) == 0);

    const auto body = world.addDynamicBox(extent, initial, 1500);
    CHECK(body != 0);
    BodyState state;
    CHECK(world.bodyState(body,state));
    CHECK(near(state.center,initial.center));
    CHECK(near(state.axisX,initial.axisX) && near(state.axisY,initial.axisY) && near(state.axisZ,initial.axisZ));
    CHECK(near(state.linearVelocity,initial.linearVelocity));
    for (int i=0; i<15; ++i) CHECK(world.advance(1.0/60.0));
    CHECK(world.bodyState(body,state));
    CHECK(state.center.y < 4.85 && state.center.y > 3.5 && state.linearVelocity.y < -1.0);
    CHECK(state.center.x > 0.1);
    for (int i=0; i<285; ++i) CHECK(world.advance(1.0/60.0));
    CHECK(world.bodyState(body,state));
    std::cerr << "Settled box centre y=" << state.center.y << '\n';
    CHECK(std::abs(state.center.y - extent.y) < 0.10);
    CHECK(near(state.linearVelocity,{},0.15));
    CHECK(near(state.axisY,{0,1,0},0.1));

    // Recreate from a complete, tilted transform and velocities rather
    // than dropping to yaw-only or moving the body back to its spawn.
    CHECK(world.remove(body));
    CHECK(!world.bodyState(body,state));
    initial.center = {5,5,0};
    initial.axisX = {1,0,0};
    initial.axisY = {0,0,1};
    initial.axisZ = {0,-1,0};
    initial.linearVelocity = {0,0,0.4};
    initial.angularVelocity = {0.4,0,0};
    const auto tilted = world.addDynamicBox(extent,initial,1500);
    CHECK(tilted != 0 && tilted != body);
    CHECK(world.bodyState(tilted,state));
    CHECK(near(state.axisX,initial.axisX) && near(state.axisY,initial.axisY) && near(state.axisZ,initial.axisZ));
    CHECK(near(state.linearVelocity,initial.linearVelocity));
    CHECK(near(state.angularVelocity,initial.angularVelocity));
    for (int i=0; i<10; ++i) CHECK(world.advance(1.0/60.0));
    CHECK(world.bodyState(tilted,state));
    CHECK(!near(state.axisY,initial.axisY,0.01));
    CHECK(state.center.y < initial.center.y);

    CHECK(world.remove(tilted));
    // Same body origin as the original bounds, but its mass distribution
    // is asymmetric vertically. Full-floor contact must happen at the
    // tire bottoms, not the hull, even with a nonzero heading.
    VehicleCollisionShape shape;
    shape.chassisCenter = {0,0.25,0};
    shape.chassisHalfExtent = {0.6,0.75,1.8}; // bottom at -0.5
    shape.wheels = {{{{-0.9,-0.3,-1.3},0.7,0.35},
                     {{ 0.9,-0.3,-1.3},0.7,0.35},
                     {{-0.9,-0.3, 1.3},0.7,0.35},
                     {{ 0.9,-0.3, 1.3},0.7,0.35}}}; // bottom at -1
    initial = {};
    initial.center = {0,2,0};
    initial.axisX = {0,0,1};
    initial.axisZ = {-1,0,0};
    VehicleCollisionShape malformed = shape;
    malformed.wheels[2].radius = nan;
    CHECK(world.addDynamicVehicleBody(malformed,initial,1500) == 0);
    malformed = shape;
    malformed.wheels[0].halfWidth = 0;
    CHECK(world.addDynamicVehicleBody(malformed,initial,1500) == 0);
    malformed = shape;
    malformed.chassisHalfExtent.y = -1;
    CHECK(world.addDynamicVehicleBody(malformed,initial,1500) == 0);
    CHECK(world.addDynamicVehicleBody(shape,initial,nan) == 0);
    const auto compound = world.addDynamicVehicleBody(shape,initial,1500);
    CHECK(compound != 0);
    CHECK(world.bodyState(compound,state));
    CHECK(near(state.center,initial.center));
    CHECK(near(state.axisX,initial.axisX) && near(state.axisY,initial.axisY) && near(state.axisZ,initial.axisZ));
    for (int i=0; i<300; ++i) CHECK(world.advance(1.0/60.0));
    CHECK(world.bodyState(compound,state));
    CHECK(std::abs(state.center.y - 1.0) < 0.12);
    CHECK(near(state.axisY,{0,1,0},0.1));
    CHECK(near(state.linearVelocity,{},0.15));
    CHECK(world.remove(compound));
    CHECK(!world.bodyState(compound,state));

    // An isolated narrow rail fits between the left/right tires. The
    // body falls an extra 0.5 m onto its hull instead of an imaginary box
    // spanning the full vehicle width.
    World railWorld;
    CHECK(railWorld.addBox({0,-0.5,0},{0.35,0.5,5},false) != 0);
    initial = {};
    initial.center = {0,2,0};
    const auto onRail = railWorld.addDynamicVehicleBody(shape,initial,1500);
    CHECK(onRail != 0);
    for (int i=0; i<240; ++i) CHECK(railWorld.advance(1.0/60.0));
    CHECK(railWorld.bodyState(onRail,state));
    CHECK(std::abs(state.center.y - 0.5) < 0.12);
    CHECK(near(state.axisY,{0,1,0},0.1));
    CHECK(railWorld.remove(onRail));

    // Tilt and nonzero angular/linear velocities round-trip with the
    // specified shape origin despite the compound's shifted mass centre.
    initial.center = {4,4,0};
    initial.axisY = {0,0,1};
    initial.axisZ = {0,-1,0};
    initial.linearVelocity = {0,0,0.4};
    initial.angularVelocity = {0.4,0,0};
    const auto moving = world.addDynamicVehicleBody(shape,initial,1500);
    CHECK(moving != 0);
    CHECK(world.bodyState(moving,state));
    CHECK(near(state.center,initial.center));
    CHECK(near(state.axisX,initial.axisX) && near(state.axisY,initial.axisY) && near(state.axisZ,initial.axisZ));
    CHECK(near(state.linearVelocity,initial.linearVelocity));
    CHECK(near(state.angularVelocity,initial.angularVelocity));
    return EXIT_SUCCESS;
}
