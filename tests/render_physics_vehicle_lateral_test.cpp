#include "physics/physics_world.h"
#include <cmath>
#include <cstdlib>
#include <iostream>

using namespace aowis::physics;
#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Vehicle lateral grip failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; \
} } while (false)

namespace {
double lateralSpeed(const BodyState &state)
{
    return std::abs(state.linearVelocity.x * state.axisX.x +
                    state.linearVelocity.y * state.axisX.y +
                    state.linearVelocity.z * state.axisX.z);
}
}

int main()
{
    World world;
    const auto terrain = world.addTerrainMesh({},
        {{-80,0,-80},{-80,0,80},{80,0,80},{80,0,-80}}, {0,1,2,0,2,3});
    CHECK(terrain != 0);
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
    // Isolate lateral tire grip on real terrain from any engine torque and
    // steering ratio. Recreate a settled, braked vehicle with a known side
    // velocity; the Jolt contact forces must dissipate this lateral motion.
    const auto parkedVehicle = world.addDynamicVehicleBody(shape,initial,1500);
    CHECK(parkedVehicle != 0);
    for (int i=0; i<180; ++i) CHECK(world.advance(dt));
    BodyState slideStart;
    CHECK(world.bodyState(parkedVehicle,slideStart));
    CHECK(world.remove(parkedVehicle));
    slideStart.linearVelocity = {3.0 * slideStart.axisX.x,
                                 3.0 * slideStart.axisX.y,
                                 3.0 * slideStart.axisX.z};
    slideStart.angularVelocity = {};
    const auto slidingVehicle = world.addDynamicVehicleBody(shape,slideStart,1500);
    CHECK(slidingVehicle != 0);
    BodyState sliding;
    for (int i=0; i<24; ++i) CHECK(world.advance(dt));
    CHECK(world.bodyState(slidingVehicle,sliding));
    const double remaining = lateralSpeed(sliding);
    std::cerr << "Sideways skid: 3 m/s initial; after 0.4 s "
              << remaining << " m/s, displacement "
              << std::hypot(sliding.center.x-slideStart.center.x,
                            sliding.center.z-slideStart.center.z) << " m\n";
    // Broad bound rather than demanding an exact Coulomb deceleration:
    // contact force varies as the actual suspension is loaded.
    CHECK(remaining < 1.4);
    for (int i=0; i<90; ++i) CHECK(world.advance(dt));
    CHECK(world.bodyState(slidingVehicle,sliding));
    CHECK(lateralSpeed(sliding) < 0.2);
    CHECK(std::hypot(sliding.linearVelocity.x,sliding.linearVelocity.z) < 0.25);
    CHECK(world.remove(slidingVehicle));

    return EXIT_SUCCESS;
}
