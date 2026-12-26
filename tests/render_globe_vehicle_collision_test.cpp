#include "map/render/map_globe_vehicle_collision.h"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numbers>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Vehicle collision geometry failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; \
} } while (false)

namespace
{
bool near(double a, double b) { return std::abs(a - b) < 1e-7; }
bool near(aowis::physics::Vector a, aowis::physics::Vector b)
{
    return near(a.x,b.x) && near(a.y,b.y) && near(a.z,b.z);
}
}

int main()
{
    using Vector = aowis::physics::Vector;
    const Vector origin{6378137.0, 0.0, 0.0};
    const auto frame = MapGlobePhysicsFrame::fromEcefOrigin(origin, 0, 0);
    CHECK(frame);
    // An asymmetric asset origin must not be treated as its box centre.
    const MapGlobeVehicleBounds bounds{{-1,0,-2},{2,2.4,4}};
    const auto north = mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, 0, bounds);
    CHECK(north);
    CHECK(near(north->center, {0.5,1.2,-1.0}));
    CHECK(near(north->half_extent, {1.5,1.2,3.0}));
    CHECK(near(north->yaw_rad, 0));

    const auto east = mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, 90, bounds);
    CHECK(east);
    CHECK(near(east->center, {1.0,1.2,0.5}));
    CHECK(near(east->half_extent, north->half_extent));
    CHECK(near(east->yaw_rad, -std::numbers::pi / 2));
    const auto west = mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, -90, bounds);
    CHECK(west && near(west->center, {-1.0,1.2,-0.5}));
    CHECK(near(west->yaw_rad, std::numbers::pi / 2));
    const auto south = mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, 180, bounds);
    CHECK(south && near(south->center, {-0.5,1.2,1.0}));
    CHECK(near(std::cos(south->yaw_rad), -1.0));

    // Rebuilding a physics frame changes local coordinates but not the
    // asset's absolute box center. This matters when walking kilometres.
    const auto rebased_frame = MapGlobePhysicsFrame::fromEcefOrigin(
        frame->toEcef({1500,5,-100}), 0.013, 0.001);
    CHECK(rebased_frame);
    const auto rebased = mapGlobeVehicleCollisionBox(*rebased_frame, origin, 0, 0, 90, bounds);
    CHECK(rebased);
    CHECK(near(rebased_frame->toEcef(rebased->center), frame->toEcef(east->center)));

    // The model's original origin must stay fixed when the centred box
    // is first created, including at a nonzero heading.
    const auto initial = mapGlobeVehicleInitialBodyState(*east);
    CHECK(near(mapGlobeVehicleModelOrigin(initial,bounds), {0,0,0}));
    // A tilted body must export all three axes and both velocities through
    // an ECEF round trip, including after changing its local physics frame.
    aowis::physics::BodyState tilted;
    tilted.center = {5,4,-3};
    tilted.axisX = {1,0,0};
    tilted.axisY = {0,0,1};
    tilted.axisZ = {0,-1,0};
    tilted.linearVelocity = {3,-2,1};
    tilted.angularVelocity = {0.5,0.1,-0.2};
    const auto absolute = mapGlobeVehicleBodyToEcef(*frame,tilted);
    const auto migrated = mapGlobeVehicleBodyToLocal(*rebased_frame,absolute);
    const auto restored = mapGlobeVehicleBodyToEcef(*rebased_frame,migrated);
    CHECK(near(restored.center,absolute.center));
    CHECK(near(restored.axisX,absolute.axisX) && near(restored.axisY,absolute.axisY)
          && near(restored.axisZ,absolute.axisZ));
    CHECK(near(restored.linearVelocity,absolute.linearVelocity));
    CHECK(near(restored.angularVelocity,absolute.angularVelocity));
    const auto local_model_origin = mapGlobeVehicleModelOrigin(tilted,bounds);
    CHECK(near(local_model_origin,{4.5,3,-4.2}));
    CHECK(near(mapGlobeVehicleModelOrigin(absolute,bounds),frame->toEcef(local_model_origin)));
    CHECK(near(mapGlobeVehicleModelOrigin(absolute,bounds),mapGlobeVehicleModelOrigin(restored,bounds)));

    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(!mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, nan, bounds));
    CHECK(!mapGlobeVehicleCollisionBox(*frame, origin, 0, 91, 0, bounds));
    CHECK(!mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, 0, {{0,0,0},{1,0,1}}));
    CHECK(!mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, 0, {{1,1,1},{0,0,0}}));
    CHECK(!mapGlobeVehicleCollisionBox(*frame, origin, 0, 0, 0, {{0,0,nan},{1,1,1}}));
    return EXIT_SUCCESS;
}
