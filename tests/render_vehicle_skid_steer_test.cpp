#include "physics/vehicle_skid_steer.h"
#include <cstdlib>
#include <iostream>
#include <limits>

using namespace aowis::physics;
#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Skid steer input failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; \
} } while (false)

int main()
{
    const auto straight = vehicleDriveFromAxes(1,0);
    CHECK(straight && straight->left == 1 && straight->right == 1);
    const auto reverse = vehicleDriveFromAxes(-1,0);
    CHECK(reverse && reverse->left == -1 && reverse->right == -1);
    const auto right = vehicleDriveFromAxes(0,1);
    CHECK(right && right->left == 0 && right->right == 0);
    const auto left = vehicleDriveFromAxes(0,-1);
    CHECK(left && left->left == 0 && left->right == 0);
    const auto diagonal = vehicleDriveFromAxes(1,1);
    CHECK(diagonal && diagonal->left == 1 && diagonal->right == 0);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(!vehicleDriveFromAxes(nan,0));
    CHECK(!vehicleDriveFromAxes(0,1.1));
    CHECK(!vehicleTrackedDrive({nan,0}));
    CHECK(!vehicleTrackedDrive({0,-1.1}));
    const auto parked = vehicleTrackedDrive({});
    CHECK(parked && parked->throttle == 0 && parked->brake == 1);
    CHECK(vehicleTrackedDrive({0.005,0.005})->brake == 1);
    const auto forwardControl = vehicleTrackedDrive(*straight);
    CHECK(forwardControl && forwardControl->throttle == 1 && forwardControl->leftRatio == 1 && forwardControl->rightRatio == 1);
    const auto reverseControl = vehicleTrackedDrive(*reverse);
    CHECK(reverseControl && reverseControl->throttle == -1 && reverseControl->leftRatio == 1 && reverseControl->rightRatio == 1);
    const auto pivot = vehicleTrackedDrive(*right);
    CHECK(pivot && pivot->throttle == 0 && pivot->brake == 1);
    const auto oppositePivot = vehicleTrackedDrive(*left);
    CHECK(oppositePivot && oppositePivot->brake == 1);
    const auto half = vehicleTrackedDrive({0.5,0.25});
    CHECK(half && half->throttle == 0.5f && half->leftRatio == 1 && half->rightRatio == 0.5f);
    const auto weakSide = vehicleTrackedDrive({1,0});
    CHECK(weakSide && weakSide->leftRatio == 1 && weakSide->rightRatio == 0.1f);
    CHECK(!vehicleTrackedDrive({1,-0.0001}));
    // Exhaustively check representative command combinations including
    // reverse and turning: the ratios may never be zero or out of bounds.
    for (int l = -20; l <= 20; ++l)
        for (int r = -20; r <= 20; ++r)
        {
            const auto v = vehicleTrackedDrive({l/20.0,r/20.0});
            if (l*r < 0) { CHECK(!v); continue; }
            CHECK(v);
            CHECK(std::abs(v->leftRatio) >= 0.1f && std::abs(v->leftRatio) <= 1);
            CHECK(std::abs(v->rightRatio) >= 0.1f && std::abs(v->rightRatio) <= 1);
            CHECK(std::abs(v->throttle) <= 1);
        }
    // Ground grip is explicit, anisotropic and stronger than before.
    CHECK(VehicleGrip::TerrainFriction > 0.2f);
    CHECK(VehicleGrip::LongitudinalFriction > VehicleGrip::LateralFriction);
    CHECK(VehicleGrip::LateralFriction > 0.8f);

    constexpr double width = 1.8;
    constexpr double dt = 1.0/60.0;
    CHECK(vehicleSteeringSplitLimit(0, width) == 0.9);
    CHECK(vehicleSteeringSplitLimit(1, width) == 0.9);
    double previousLimit = 0.9;
    for (double speed = 0.0; speed <= 15.0; speed += 0.1) {
        const double limit = vehicleSteeringSplitLimit(speed,width);
        CHECK(limit > 0.0 && limit <= previousLimit + 1e-12);
        CHECK(limit == vehicleSteeringSplitLimit(-speed,width));
        const double lateralAcceleration = 2.0 * speed * speed * limit / (width * (2.0 - limit));
        CHECK(lateralAcceleration <= 3.2 + 1e-10);
        previousLimit = limit;
    }
    CHECK(vehicleSteeringSplitLimit(5,width) < 0.25);
    CHECK(vehicleSteeringSplitLimit(nan,width) == 0.0);
    CHECK(vehicleSteeringSplitLimit(2,0) == 0.0);

    const VehicleTrackedDrive requestedRight = *vehicleTrackedDrive({1,0});
    const VehicleTrackedDrive requestedLeft = *vehicleTrackedDrive({0,1});
    VehicleSteeringResponse steering;
    VehicleSteeringResponse mirror;
    VehicleTrackedDrive applied = steering.advance(requestedRight,0,width,dt);
    CHECK(applied.throttle == 1 && applied.brake == 0);
    CHECK(applied.leftRatio == 1 && applied.rightRatio > 0.90f && applied.rightRatio < 1);
    const VehicleTrackedDrive firstLeft = mirror.advance(requestedLeft,0,width,dt);
    CHECK(firstLeft.leftRatio == applied.rightRatio && firstLeft.rightRatio == 1);
    // Holding the lever at crawl reaches the fully disengaged side.
    for (int i=0; i<20; ++i) {
        applied = steering.advance(requestedRight,0,width,dt);
        const VehicleTrackedDrive opposite = mirror.advance(requestedLeft,0,width,dt);
        CHECK(opposite.leftRatio == applied.rightRatio);
    }
    CHECK(std::abs(applied.rightRatio - 0.1f) < 1e-6f);
    // Faster motion immediately constrains a previously tight turn.
    applied = steering.advance(requestedRight,5,width,dt);
    CHECK(applied.leftRatio == 1 && applied.rightRatio > 0.75f);
    CHECK(1.0 - applied.rightRatio <= vehicleSteeringSplitLimit(5,width) + 1e-6);
    // Releasing steering rapidly restores a straight drive.
    for (int i=0; i<9; ++i)
        applied = steering.advance(*forwardControl,0,width,dt);
    CHECK(sameVehicleDrive(applied,*forwardControl));
    // Full opposite steering passes through straight without counter-drive.
    for (int i=0; i<20; ++i)
        applied = steering.advance(requestedRight,0,width,dt);
    for (int i=0; i<24; ++i) {
        applied = steering.advance(requestedLeft,0,width,dt);
        CHECK(applied.leftRatio >= 0.1f && applied.rightRatio >= 0.1f);
        CHECK(std::max(applied.leftRatio, applied.rightRatio) == 1.0f);
    }
    CHECK(applied.leftRatio < 0.5f && applied.rightRatio == 1);
    // A park request must bypass the ramp and discard the previous split.
    CHECK(sameVehicleDrive(steering.advance(*parked,5,width,0),*parked));
    applied = steering.advance(requestedRight,0,width,dt);
    CHECK(applied.rightRatio > 0.90f);
    // Changing transmission direction resets an old clutch transition.
    const VehicleTrackedDrive reverseRight = *vehicleTrackedDrive({-1,0});
    applied = steering.advance(reverseRight,0,width,dt);
    CHECK(applied.throttle == -1 && applied.leftRatio == 1 && applied.rightRatio > 0.90f);
    std::cout << "Skid steer input, grip, speed limits and clutch response passed\n";
    return EXIT_SUCCESS;
}
