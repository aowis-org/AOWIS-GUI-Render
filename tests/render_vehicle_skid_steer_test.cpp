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
    CHECK(half && std::abs(half->throttle - 0.4125f) < 1e-6f &&
        half->leftRatio == 1 && half->rightRatio == 0.8f);
    const auto weakSide = vehicleTrackedDrive({1,0});
    CHECK(weakSide && weakSide->throttle == 0.65f &&
        weakSide->leftRatio == 1 && weakSide->rightRatio == 0.6f);
    const auto reverseTurn = vehicleTrackedDrive({-1,0});
    CHECK(reverseTurn && reverseTurn->throttle == -0.65f &&
        reverseTurn->leftRatio == 1 && reverseTurn->rightRatio == 0.6f);
    const auto mirroredTurn = vehicleTrackedDrive({0,1});
    CHECK(mirroredTurn && mirroredTurn->throttle == weakSide->throttle &&
        mirroredTurn->leftRatio == weakSide->rightRatio && mirroredTurn->rightRatio == 1);
    // Straight input must immediately restore both equal ratios and full
    // requested throttle, without retained steering state or a speed loop.
    const auto released = vehicleTrackedDrive({1,1});
    CHECK(released && released->throttle == 1 &&
        released->leftRatio == 1 && released->rightRatio == 1);
    CHECK(!vehicleTrackedDrive({1,-0.0001}));
    // Exhaustively check representative command combinations including
    // reverse and turning: the ratios may never be zero or out of bounds.
    for (int l = -20; l <= 20; ++l)
        for (int r = -20; r <= 20; ++r)
        {
            const auto v = vehicleTrackedDrive({l/20.0,r/20.0});
            if (l*r < 0) { CHECK(!v); continue; }
            CHECK(v);
            CHECK(v->leftRatio >= 0.6f && v->leftRatio <= 1);
            CHECK(v->rightRatio >= 0.6f && v->rightRatio <= 1);
            CHECK(std::max(v->leftRatio, v->rightRatio) == 1.0f);
            CHECK(std::abs(v->leftRatio - v->rightRatio) <= 0.4f + 1e-6f);
            CHECK(std::abs(v->throttle) <= std::max(std::abs(l),std::abs(r))/20.0 + 1e-6);
            if (l == r)
                CHECK(v->leftRatio == v->rightRatio);
            const auto symmetric = vehicleTrackedDrive({r/20.0,l/20.0});
            CHECK(symmetric && symmetric->leftRatio == v->rightRatio &&
                symmetric->rightRatio == v->leftRatio && symmetric->throttle == v->throttle);
        }
    // Grip has two distinct functions: steering-induced axle scrub and
    // resistance to chassis translation. A pure pivot at rest must not
    // receive the same high lateral coefficient as a straight-line skid.
    const auto near = [](float a, float b) { return std::abs(a-b) < 1e-6f; };
    CHECK(near(vehicleLateralGrip(1.0,1.0,0.0),VehicleSideGrip));
    CHECK(near(vehicleLateralGrip(1.0,1.0,3.0),VehicleSideGrip));
    CHECK(near(vehicleLateralGrip(1.0,0.6,0.0),VehicleScrubGrip));
    CHECK(near(vehicleLateralGrip(0.6,1.0,0.0),VehicleScrubGrip));
    CHECK(near(vehicleLateralGrip(1.0,0.6,0.5),VehicleScrubGrip));
    CHECK(near(vehicleLateralGrip(1.0,0.6,1.8),VehicleSideGrip));
    CHECK(near(vehicleLateralGrip(1.0,0.6,-3.0),VehicleSideGrip));
    const float mid = vehicleLateralGrip(1.0,0.6,1.1);
    CHECK(mid > VehicleScrubGrip && mid < VehicleSideGrip);
    CHECK(near(vehicleLateralGrip(1.0,0.6,nan),VehicleScrubGrip));
    float previous = VehicleScrubGrip;
    for (int i=0; i<=300; ++i) {
        const double speed = i/100.0;
        const float grip = vehicleLateralGrip(1.0,0.6,speed);
        CHECK(grip >= previous && grip >= VehicleScrubGrip && grip <= VehicleSideGrip);
        CHECK(near(grip,vehicleLateralGrip(0.6,1.0,-speed)));
        previous = grip;
    }
    const float surface = 0.2f;
    CHECK(near(vehicleCombinedGrip(VehicleLongitudinalGrip,surface),std::sqrt(2.0f*surface)));
    CHECK(near(vehicleCombinedGrip(VehicleSideGrip,surface) /
        vehicleCombinedGrip(VehicleScrubGrip,surface),1.5f));
    CHECK(vehicleCombinedGrip(VehicleSideGrip,0.0f)==0.0f);
    CHECK(vehicleCombinedGrip(VehicleSideGrip,-1.0f)==0.0f);
    std::cout << "Conservative skid-steer mapping, symmetry, bounds and tire grip response passed\n";
    return EXIT_SUCCESS;
}
