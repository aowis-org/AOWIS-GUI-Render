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
    // Geometry-aware scrub: the 2.6m wheelbase / 1.8m track test
    // rig needs less lateral resistance than the compact SHERP.
    const auto near = [](float a, float b) { return std::abs(a-b) < 1e-6f; };
    const float compact = vehicleScrubGripForGeometry(1.9,1.8);
    const float longRig = vehicleScrubGripForGeometry(1.8,2.6);
    CHECK(near(compact,VehicleScrubGrip));
    CHECK(near(longRig,static_cast<float>(2.0 * std::pow(0.60*1.8/2.6,2))));
    CHECK(longRig < compact && longRig >= VehicleMinScrubGrip);
    CHECK(near(vehicleScrubGripForGeometry(3.6,5.2),longRig)); // same proportions
    CHECK(near(vehicleScrubGripForGeometry(0.001,2.6),VehicleScrubGrip));
    CHECK(near(vehicleScrubGripForGeometry(nan,2.6),VehicleScrubGrip));
    CHECK(near(vehicleScrubGripForGeometry(0.5,20),VehicleMinScrubGrip));
    // The torque-balance approximation actually reduces the scrub moment
    // perceived by the long wheelbase without changing straight grip.
    const double scrubMomentRatio = std::sqrt(longRig/VehicleLongitudinalGrip)*2.6/1.8;
    CHECK(std::abs(scrubMomentRatio-0.60)<1e-6);
    for (float scrub : {compact,longRig}) {
        CHECK(near(vehicleLateralGrip(1.0,1.0,0.0,0.0,scrub),VehicleSideGrip));
        CHECK(near(vehicleLateralGrip(1.0,1.0,3.0,0.0,scrub),VehicleSideGrip));
        CHECK(near(vehicleLateralGrip(1.0,0.6,0.0,0.0,scrub),scrub));
        CHECK(near(vehicleLateralGrip(0.6,1.0,0.0,0.0,scrub),scrub));
        CHECK(near(vehicleLateralGrip(1.0,0.6,0.5,0.9,scrub),scrub));
        CHECK(near(vehicleLateralGrip(1.0,0.6,1.8,0.0,scrub),VehicleSideGrip));
        CHECK(near(vehicleLateralGrip(1.0,0.6,-3.0,0.0,scrub),VehicleSideGrip));
        CHECK(near(vehicleLateralGrip(1.0,0.6,0.0,1.7,scrub),VehicleSideGrip));
        CHECK(near(vehicleLateralGrip(1.0,0.6,0.0,-2.0,scrub),VehicleSideGrip));
        CHECK(near(vehicleLateralGrip(1.0,0.6,nan,0.0,scrub),VehicleSideGrip));
        const float mid = vehicleLateralGrip(1.0,0.6,1.1,0.0,scrub);
        const float yawMid = vehicleLateralGrip(1.0,0.6,0.0,1.3,scrub);
        CHECK(mid > scrub && mid < VehicleSideGrip);
        CHECK(yawMid > scrub && yawMid < VehicleSideGrip);
        float previousSlide = scrub, previousYaw = scrub;
        for (int i=0; i<=300; ++i) {
            const double speed = i/100.0;
            const float slideGrip = vehicleLateralGrip(1.0,0.6,speed,0.0,scrub);
            const float yawGrip = vehicleLateralGrip(1.0,0.6,0.0,speed,scrub);
            CHECK(slideGrip >= previousSlide && slideGrip <= VehicleSideGrip);
            CHECK(yawGrip >= previousYaw && yawGrip <= VehicleSideGrip);
            CHECK(near(slideGrip,vehicleLateralGrip(0.6,1.0,-speed,0.0,scrub)));
            CHECK(near(yawGrip,vehicleLateralGrip(0.6,1.0,0.0,-speed,scrub)));
            previousSlide = slideGrip;
            previousYaw = yawGrip;
        }
    }
    const float surface = 0.2f;
    CHECK(near(vehicleCombinedGrip(VehicleLongitudinalGrip,surface),std::sqrt(2.0f*surface)));
    CHECK(near(vehicleCombinedGrip(VehicleSideGrip,surface) /
        vehicleCombinedGrip(compact,surface),1.5f));
    CHECK(vehicleCombinedGrip(VehicleSideGrip,0.0f)==0.0f);
    CHECK(vehicleCombinedGrip(VehicleSideGrip,-1.0f)==0.0f);
    // Recovery must not alter ratios or retained driver input. With
    // equal-ratio drive, excessive yaw/slip lifts off and uses the brakes,
    // just as when the driver releases the forward key.
    CHECK(sameVehicleDrive(vehicleStraightRecovery(*forwardControl,0.0,0.0,true),*forwardControl));
    CHECK(sameVehicleDrive(vehicleStraightRecovery(*forwardControl,0.10,0.25,true),*forwardControl));
    const auto lift = vehicleStraightRecovery(*forwardControl,0.20,0.0,true);
    CHECK(lift.throttle > 0 && lift.throttle < 1 && lift.brake == 0);
    const auto recovery = vehicleStraightRecovery(*forwardControl,1.0,0.0,true);
    CHECK(recovery.throttle == 0 && recovery.brake == 1);
    CHECK(recovery.leftRatio == 1 && recovery.rightRatio == 1);
    const auto sliding = vehicleStraightRecovery(*forwardControl,0.0,2.0,true);
    CHECK(sameVehicleDrive(recovery,sliding));
    CHECK(sameVehicleDrive(recovery,vehicleStraightRecovery(*forwardControl,-1.0,0.0,true)));
    CHECK(sameVehicleDrive(vehicleStraightRecovery(*weakSide,1.7,2.0,true),*weakSide));
    CHECK(sameVehicleDrive(vehicleStraightRecovery(*parked,1.7,2.0,true),*parked));
    CHECK(sameVehicleDrive(vehicleStraightRecovery(*forwardControl,1.7,2.0,false),*forwardControl));
    CHECK(sameVehicleDrive(vehicleStraightRecovery(*forwardControl,nan,0.0,true),*forwardControl));
    for (int i=0; i<=200; ++i) {
        const double yawRate = i/100.0;
        const double sideSpeed = i/50.0;
        const auto forward = vehicleStraightRecovery(*forwardControl,yawRate,sideSpeed,true);
        const auto backward = vehicleStraightRecovery(*reverseControl,-yawRate,-sideSpeed,true);
        CHECK(forward.throttle == -backward.throttle && forward.brake == backward.brake);
        CHECK(forward.leftRatio == 1 && forward.rightRatio == 1);
        CHECK(forward.brake >= 0 && forward.brake <= 1);
        CHECK(forward.brake == 0 || forward.throttle == 0);
    }
    std::cout << "Skid-steer mapping, tire grip and straight-drive recovery passed\n";
    return EXIT_SUCCESS;
}
