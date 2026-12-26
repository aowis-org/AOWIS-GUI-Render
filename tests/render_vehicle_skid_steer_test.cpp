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
    CHECK(right && right->left == 1 && right->right == -1);
    const auto left = vehicleDriveFromAxes(0,-1);
    CHECK(left && left->left == -1 && left->right == 1);
    const auto diagonal = vehicleDriveFromAxes(1,1);
    CHECK(diagonal && diagonal->left == 1 && diagonal->right == 0);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(!vehicleDriveFromAxes(nan,0));
    CHECK(!vehicleDriveFromAxes(0,1.1));
    CHECK(!vehicleTrackedDrive({nan,0}));
    CHECK(!vehicleTrackedDrive({0,-1.1}));
    const auto parked = vehicleTrackedDrive({});
    CHECK(parked && parked->throttle == 0 && parked->brake == 1);
    CHECK(vehicleTrackedDrive({0.005,-0.005})->brake == 1);
    const auto forwardControl = vehicleTrackedDrive(*straight);
    CHECK(forwardControl && forwardControl->throttle == 1 && forwardControl->leftRatio == 1 && forwardControl->rightRatio == 1);
    const auto reverseControl = vehicleTrackedDrive(*reverse);
    CHECK(reverseControl && reverseControl->throttle == -1 && reverseControl->leftRatio == 1 && reverseControl->rightRatio == 1);
    const auto pivot = vehicleTrackedDrive(*right);
    CHECK(pivot && pivot->throttle == 1 && pivot->leftRatio == 1 && pivot->rightRatio == -1 && pivot->brake == 0);
    const auto oppositePivot = vehicleTrackedDrive(*left);
    CHECK(oppositePivot && oppositePivot->leftRatio == -1 && oppositePivot->rightRatio == 1);
    const auto half = vehicleTrackedDrive({0.5,0.25});
    CHECK(half && half->throttle == 0.5f && half->leftRatio == 1 && half->rightRatio == 0.5f);
    const auto weakSide = vehicleTrackedDrive({1,0});
    CHECK(weakSide && weakSide->leftRatio == 1 && weakSide->rightRatio == 0.1f);
    CHECK(vehicleTrackedDrive({1,-0.0001})->rightRatio == -0.1f);
    // Exhaustively check representative command combinations including
    // reverse and turning: the ratios may never be zero or out of bounds.
    for (int l = -20; l <= 20; ++l)
        for (int r = -20; r <= 20; ++r)
        {
            const auto v = vehicleTrackedDrive({l/20.0,r/20.0});
            CHECK(v);
            CHECK(std::abs(v->leftRatio) >= 0.1f && std::abs(v->leftRatio) <= 1);
            CHECK(std::abs(v->rightRatio) >= 0.1f && std::abs(v->rightRatio) <= 1);
            CHECK(std::abs(v->throttle) <= 1);
        }
    return EXIT_SUCCESS;
}
