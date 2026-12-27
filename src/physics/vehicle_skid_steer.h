#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

namespace aowis::physics {
// Signed normalized drive demand per side (not a speed in m/s).
struct VehicleDriveInput {
    double left = 0.0;
    double right = 0.0;
};

// Shared transmission direction; steering slows the inside side.
// Steering alone cannot drive a stationary vehicle.
inline std::optional<VehicleDriveInput> vehicleDriveFromAxes(double forward, double turnRight) {
    if (!std::isfinite(forward) || !std::isfinite(turnRight) ||
        std::abs(forward) > 1.0 || std::abs(turnRight) > 1.0) return std::nullopt;
    return VehicleDriveInput{forward * (1.0 + std::min(0.0, turnRight)),
                             forward * (1.0 - std::max(0.0, turnRight))};
}

// Jolt's tracked controller couples the two sides at commanded speed
// ratios. It is not a pair of independently controlled wet clutches.
// Both zero demands request the parking brake. Keep the temporary
// conservative steering mapping stateless and testable without Jolt.
struct VehicleTrackedDrive {
    float throttle = 0.0f;
    float leftRatio = 1.0f;
    float rightRatio = 1.0f;
    float brake = 1.0f;
};

// Until a dedicated clutch/brake controller is available, avoid forcing
// nearly stationary inside-side speeds through the coupled track solver.
// The conservative map affects steering only, not straight-line torque.
inline constexpr double VehicleMinInsideRatio = 0.60;
inline constexpr double VehicleFullTurnThrottle = 0.65;

inline std::optional<VehicleTrackedDrive> vehicleTrackedDrive(VehicleDriveInput input) {
    if (!std::isfinite(input.left) || !std::isfinite(input.right) ||
        std::abs(input.left) > 1.0 || std::abs(input.right) > 1.0) return std::nullopt;
    const double magnitude = std::max(std::abs(input.left), std::abs(input.right));
    // Reject counter-rotation at the low-level boundary as well.
    if (input.left * input.right < 0.0) return std::nullopt;
    if (magnitude < 0.01) return VehicleTrackedDrive{};
    // Map the whole input range into a moderate ratio difference rather
    // than dividing by a near-zero ratio or forcing a 10:1 speed split.
    // In particular, do not increase steering as the chassis slows down:
    // translational speed can fall precisely because a vehicle is spinning.
    const double left = std::abs(input.left) / magnitude;
    const double right = std::abs(input.right) / magnitude;
    const double turn = 1.0 - std::min(left, right);
    const double throttle = (input.left <= 0.0 && input.right <= 0.0 ? -magnitude : magnitude)
        * (1.0 - (1.0 - VehicleFullTurnThrottle) * turn);
    const auto ratio = [](double demand) {
        return static_cast<float>(VehicleMinInsideRatio +
            (1.0 - VehicleMinInsideRatio) * demand);
    };
    return VehicleTrackedDrive{static_cast<float>(throttle), ratio(left), ratio(right), 0.0f};
}

inline bool sameVehicleDrive(const VehicleTrackedDrive &a, const VehicleTrackedDrive &b)
{
    return a.throttle == b.throttle && a.leftRatio == b.leftRatio &&
        a.rightRatio == b.rightRatio && a.brake == b.brake;
}

// When the driver requests straight travel but the chassis is still
// moving sideways or rotating, briefly lift off the engine and, if
// necessary, use the normal track brakes. Never vary the track speed
// ratios or directly modify chassis velocity. This is a conservative
// keyboard-driving aid, not counter-steering or a measured wet clutch.
inline VehicleTrackedDrive vehicleStraightRecovery(const VehicleTrackedDrive &requested,
    double yawRadPerSec, double sideMps, bool grounded)
{
    if (!grounded || requested.brake > 0.0f || requested.throttle == 0.0f ||
        std::abs(requested.leftRatio-requested.rightRatio) > 0.001f ||
        !std::isfinite(yawRadPerSec) || !std::isfinite(sideMps))
        return requested;

    const auto smooth = [](double value, double lower, double upper) {
        const double t = std::clamp((value-lower)/(upper-lower),0.0,1.0);
        return t*t*(3.0-2.0*t);
    };
    const double yaw = std::abs(yawRadPerSec);
    const double side = std::abs(sideMps);
    const double lift = std::max(smooth(yaw,0.10,0.30),smooth(side,0.25,0.80));
    const double braking = std::max(smooth(yaw,0.30,0.70),smooth(side,0.80,1.60));
    VehicleTrackedDrive applied = requested;
    // Do not feed engine torque against the brakes. At excessive yaw or
    // side speed this is the same brake input as releasing forward.
    applied.throttle = braking > 0.0 ? 0.0f
        : static_cast<float>(requested.throttle*(1.0-lift));
    applied.brake = static_cast<float>(braking);
    return applied;
}
}
