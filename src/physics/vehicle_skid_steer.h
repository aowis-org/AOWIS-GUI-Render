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
}
