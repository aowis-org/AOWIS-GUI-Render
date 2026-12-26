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

// Mixer for host controls: forward/reverse and right/left turn. Normalize
// together to preserve the requested side ratio on combined full inputs.
inline std::optional<VehicleDriveInput> vehicleDriveFromAxes(double forward, double turnRight) {
    if (!std::isfinite(forward) || !std::isfinite(turnRight) ||
        std::abs(forward) > 1.0 || std::abs(turnRight) > 1.0) return std::nullopt;
    const double left = forward + turnRight;
    const double right = forward - turnRight;
    const double scale = std::max({1.0, std::abs(left), std::abs(right)});
    return VehicleDriveInput{left / scale, right / scale};
}

// Jolt's tracked controller accepts a signed throttle and two NONZERO
// signed speed ratios, not two independent motors. A stationary side is
// approximated by a small ratio while the other is driven. Both zero
// requests the parking brake. Keep this conversion testable without Jolt.
struct VehicleTrackedDrive {
    float throttle = 0.0f;
    float leftRatio = 1.0f;
    float rightRatio = 1.0f;
    float brake = 1.0f;
};

inline std::optional<VehicleTrackedDrive> vehicleTrackedDrive(VehicleDriveInput input) {
    if (!std::isfinite(input.left) || !std::isfinite(input.right) ||
        std::abs(input.left) > 1.0 || std::abs(input.right) > 1.0) return std::nullopt;
    const double magnitude = std::max(std::abs(input.left), std::abs(input.right));
    if (magnitude < 0.01) return VehicleTrackedDrive{};
    // Prefer reverse gear only when both sides request reverse (or one
    // side is neutral). For a pivot, keep forward gear and reverse one
    // side via its signed ratio.
    const double throttle = input.left <= 0.0 && input.right <= 0.0 ? -magnitude : magnitude;
    const auto ratio = [throttle](double demand) {
        const double value = demand / throttle;
        // Jolt divides by each ratio internally. Avoid zero and extreme
        // ratios near zero; retain the sign for weak counter-rotation.
        constexpr double minRatio = 0.10;
        return static_cast<float>(std::copysign(std::max(std::abs(value), minRatio),
            value == 0.0 ? 1.0 : value));
    };
    return VehicleTrackedDrive{static_cast<float>(throttle), ratio(input.left), ratio(input.right), 0.0f};
}
}
