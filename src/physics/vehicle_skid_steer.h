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
    // Reject counter-rotation at the low-level boundary as well.
    if (input.left * input.right < 0.0) return std::nullopt;
    if (magnitude < 0.01) return VehicleTrackedDrive{};
    // Both sides share the selected transmission direction.
    const double throttle = input.left <= 0.0 && input.right <= 0.0 ? -magnitude : magnitude;
    const auto ratio = [throttle](double demand) {
        const double value = demand / throttle;
        // Jolt divides by each ratio internally. Avoid zero and extreme
        // ratios near zero; both sides share the same direction.
        constexpr double minRatio = 0.10;
        return static_cast<float>(std::copysign(std::max(std::abs(value), minRatio),
            value == 0.0 ? 1.0 : value));
    };
    return VehicleTrackedDrive{static_cast<float>(throttle), ratio(input.left), ratio(input.right), 0.0f};
}

// Provisional firm-ground tuning. These are Jolt material parameters, not
// measured SHERP coefficients. Keep directional traction higher than
// lateral traction so the tires can still scrub during skid steering.
struct VehicleGrip {
    static constexpr float TerrainFriction = 0.60f;
    static constexpr float LongitudinalFriction = 2.50f;
    static constexpr float LateralFriction = 1.15f;
};

inline bool sameVehicleDrive(const VehicleTrackedDrive &a, const VehicleTrackedDrive &b) {
    return a.throttle == b.throttle && a.leftRatio == b.leftRatio &&
        a.rightRatio == b.rightRatio && a.brake == b.brake;
}

// Approximate a skid-steered vehicle's curvature from its two side speeds.
// For a ratio split d and track width w, ideal yaw/speed = 2d/(w*(2-d)).
// At higher speeds, limit that requested curvature to a modest lateral
// acceleration. This is steering assistance, not a velocity/yaw override
// or a claim that the actual wheels track without slipping.
inline double vehicleSteeringSplitLimit(double speedMps, double trackWidthM) {
    if (!std::isfinite(speedMps) || !std::isfinite(trackWidthM) || trackWidthM <= 0.0)
        return 0.0;
    constexpr double maxLateralAcceleration = 3.2; // m/s^2, provisional
    constexpr double maxSplit = 0.90; // Jolt must retain at least a 0.10 ratio.
    const double aw = maxLateralAcceleration * trackWidthM;
    const double speedSquared = speedMps * speedMps;
    return std::min(maxSplit, 2.0 * aw / (2.0 * speedSquared + aw));
}

// One independent state per vehicle, advanced with the 60 Hz simulation,
// not the rendering or input event rate. Ease clutch engagement and return
// to straight drive faster than engagement. A park request is immediate.
class VehicleSteeringResponse {
public:
    void reset() {
        this->split = 0.0;
        this->previous_throttle = 0.0f;
    }

    VehicleTrackedDrive advance(const VehicleTrackedDrive &request, double speedMps,
                                double trackWidthM, double seconds) {
        if (request.brake > 0.0f || request.throttle == 0.0f) {
            reset();
            return request;
        }
        if (request.throttle * this->previous_throttle < 0.0f)
            this->split = 0.0;
        this->previous_throttle = request.throttle;

        const double limit = vehicleSteeringSplitLimit(speedMps, trackWidthM);
        // The driver or falling ground can increase speed abruptly: never
        // carry a previous tight-turn ratio beyond the new speed limit.
        this->split = std::clamp(this->split, -limit, limit);
        const double target = std::clamp(double(request.leftRatio - request.rightRatio),
                                         -limit, limit);
        const bool returning = std::abs(target) < std::abs(this->split) ||
            target * this->split < 0.0;
        const double rate = returning ? 8.0 : 3.5; // ratio split per second
        const double step = rate * (std::isfinite(seconds) ? std::max(0.0, seconds) : 0.0);
        this->split += std::clamp(target - this->split, -step, step);

        VehicleTrackedDrive result = request;
        result.leftRatio = static_cast<float>(1.0 + std::min(0.0, this->split));
        result.rightRatio = static_cast<float>(1.0 - std::max(0.0, this->split));
        return result;
    }

private:
    double split = 0.0;
    float previous_throttle = 0.0f;
};
}
