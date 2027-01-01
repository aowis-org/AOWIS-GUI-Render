#pragma once

#include "physics/vehicle_skid_steer.h"

#include <algorithm>
#include <cmath>

namespace aowis::physics {

inline constexpr double MotorbikeGravity = 9.81;
// About 80 and 160 km/h. Boost also opens the throttle fully; otherwise the rider
// keeps to a part of the engine's torque.
inline constexpr double MotorbikeMaxMps = 23.0;
inline constexpr double MotorbikeBoostMaxMps = 45.6;
inline constexpr double MotorbikeUsualThrottle = 0.8;
inline constexpr double MotorbikeWalkBackMps = 1.0;
// Deepest lean the rider chooses. About 0.7 g of cornering; the tires hold
// roughly 0.85 g on firm ground, so some grip is left for bumps.
inline constexpr double MotorbikeMaxLean = 0.61;       // 35 degrees
inline constexpr double MotorbikeBrakingLean = 0.35;   // 20 degrees
inline constexpr double MotorbikeMaxSteerAngle = 0.55; // at the handlebar
inline constexpr double MotorbikeCoastBrake = 0.26;    // of the service brakes

// Motion the rider can feel. Right-hand lean, yaw and roll are positive.
struct MotorbikeMotion {
    double forwardMps = 0.0;
    double leanRad = 0.0;          // against true vertical, not the ground
    double leanRateRadPerSec = 0.0;
    double yawRightRadPerSec = 0.0;
    double rearTreadMps = 0.0;
    double wheelbaseM = 1.6;
    double casterCos = 0.902;
    bool grounded = true;          // any tire touches something
    bool frontLifted = false;      // while the rear one does
    bool rearLifted = false;       // while the front one does
    double frontSideMps = 0.0;     // of the front tire over the ground, right positive
};

struct MotorbikeControls {
    double throttle = 0.0;     // 0 .. 1
    double steerAngle = 0.0;   // handlebar, radians, right positive
    double brake = 1.0;        // 0 .. 1, both wheels
    double hold = 1.0;         // 0 .. 1, parking brake on the rear wheel
    double leanAccel = 0.0;    // wanted lean acceleration about the tires
    double pushForwards = 0.0; // walking speed wanted from the rider's feet
    bool pushing = false;
};

// Tightest cornering the rider attempts: limited by the handlebar at walking
// pace and by the chosen lean at speed.
inline double motorbikeCorneringAccel(double speedMps, double maxLean, const MotorbikeMotion &motion)
{
    const double curvature = std::sin(MotorbikeMaxSteerAngle) * motion.casterCos /
        std::max(0.1, motion.wheelbaseM);
    return std::min(speedMps * speedMps * curvature, MotorbikeGravity * std::tan(maxLean));
}

// A virtual rider. He leans the bike by balancing it over its tires, and the
// front wheel follows the lean, so that cornering and gravity stay in
// equilibrium. That is what makes a turn build up and unwind gradually even
// though the keys are only on or off.
class MotorbikeRider {
public:
    void park() { *this = MotorbikeRider{}; }
    bool parked() const { return this->is_parked; }

    MotorbikeControls advance(const VehicleDriverInput &input, const MotorbikeMotion &motion, double seconds)
    {
        MotorbikeControls controls;
        const bool idle = vehicleDriverIdle(input);
        const double speed = std::abs(motion.forwardMps);
        if (this->is_parked && idle) {
            controls.leanAccel = balance(0.0, motion, seconds);
            return controls;
        }
        if (this->is_parked) {
            // Taking over a moving bike (a rebuilt local world, for example)
            // continues its present lean instead of snapping upright.
            const double accel = motorbikeCorneringAccel(speed, MotorbikeMaxLean, motion);
            if (speed > 3.0)
                this->steering = std::clamp(MotorbikeGravity * std::tan(std::clamp(motion.leanRad, -1.0, 1.0)) /
                    accel, -1.0, 1.0);
            this->coast_mps = speed;
            this->is_parked = false;
        }

        // Hands and body move gradually, letting go is a little quicker.
        const bool releasing = std::abs(input.turnRight) < std::abs(this->steering);
        this->steering = approach(this->steering, input.turnRight, seconds / (releasing ? 0.30 : 0.45));

        // --- Throttle and brakes ----------------------------------------
        double throttle = 0.0;
        double brake = 0.0;
        controls.hold = 0.0;
        if (input.forward >= 0.01) {
            const double limit = input.boost ? MotorbikeBoostMaxMps : MotorbikeMaxMps;
            throttle = input.forward * (input.boost ? 1.0 : MotorbikeUsualThrottle)
                * std::clamp((limit - motion.forwardMps) * 0.5, 0.0, 1.0);
            // Ease off only when the driven wheel keeps spinning well above
            // the ground speed. Its momentary speed pulses between grip and
            // slip; reacting to that would starve the engine on a climb.
            const double slip = motion.rearTreadMps - std::max(0.0, motion.forwardMps);
            this->wheelspin += (slip - this->wheelspin) * std::min(1.0, seconds / 0.3);
            throttle *= std::clamp(1.0 - (this->wheelspin - 1.5 - 0.20 * speed) / 4.0, 0.7, 1.0);
            // With the front wheel in the air for more than a bump he eases off.
            this->front_up_s = motion.frontLifted ? std::min(0.5, this->front_up_s + seconds)
                : std::max(0.0, this->front_up_s - 2.0 * seconds);
            throttle *= std::clamp(1.0 - (this->front_up_s - 0.07) / 0.20, 0.0, 1.0);
            if (motion.forwardMps > limit + 1.0)
                brake = MotorbikeCoastBrake;
            this->coast_mps = speed;
            this->back_delay = 0.0;
        } else if (input.forward <= -0.01) {
            // Brake to a stop. Held a moment longer, the rider walks the
            // bike backwards with his feet; it has no reverse gear.
            if (motion.forwardMps > 0.4)
                this->back_delay = 0.0;
            else
                this->back_delay += seconds;
            if (this->back_delay > 0.35) {
                controls.pushing = true;
                controls.pushForwards = MotorbikeWalkBackMps * input.forward;
            } else {
                brake = -input.forward;
            }
            this->coast_mps = speed;
        } else {
            // Nothing pressed: slow down gently, also on a descent, and hold.
            this->back_delay = 0.0;
            this->coast_mps = std::max(0.0, std::min(this->coast_mps, speed + 0.5) - 1.8 * seconds);
            brake = MotorbikeCoastBrake + std::clamp((speed - this->coast_mps - 0.3) * 0.6, 0.0, 0.7);
            if (speed < (this->coast_mps > 0.0 ? 0.35 : 1.0)) {
                brake = 1.0;
                controls.hold = 1.0;
            }
        }
        if (input.handbrake) {
            // Rear wheel only. It skids, while the front one keeps steering.
            throttle = 0.0;
            this->throttle_grip = 0.0;
            controls.hold = 1.0;
            controls.pushing = false;
        }
        // Leaned tires already need grip for cornering. There is no anti-lock
        // logic: the brakes are matched to the grip, and Jolt stops a slowly
        // turning braked wheel at once although its force remains limited.
        if (speed > 1.0) {
            const double upright = 1.0 - std::min(1.0, std::abs(std::sin(motion.leanRad)));
            brake *= upright;
        }
        this->brake_lever = brake > this->brake_lever
            ? approach(this->brake_lever, brake, seconds / 0.15) : approach(this->brake_lever, brake, seconds / 0.05);
        this->throttle_grip = throttle > this->throttle_grip
            ? approach(this->throttle_grip, throttle, seconds / 0.25)
            : approach(this->throttle_grip, throttle, seconds / 0.12);

        // --- Lean ---------------------------------------------------------
        const double wantedMaxLean = MotorbikeMaxLean +
            (MotorbikeBrakingLean - MotorbikeMaxLean) * std::min(1.0, this->brake_lever * 3.0);
        this->max_lean = approach(this->max_lean, wantedMaxLean, seconds * 0.8);
        // Walking backwards mirrors the turn, but is too slow to lean.
        double corner = this->steering * motorbikeCorneringAccel(speed, this->max_lean, motion);
        // Without a steering key he holds his line against bumps and slopes.
        if (std::abs(this->steering) < 0.01 && motion.forwardMps > 1.0) {
            this->off_line = std::clamp(this->off_line + motion.yawRightRadPerSec * seconds, -0.10, 0.10);
            corner = -0.5 * this->off_line * std::min(speed, 10.0);
        } else {
            this->off_line = 0.0;
        }
        const double targetLean = motion.forwardMps > 0.0 ? std::atan2(corner, MotorbikeGravity) : 0.0;
        controls.leanAccel = balance(targetLean, motion, seconds);

        // --- Handlebar ------------------------------------------------------
        // At speed the front wheel steers into the lean the bike really has;
        // at walking pace the rider turns the handlebar directly.
        const double leaned = MotorbikeGravity * std::tan(std::clamp(motion.leanRad, -0.9, 0.9));
        const double byLean = std::clamp((speed - 2.0) / 3.0, 0.0, 1.0);
        const double accel = corner + (leaned - corner) * byLean;
        // A leaned wheel cuts a tighter circle, hence the cosine.
        const double sine = accel * motion.wheelbaseM * std::cos(motion.leanRad) /
            (std::max(speed * speed, 0.25) * motion.casterCos);
        double angle = std::asin(std::clamp(sine, -1.0, 1.0));
        // Fast, the tires run at a slip angle of their own and turn him less than that.
        if (speed > 20.0)
            angle += 0.10 * std::min(1.0, (speed - 20.0) / 15.0) * std::clamp(accel / speed - motion.yawRightRadPerSec, -0.3, 0.3);
        if (speed < 1.0)
            angle += (this->steering * MotorbikeMaxSteerAngle - angle) * (1.0 - speed);
        // On the front wheel alone this finds the way it rolls by itself, as its trail
        // does. Held straight it would throw the rear round.
        if (motion.rearLifted && motion.forwardMps > 4.0)
            angle = std::atan2(motion.frontSideMps, motion.forwardMps) / motion.casterCos;
        controls.steerAngle = std::clamp(angle, -MotorbikeMaxSteerAngle, MotorbikeMaxSteerAngle);
        controls.throttle = this->throttle_grip;
        controls.brake = this->brake_lever;
        return controls;
    }

private:
    static double approach(double value, double target, double step)
    {
        return value + std::clamp(target - value, -step, step);
    }
    // Critically damped, about half a second to settle. The slow trim makes
    // up for the tires' contact patches wandering sideways on a side slope,
    // which would otherwise leave a small lean and a curved path.
    double balance(double targetLean, const MotorbikeMotion &motion, double seconds)
    {
        constexpr double rate = 7.0;
        const double error = targetLean - motion.leanRad;
        if (motion.grounded && std::abs(error) < 0.15)
            this->lean_trim = std::clamp(this->lean_trim + 80.0 * error * seconds, -6.0, 6.0);
        const double wanted = rate * rate * error - 2.0 * rate * motion.leanRateRadPerSec + this->lean_trim;
        return std::clamp(wanted, -25.0, 25.0);
    }

    bool is_parked = true;
    double steering = 0.0;
    double throttle_grip = 0.0;
    double brake_lever = 0.0;
    double coast_mps = 0.0;
    double back_delay = 0.0;
    double max_lean = MotorbikeMaxLean;
    double lean_trim = 0.0;
    double wheelspin = 0.0;
    double front_up_s = 0.0;
    double off_line = 0.0;
};

}
