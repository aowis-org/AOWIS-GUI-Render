#pragma once

#include <algorithm>
#include <cmath>

namespace aowis::physics {

// What the person at the keyboard asks for. forward: -1 reverse .. +1
// forward. turnRight: -1 left .. +1 right. Not target speeds.
struct VehicleDriverInput {
    double forward = 0.0;
    double turnRight = 0.0;
    bool boost = false; // faster and stronger than the real vehicle
    // Held: no throttle. Locks the rear wheels of the buggy and motorbike,
    // and both sides of the skid-steered SHERP.
    bool handbrake = false;
};

inline bool validVehicleDriverInput(const VehicleDriverInput &input)
{
    return std::isfinite(input.forward) && std::isfinite(input.turnRight) &&
        std::abs(input.forward) <= 1.0 && std::abs(input.turnRight) <= 1.0;
}

inline bool vehicleDriverIdle(const VehicleDriverInput &input)
{
    return std::abs(input.forward) < 0.01 && std::abs(input.turnRight) < 0.01;
}

// The machine's actual controls. Each side has its own steering clutch
// (1 = closed) and brake (1 = full). There is one shared transmission
// direction, so counter-rotating the two sides is impossible by design.
struct VehicleLevers {
    float throttle = 0.0f;       // 0 .. 1
    float direction = 1.0f;      // +1 forward gear, -1 reverse gear
    float maxSpeedMps = 0.0f;    // governed speed for this throttle
    float enginePower = 1.0f;    // 1 = the real engine, more while boosting
    float leftClutch = 1.0f;
    float rightClutch = 1.0f;
    float leftBrake = 1.0f;
    float rightBrake = 1.0f;
};

// One steering lever: its first part slips and opens the clutch of that
// side, the rest of its travel applies that side's brake.
inline constexpr double VehicleLeverClutchTravel = 0.40;
inline double vehicleLeverClutch(double lever)
{
    return 1.0 - std::clamp(lever / VehicleLeverClutchTravel, 0.0, 1.0);
}
inline double vehicleLeverBrake(double lever)
{
    return std::clamp((lever - VehicleLeverClutchTravel) / (1.0 - VehicleLeverClutchTravel), 0.0, 1.0);
}

// Chassis motion the driver can feel, in the vehicle's own axes.
struct VehicleMotion {
    double forwardMps = 0.0;
    double yawRightRadPerSec = 0.0;
    double drivelineMps = 0.0;   // tread speed of the driveline, signed
    double sideGravityMps2 = 0.0; // pull towards the vehicle's right on a slope
    double trackWidthM = 1.9;
    bool grounded = true;        // at least two tires touch something
};

inline constexpr double VehicleMaxForwardMps = 9.0;
inline constexpr double VehicleMaxReverseMps = 5.0;
// With the steering held at full, the driver eases off to this speed.
inline constexpr double VehicleCorneringMps = 5.0;
// Boost: twice the speed. Drag at that speed needs more than the real 44 hp,
// so the engine gets stronger too; grip, clutches and brakes do not.
inline constexpr double VehicleBoostSpeedFactor = 2.0;
inline constexpr double VehicleBoostPowerFactor = 3.0;
inline constexpr double VehicleBoostCorneringMps = 8.0;
// Comfortable sideways acceleration; roughly half of the grip on firm soil.
inline constexpr double VehicleCorneringAccel = 3.5;
inline constexpr double VehicleMaxYawRate = 1.15;
// Turning on the spot, about the braked inside wheels.
// Engine speed (as tread speed of the outside wheels) for this.
inline constexpr double VehiclePivotTreadMps = 2.4;
inline constexpr double VehicleCoastDecel = 1.2;

// Yaw rate a sensible driver would aim for with the lever fully pulled. At
// walking pace the limit is geometry (pivot about the inside wheels), at
// higher speed it is the available sideways grip.
// On a side slope part of that grip already holds the vehicle, so turning
// uphill has to be gentler. downhillPull is the slope's pull (m/s^2) away
// from the inside of the turn.
inline double vehicleTargetYawRate(double speedMps, double trackWidthM, double downhillPull = 0.0)
{
    const double speed = std::abs(speedMps);
    const double pivotRadius = std::max(0.25, 0.5 * trackWidthM);
    const double geometry = speed / pivotRadius;
    const double accel = std::clamp(VehicleCorneringAccel - std::max(0.0, downhillPull),
        0.8, VehicleCorneringAccel);
    return std::min({geometry, accel / std::max(speed, 0.1), VehicleMaxYawRate});
}

// A virtual driver: turns on/off keys into progressive lever, brake and
// throttle movements. It can only do what a person with these controls could
// do; it never applies a torque or velocity to the chassis itself.
class VehicleDriver {
public:
    void park()
    {
        *this = VehicleDriver{};
    }
    bool parked() const { return this->is_parked; }
    // Brakes are holding a stopped vehicle, so it may go to sleep.
    bool holding() const { return this->is_holding; }

    VehicleLevers advance(const VehicleDriverInput &input, const VehicleMotion &motion, double seconds)
    {
        const bool idle = vehicleDriverIdle(input);
        if (this->is_parked && idle)
            return {};
        this->is_parked = false;

        // A key is either up or down; hands move the levers gradually.
        this->steering = approach(this->steering, input.turnRight, seconds /
            (std::abs(input.turnRight) < std::abs(this->steering) ? 0.20 : 0.30));
        const double steer = std::abs(this->steering);
        // Changing sides: the other hand starts with a released lever.
        const bool insideRight = this->steering >= 0.0;
        if (insideRight != this->inside_right) {
            this->inside_right = insideRight;
            this->lever = 0.0;
            this->lever_trim = 0.0;
        }
        this->boost = approach(this->boost, input.boost ? 1.0 : 0.0, seconds / 0.5);
        const double speed = std::abs(motion.forwardMps);
        const bool wantsDrive = std::abs(input.forward) >= 0.01;

        VehicleLevers levers;
        levers.leftBrake = levers.rightBrake = 0.0f;
        double throttle = 0.0;
        double serviceBrake = 0.0;
        const double rolling = motion.forwardMps < -0.3 ? -1.0 : 1.0;
        double direction = rolling;
        bool pivoting = false;

        if (wantsDrive) {
            const double requested = input.forward > 0.0 ? 1.0 : -1.0;
            if (motion.forwardMps * requested < -0.5) {
                // Still rolling the other way: stop first, then change gear.
                serviceBrake = 0.75 * std::abs(input.forward);
            } else {
                direction = requested;
                throttle = std::abs(input.forward);
            }
            this->coast_mps = speed;
        } else {
            // Engine and driveline drag slow the vehicle. On a descent the
            // brakes only make up what that drag cannot hold back.
            this->coast_mps = std::max(0.0, std::min(this->coast_mps, speed + 0.5) - VehicleCoastDecel * seconds);
            serviceBrake = std::clamp((speed - this->coast_mps - 0.2) * 0.8, 0.0, 1.0);
            if (steer > 0.05 && motion.forwardMps > -0.3 && speed < 1.5) {
                // Steering alone at standstill: a little throttle, so the
                // vehicle pivots about its locked inside wheels.
                pivoting = true;
                direction = 1.0;
                serviceBrake = 0.0;
            }
        }

        // --- Steering lever of the inside side -------------------------
        // Feather clutch and brake by feel until the vehicle turns at the
        // rate the speed permits. The same key turns towards the same side
        // of the vehicle in both gears.
        const double inside = insideRight ? 1.0 : -1.0;
        const double turnSign = inside * direction;
        const double yaw = motion.yawRightRadPerSec * turnSign;
        const double target = steer * vehicleTargetYawRate(speed, motion.trackWidthM,
            -inside * motion.sideGravityMps2);
        if (steer < 0.01) {
            this->lever = 0.0;
            this->lever_trim = 0.0;
        } else {
            double wanted = 0.0;
            if (pivoting) {
                wanted = 1.0;
            } else {
                const double error = target - yaw;
                if (motion.grounded)
                    this->lever_trim = std::clamp(this->lever_trim + 1.5 * error * seconds, -0.4, 1.0);
                wanted = std::clamp(0.40 * steer + 0.8 * error + this->lever_trim, 0.0, 1.0);
            }
            this->lever = approach(this->lever, wanted, seconds / 0.20);
        }

        // --- Throttle --------------------------------------------------
        double governed = (direction > 0.0 ? VehicleMaxForwardMps : VehicleMaxReverseMps) *
            (1.0 + (VehicleBoostSpeedFactor - 1.0) * this->boost);
        // Too fast for the present gear, for example after a boost: lift off,
        // so engine drag brings the speed down.
        const double overspeed = motion.forwardMps * direction - governed;
        throttle *= std::clamp(1.0 - (overspeed - 0.3) / 0.7, 0.0, 1.0);
        const double cornering = VehicleCorneringMps +
            (VehicleBoostCorneringMps - VehicleCorneringMps) * this->boost;
        // The governed speed is that of the outside wheels, which run ahead
        // of the vehicle's centre in a turn.
        const double outsideExtra = std::max(0.0, yaw) * 0.5 * motion.trackWidthM;
        governed += (std::min(governed, cornering + outsideExtra + 0.5) - governed) * steer;
        if (pivoting) {
            // A steady engine speed turns smoothly; correcting the throttle
            // against the yaw rate would only make the scrubbing tires jerk.
            throttle = 1.0;
            governed = VehiclePivotTreadMps * steer;
        }
        // Ease off when the wheels run away from the ground. Skid steering
        // needs some slip, so allow more of it while turning.
        // Compare with the ground speed of the driven, outside side.
        const double outside = motion.forwardMps * direction + outsideExtra;
        const double slip = motion.drivelineMps * direction - outside;
        const double allowed = 0.6 + 0.15 * speed + 0.8 * steer;
        throttle *= std::clamp(1.0 - (slip - allowed) / 1.0, 0.0, 1.0);
        // Pressing the pedal takes a moment, lifting off is quick.
        this->throttle_pedal = throttle > this->throttle_pedal
            ? approach(this->throttle_pedal, throttle, seconds / 0.35)
            : approach(this->throttle_pedal, throttle, seconds / 0.08);
        this->brake_pedal = approach(this->brake_pedal, serviceBrake, seconds / 0.15);

        // --- Hold at standstill ----------------------------------------
        if (idle && steer < 0.05 && speed < (this->coast_mps > 0.0 ? 0.35 : 1.0) && std::abs(motion.yawRightRadPerSec) < 0.2)
            this->is_holding = true;
        if (!idle)
            this->is_holding = false;
        if (this->is_holding) {
            this->throttle_pedal = 0.0;
            this->brake_pedal = 1.0;
        }

        // The handbrake is a lever of its own: quickly on, and stronger than
        // whatever the feet and the steering do meanwhile.
        this->handbrake = approach(this->handbrake, input.handbrake ? 1.0 : 0.0, seconds / 0.10);
        if (input.handbrake)
            this->throttle_pedal = 0.0;

        levers.throttle = static_cast<float>(this->throttle_pedal);
        levers.direction = static_cast<float>(direction);
        levers.maxSpeedMps = static_cast<float>(governed);
        levers.enginePower = static_cast<float>(1.0 + (VehicleBoostPowerFactor - 1.0) * this->boost);
        const double clutch = vehicleLeverClutch(this->lever);
        const double insideBrake = std::max({this->brake_pedal, vehicleLeverBrake(this->lever), this->handbrake});
        // While slowing down, relieving the outside brake steers as well.
        const double outsideBrake = std::max(this->brake_pedal * (1.0 - 0.7 * this->lever), this->handbrake);
        levers.leftClutch = static_cast<float>(insideRight ? 1.0 : clutch);
        levers.rightClutch = static_cast<float>(insideRight ? clutch : 1.0);
        levers.leftBrake = static_cast<float>(insideRight ? outsideBrake : insideBrake);
        levers.rightBrake = static_cast<float>(insideRight ? insideBrake : outsideBrake);
        return levers;
    }

private:
    static double approach(double value, double target, double step)
    {
        return value + std::clamp(target - value, -step, step);
    }

    bool is_parked = true;
    bool is_holding = false;
    bool inside_right = true;
    double steering = 0.0;
    double boost = 0.0;
    double lever = 0.0;
    double lever_trim = 0.0;
    double throttle_pedal = 0.0;
    double brake_pedal = 0.0;
    double handbrake = 0.0;
    double coast_mps = 0.0;
};

}
