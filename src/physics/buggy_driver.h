#pragma once

#include "vehicle_skid_steer.h"

#include <algorithm>
#include <cmath>

namespace aowis::physics {
struct BuggyControls {
    float throttle = 0, steer = 0, brake = 1, hold = 1;
};

// What the driver feels: speed along the vehicle, and how far it slides, as the
// angle from its nose to the direction of travel (positive to the right).
struct BuggyMotion {
    double speed = 0;
    double slide = 0;
};

// Signed throttle for Jolt's automatic forward/reverse transmission.
// Brakes before changing travel direction and holds a stationary unoccupied
// buggy on a slope. Keys only know full lock, so he turns the wheels as far as
// the front tyres can use at this speed, and steers into a slide.
class BuggyDriver {
public:
    bool parked() const { return this->parked_state; }
    // Left by its driver, possibly while still rolling: brakes stay on until
    // somebody drives it again.
    void park() { this->parked_state = true; this->left_parked = true; this->steering = 0; }
    BuggyControls advance(VehicleDriverInput input, BuggyMotion motion, double seconds) {
        const double speed = motion.speed;
        if (!validVehicleDriverInput(input) || !std::isfinite(speed) || !std::isfinite(motion.slide)
            || !std::isfinite(seconds) || seconds <= 0) return {};
        if (this->left_parked && vehicleDriverIdle(input)) return {};
        this->left_parked = false;
        // He reacts to where the slide is heading, not only to where it is.
        const double coming = motion.slide == 0.0 ? 0.0
            : std::clamp((motion.slide - this->last_slide) / seconds, -4.0, 4.0) * Foresight;
        this->last_slide = motion.slide;
        const double felt = motion.slide + coming;
        // While he pulls the handbrake he wants the tail to come round.
        const double counter = (input.handbrake ? 0.0 : CounterSteer) * std::copysign(std::max(0.0, std::abs(felt) - .03), felt);
        const double wanted = std::clamp((input.turnRight * usefulAngle(speed) + counter) / MaxSteerAngle, -1.0, 1.0);
        const double quickest = (counter != 0.0 ? 5.0 : 3.0) * seconds;
        this->steering += std::clamp(wanted - this->steering, -quickest, quickest);
        BuggyControls out;
        out.steer = static_cast<float>(this->steering);
        out.hold = 0;
        out.brake = 0;
        const double demand = input.forward;
        if (std::abs(demand) < .01) {
            if (std::abs(speed) < .30) { out.hold = out.brake = 1; this->parked_state = true; }
            else { this->parked_state = false; out.brake = .07f; }
        }
        else {
            this->parked_state = false;
            // Rolling back slowly on a climb he pulls away; brakes might not hold.
            if (speed*demand < (demand > 0 ? -2.0 : -.30)) out.brake = 1;
            else {
                const double cap = demand < 0 ? 6.0 : (input.boost ? 35.0 : 24.0);
                // Sideways he eases off before the buggy spins round.
                const double spinning = demand > 0
                    ? std::clamp((SpinSlide - std::abs(felt)) / .30, 0.0, 1.0) : 1.0;
                out.throttle = static_cast<float>(spinning * demand * std::clamp((cap-std::abs(speed))/2.5,0.0,1.0));
                if (std::abs(speed) > cap+.8) out.brake = .15f;
            }
        }
        if (input.handbrake) {
            // Rear wheels only, with the clutch pressed.
            out.throttle = 0;
            out.hold = 1;
        }
        return out;
    }
    static constexpr double MaxSteerAngle = .55;    // of the front wheels, radians
private:
    static constexpr double WheelbaseM = 2.75;
    static constexpr double CorneringMps2 = 8.0;
    static constexpr double TyreSlip = .070;        // the front tyres grip best here
    static constexpr double CounterSteer = 1.15;
    static constexpr double Foresight = .16;        // seconds
    static constexpr double SpinSlide = .65;

    // Angle for the tightest curve the tyres hold at this speed.
    static double usefulAngle(double speed) {
        return std::min(MaxSteerAngle, std::atan(WheelbaseM * CorneringMps2 / std::max(1.0, speed * speed)) + TyreSlip);
    }

    double last_slide = 0;
    bool parked_state = true;
    bool left_parked = false;
    double steering = 0;
};
}
