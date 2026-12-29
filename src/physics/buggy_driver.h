#pragma once

#include "vehicle_skid_steer.h"

namespace aowis::physics {
struct BuggyControls {
    float throttle = 0, steer = 0, brake = 1, hold = 1;
};

// Signed throttle for Jolt's automatic forward/reverse transmission.
// Brakes before changing travel direction, progressively limits steering
// at speed, and holds a stationary unoccupied buggy on a slope.
class BuggyDriver {
public:
    bool parked() const { return this->parked_state; }
    // Left by its driver, possibly while still rolling: brakes stay on until
    // somebody drives it again.
    void park() { this->parked_state = true; this->left_parked = true; this->steering = 0; }
    BuggyControls advance(VehicleDriverInput input, double speed, double seconds) {
        if (!validVehicleDriverInput(input) || !std::isfinite(speed)
            || !std::isfinite(seconds) || seconds <= 0) return {};
        if (this->left_parked && vehicleDriverIdle(input)) return {};
        this->left_parked = false;
        // Pulling the handbrake to swing the tail round, he turns in harder.
        const double steady = input.turnRight / (1.0 + (input.handbrake ? .010 : .032) * speed * speed);
        this->steering += std::clamp(steady-this->steering,-3.0*seconds,3.0*seconds);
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
            if (speed*demand < -.30) out.brake = 1;
            else {
                const double cap = demand < 0 ? 6.0 : (input.boost ? 35.0 : 24.0);
                out.throttle = static_cast<float>(demand * std::clamp((cap-std::abs(speed))/2.5,0.0,1.0));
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
private:
    bool parked_state = true;
    bool left_parked = false;
    double steering = 0;
};
}
