#pragma once

#include "physics/vehicle_skid_steer.h"
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/VehicleController.h>
#include <array>

namespace aowis::physics {

// Everything is expressed at the tire tread: speeds in m/s, forces in N and
// rotating inertia as the equivalent mass in kg. Gear ratios are thereby
// already included. Provisional values, not a measured SHERP driveline.
struct SkidSteerParameters {
    float sideInertiaKg = 75.0f;       // two chained wheels of one side
    float drivelineInertiaKg = 280.0f; // engine and gearbox, up to the clutches
    float maxDriveForceN = 8000.0f;    // low gear
    float drivePowerW = 26000.0f;      // 44 hp engine less driveline losses
    float clutchForceN = 7500.0f;      // capacity of one closed steering clutch
    float brakeForceN = 7300.0f;       // one side, fully applied
    float engineDragN = 1100.0f;       // closed throttle
    float rollingResistance = 0.04f;   // fraction of the wheel load
};

// Jolt vehicle controller for a wheeled skid-steer with steering clutches
// and brakes. Unlike Jolt's TrackedVehicleController it does not force a
// speed ratio between the sides: each side has its own speed and is driven
// only through its own clutch, so a slowed inside side cannot push its
// energy into the outside side. Wheels 0/2 are left, 1/3 are right.
class SkidSteerControllerSettings final : public JPH::VehicleControllerSettings {
public:
    explicit SkidSteerControllerSettings(const SkidSteerParameters &parameters);
    JPH::VehicleController *ConstructController(JPH::VehicleConstraint &constraint) const override;
    void SaveBinaryState(JPH::StreamOut &stream) const override;
    void RestoreBinaryState(JPH::StreamIn &stream) override;

private:
    SkidSteerParameters parameters;
};

class SkidSteerController final : public JPH::VehicleController {
public:
    SkidSteerController(JPH::VehicleConstraint &constraint, const SkidSteerParameters &parameters);

    void setLevers(const VehicleLevers &levers) { this->levers = levers; }
    const VehicleLevers &currentLevers() const { return this->levers; }
    void setAllowSleep(bool allow) { this->allow_sleep = allow; }
    // Signed tread speeds; positive drives the vehicle forwards.
    float drivelineSpeed() const { return this->driveline_speed; }
    float sideSpeed(std::size_t side) const { return this->side_speed[side]; }

    JPH::Ref<JPH::VehicleControllerSettings> GetSettings() const override;

protected:
    JPH::Wheel *ConstructWheel(const JPH::WheelSettings &settings) const override;
    bool AllowSleep() const override { return this->allow_sleep; }
    void PreCollide(float seconds, JPH::PhysicsSystem &system) override;
    void PostCollide(float seconds, JPH::PhysicsSystem &system) override;
    bool SolveLongitudinalAndLateralConstraints(float seconds) override;
    void SaveState(JPH::StateRecorder &stream) const override;
    void RestoreState(JPH::StateRecorder &stream) override;
#ifdef JPH_DEBUG_RENDERER
    void Draw(JPH::DebugRenderer *renderer) const override;
#endif

private:
    void solveDriveline(float seconds);
    void updateWheelSpeeds();

    SkidSteerParameters parameters;
    VehicleLevers levers;
    bool allow_sleep = true;
    float driveline_speed = 0.0f;
    std::array<float, 2> side_speed{};
    // Impulses accumulated over the solver iterations of one step, each
    // limited by what the clutch, brake or engine drag can transmit.
    float drag_impulse = 0.0f;
    std::array<float, 2> clutch_impulse{};
    std::array<float, 2> brake_impulse{};
};

}
