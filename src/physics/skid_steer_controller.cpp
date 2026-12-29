#include "physics/skid_steer_controller.h"
#include "physics/vehicle_tire_grip.h"
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/StateRecorder.h>
#include <algorithm>
#include <cmath>

// NOTE: this file is compiled without RTTI on GCC/Clang like Jolt itself (see
// aowis_render_jolt.cmake); a class derived from a Jolt class with
// out-of-line virtual functions would otherwise need type information that
// the Jolt library does not contain.

namespace aowis::physics {
namespace {

class SkidSteerWheel final : public JPH::Wheel {
public:
    explicit SkidSteerWheel(const JPH::WheelSettings &settings) : JPH::Wheel(settings) {}

    void prepare(const JPH::Body &vehicle)
    {
        this->max_longitudinal_grip = 0.0f;
        this->max_lateral_grip = 0.0f;
        if (this->mContactBody == nullptr) return;
        this->max_longitudinal_grip = vehicleCombinedGrip(VehicleTireGrip, this->mContactBody->GetFriction());
        this->max_lateral_grip = VehicleSideGripRatio * this->max_longitudinal_grip;
        this->longitudinal_mobility = mobility(vehicle, this->mContactLongitudinal);
        this->lateral_mobility = mobility(vehicle, this->mContactLateral);
    }
    bool touching() const { return this->mContactBody != nullptr; }

    float max_longitudinal_grip = 0.0f;
    float max_lateral_grip = 0.0f;
    float longitudinal_mobility = 0.0f; // velocity change per unit impulse
    float lateral_mobility = 0.0f;

private:
    float mobility(const JPH::Body &vehicle, JPH::Vec3Arg axis) const
    {
        float result = mobilityOf(vehicle, axis);
        if (this->mContactBody->IsDynamic())
            result += mobilityOf(*this->mContactBody, axis);
        return result;
    }
    float mobilityOf(const JPH::Body &body, JPH::Vec3Arg axis) const
    {
        const JPH::Vec3 arm(this->mContactPosition - body.GetCenterOfMassPosition());
        const JPH::Vec3 turning = arm.Cross(axis);
        return body.GetMotionProperties()->GetInverseMass() +
            turning.Dot(body.GetInverseInertia().Multiply3x3(turning));
    }
};

// Move an accumulated friction impulse by delta without exceeding its limit;
// returns the change that may actually be applied.
float limitedChange(float &accumulated, float delta, float limit)
{
    const float previous = accumulated;
    accumulated = std::clamp(previous + delta, -limit, limit);
    return accumulated - previous;
}

}

SkidSteerControllerSettings::SkidSteerControllerSettings(const SkidSteerParameters &parameters)
    : parameters(parameters)
{
}

JPH::VehicleController *SkidSteerControllerSettings::ConstructController(JPH::VehicleConstraint &constraint) const
{
    return new SkidSteerController(constraint, this->parameters);
}

void SkidSteerControllerSettings::SaveBinaryState(JPH::StreamOut &stream) const
{
    stream.Write(this->parameters);
}

void SkidSteerControllerSettings::RestoreBinaryState(JPH::StreamIn &stream)
{
    stream.Read(this->parameters);
}

SkidSteerController::SkidSteerController(JPH::VehicleConstraint &constraint, const SkidSteerParameters &parameters)
    : JPH::VehicleController(constraint), parameters(parameters)
{
}

JPH::Ref<JPH::VehicleControllerSettings> SkidSteerController::GetSettings() const
{
    return new SkidSteerControllerSettings(this->parameters);
}

JPH::Wheel *SkidSteerController::ConstructWheel(const JPH::WheelSettings &settings) const
{
    return new SkidSteerWheel(settings);
}

void SkidSteerController::PreCollide(float, JPH::PhysicsSystem &)
{
}

void SkidSteerController::PostCollide(float seconds, JPH::PhysicsSystem &)
{
    const JPH::Body &vehicle = *this->mConstraint.GetVehicleBody();
    for (JPH::Wheel *base : this->mConstraint.GetWheels()) {
        SkidSteerWheel *wheel = static_cast<SkidSteerWheel *>(base);
        constexpr float turn = 2.0f * JPH::JPH_PI;
        wheel->SetRotationAngle(std::fmod(wheel->GetRotationAngle() + wheel->GetAngularVelocity() * seconds, turn));
        wheel->prepare(vehicle);
    }
    this->drag_impulse = 0.0f;
    this->clutch_impulse = {};
    this->brake_impulse = {};

    // Engine: limited by low-gear force at low speed and by its power above.
    // The governor closes the throttle over the last tenth of the range.
    if (this->levers.throttle > 0.0f && this->levers.maxSpeedMps > 0.0f) {
        const float speed = this->driveline_speed * this->levers.direction;
        const float force = std::min(this->parameters.maxDriveForceN,
            this->levers.enginePower * this->parameters.drivePowerW / std::max(speed, 0.5f));
        const float governor = std::clamp((this->levers.maxSpeedMps - speed) /
            (0.1f * this->levers.maxSpeedMps), 0.0f, 1.0f);
        this->driveline_speed += this->levers.direction * this->levers.throttle * governor * force *
            seconds / this->parameters.drivelineInertiaKg;
    }
}

// Engine drag, the two steering clutches and the two brakes are all friction
// elements: each removes a speed difference, up to the force it can carry.
void SkidSteerController::solveDriveline(float seconds)
{
    const float drivelineMass = this->parameters.drivelineInertiaKg;
    const float sideMass = this->parameters.sideInertiaKg;
    const float dragLimit = (1.0f - this->levers.throttle) * this->parameters.engineDragN * seconds;
    this->driveline_speed += limitedChange(this->drag_impulse, -this->driveline_speed * drivelineMass, dragLimit)
        / drivelineMass;

    const std::array<float, 2> clutch{this->levers.leftClutch, this->levers.rightClutch};
    const std::array<float, 2> brake{this->levers.leftBrake, this->levers.rightBrake};
    const JPH::Wheels &wheels = this->mConstraint.GetWheels();
    for (std::size_t side = 0; side < 2; ++side) {
        const float coupled = drivelineMass * sideMass / (drivelineMass + sideMass);
        const float transfer = limitedChange(this->clutch_impulse[side],
            (this->driveline_speed - this->side_speed[side]) * coupled,
            clutch[side] * this->parameters.clutchForceN * seconds);
        this->driveline_speed -= transfer / drivelineMass;
        this->side_speed[side] += transfer / sideMass;

        float load = 0.0f;
        for (std::size_t i = side; i < wheels.size(); i += 2)
            if (static_cast<const SkidSteerWheel *>(wheels[i])->touching())
                load += wheels[i]->GetSuspensionLambda();
        const float brakeLimit = brake[side] * this->parameters.brakeForceN * seconds +
            this->parameters.rollingResistance * std::max(0.0f, load);
        this->side_speed[side] += limitedChange(this->brake_impulse[side],
            -this->side_speed[side] * sideMass, brakeLimit) / sideMass;
    }
}

void SkidSteerController::updateWheelSpeeds()
{
    JPH::Wheels &wheels = this->mConstraint.GetWheels();
    for (std::size_t i = 0; i < wheels.size(); ++i)
        wheels[i]->SetAngularVelocity(this->side_speed[i % 2] / wheels[i]->GetSettings()->mRadius);
}

bool SkidSteerController::SolveLongitudinalAndLateralConstraints(float seconds)
{
    // The wheels are light compared to the chassis, so force only reaches
    // the ground after several exchanges between driveline and tires. Four
    // wheels are cheap: iterate here instead of raising the world's count.
    constexpr int sweeps = 6;
    bool applied = false;
    const JPH::Body &vehicle = *this->mConstraint.GetVehicleBody();
    JPH::Wheels &wheels = this->mConstraint.GetWheels();
    for (int sweep = 0; sweep < sweeps; ++sweep) {
        solveDriveline(seconds);
        for (std::size_t i = 0; i < wheels.size(); ++i) {
            SkidSteerWheel *wheel = static_cast<SkidSteerWheel *>(wheels[i]);
            if (!wheel->touching()) continue;
            const float load = std::max(0.0f, wheel->GetSuspensionLambda());
            const float longitudinalLimit = wheel->max_longitudinal_grip * load;
            const float lateralLimit = wheel->max_lateral_grip * load;
            const float previousLongitudinal = wheel->GetLongitudinalLambda();
            TireImpulse impulse;
            if (longitudinalLimit > 0.0f) {
                float &treadSpeed = this->side_speed[i % 2];
                const JPH::Vec3 velocity = vehicle.GetPointVelocity(wheel->GetContactPosition())
                    - wheel->GetContactPointVelocity();
                const float forwards = velocity.Dot(wheel->GetContactLongitudinal());
                const float sideways = velocity.Dot(wheel->GetContactLateral());
                // Soft tire: the force is proportional to slip until the
                // peak. This vanishes at standstill, so parking is rigid.
                const float rolling = std::max(std::hypot(forwards, sideways), std::abs(treadSpeed));
                const float longitudinalSoftness = VehiclePeakSlip * rolling / longitudinalLimit;
                const float lateralSoftness = VehiclePeakSideSlip * rolling / lateralLimit;
                const float lateral = wheel->GetLateralLambda();
                impulse.longitudinal = previousLongitudinal +
                    (treadSpeed - forwards - longitudinalSoftness * previousLongitudinal) /
                    (wheel->longitudinal_mobility + 1.0f / this->parameters.sideInertiaKg + longitudinalSoftness);
                impulse.lateral = lateral + (-sideways - lateralSoftness * lateral) /
                    (wheel->lateral_mobility + lateralSoftness);
                impulse = vehicleLimitTireImpulse(impulse, longitudinalLimit, lateralLimit);
                treadSpeed -= (impulse.longitudinal - previousLongitudinal) / this->parameters.sideInertiaKg;
            }
            // Equal limits make Jolt apply exactly this accumulated impulse.
            applied |= wheel->SolveLongitudinalConstraintPart(this->mConstraint,
                impulse.longitudinal, impulse.longitudinal);
            applied |= wheel->SolveLateralConstraintPart(this->mConstraint, impulse.lateral, impulse.lateral);
        }
    }
    updateWheelSpeeds();
    return applied;
}

void SkidSteerController::SaveState(JPH::StateRecorder &stream) const
{
    stream.Write(this->levers);
    stream.Write(this->allow_sleep);
    stream.Write(this->driveline_speed);
    stream.Write(this->side_speed);
}

void SkidSteerController::RestoreState(JPH::StateRecorder &stream)
{
    stream.Read(this->levers);
    stream.Read(this->allow_sleep);
    stream.Read(this->driveline_speed);
    stream.Read(this->side_speed);
}

#ifdef JPH_DEBUG_RENDERER
void SkidSteerController::Draw(JPH::DebugRenderer *) const
{
}
#endif

}
