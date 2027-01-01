#include "physics_world.h"
#include "vehicle_tire_grip.h"
#include "skid_steer_controller.h"
#include "motorbike_rider.h"
#include "buggy_driver.h"
#include "jolt_runtime.h"
#include "ragdoll_filter.h"
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Math/Mat44.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Body/BodyLockMulti.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/MotorcycleController.h>
#include <Jolt/Physics/Vehicle/WheeledVehicleController.h>
#include <Jolt/Physics/Vehicle/VehicleCollisionTester.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <map>
#include <set>
#include <optional>
#include <functional>
#include <unordered_map>
#include <utility>
#include <numbers>

namespace aowis::physics {
namespace {
constexpr JPH::ObjectLayer CharacterObstacleLayer = 2;
constexpr JPH::ObjectLayer RagdollLayer = 3;
// Of no body: for queries by wheels and cameras, which nobody on the ground is
// in the way of.
constexpr JPH::ObjectLayer SolidQueryLayer = 4;
bool layersMeet(JPH::ObjectLayer a, JPH::ObjectLayer b) {
    if (a == CharacterObstacleLayer || b == CharacterObstacleLayer) return false;
    if ((a == SolidQueryLayer && b == RagdollLayer) || (a == RagdollLayer && b == SolidQueryLayer)) return false;
    return a != 0 || b != 0;
}
// What stops somebody on his feet.
class WalkingFilter final : public JPH::ObjectLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer layer) const override { return layer != RagdollLayer; }
};
class Layers final : public JPH::BroadPhaseLayerInterface {
public:
    JPH::uint GetNumBroadPhaseLayers() const override { return 4; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override { return JPH::BroadPhaseLayer(static_cast<JPH::uint8>(layer)); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char *GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override { return layer == JPH::BroadPhaseLayer(0) ? "Static" :
        (layer == JPH::BroadPhaseLayer(1) ? "Dynamic" : layer == JPH::BroadPhaseLayer(2) ? "Character only" : "Ragdolls"); }
#endif
};
class Broad final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::BroadPhaseLayer b) const override { return layersMeet(a, b.GetValue()); }
};
class Pair final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override { return layersMeet(a, b); }
};
bool valid(Vector v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z) && std::abs(v.x) < 1e6 && std::abs(v.y) < 1e6 && std::abs(v.z) < 1e6; }
}
// Marks the bodies of addTerrainMesh().
constexpr JPH::uint64 TerrainUserData = 1;
struct World::Impl {
    JoltRuntime runtime;
    Layers layers;
    Broad broad;
    Pair pair;
    JPH::TempAllocatorImpl allocator{16 * 1024 * 1024};
    JPH::JobSystemSingleThreaded jobs{JPH::cMaxPhysicsJobs};
    JPH::PhysicsSystem system;
    std::unordered_map<Body, JPH::BodyID> bodies;
    // Constraints refer to their chassis bodies and are also registered
    // step listeners; detach both before removing/destroying a body.
    struct CharacterRecord {
        JPH::Ref<JPH::CharacterVirtual> body;
        Vector previousFeet; // before the last step
        Vector desiredVelocity;
        Vector actualVelocity;
        double radius = 0;
        double height = 0;
        bool jumpPending = false;
        bool contactsDirty = false;
        std::set<Character> close; // see awayFromClose()
    };
    struct VehicleRecord {
        JPH::Ref<JPH::VehicleConstraint> constraint;
        VehicleDriverInput requested;
        VehicleDriver driver;
        double trackWidthM = 0;
        bool motorcycle = false;
        bool buggy = false;
        BuggyDriver buggyDriver;
        std::optional<JPH::RVec3> standsAt; // held there by the handbrake
        bool handbrakeOn = false; // left by its driver, until somebody drives it again
        MotorbikeRider rider;
        double wheelbaseM = 1.6;
        double massCentreHeightM = 0.7; // above the ground, standing upright
        std::size_t wheelCount() const { return this->motorcycle ? 2 : 4; }
        std::array<WheelCollisionShape, 4> wheels;
        std::array<JPH::BodyID, 4> wheelProxies{};
        JPH::BodyID fenderProxy;
        // Motorcycle: on its wheels, or lying with all its solid parts.
        JPH::RefConst<JPH::Shape> ridden, fallen;
        bool crashed = false;
        JPH::Vec3 shock = JPH::Vec3::sZero(); // sudden changes of speed of the last moment
        JPH::Vec3 before = JPH::Vec3::sZero(); // the speed it had then
        VehicleCrash crash;
        std::array<float, 2> spin{};
        struct Raise {
            JPH::RVec3 from, to;
            JPH::Quat turnFrom, turnTo;
            double elapsed = 0, seconds = 1;
        };
        std::optional<Raise> raise;
    };
    std::unordered_map<Body, VehicleRecord> vehicles;
    bool vehicleContactsDirty = false;
    static JPH::Vec3 vector(Vector v) {
        return JPH::Vec3(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z));
    }
    void syncVehicleProxies(Body handle, VehicleRecord &vehicle, bool nominal = false) {
        JPH::BodyInterface &interface = this->system.GetBodyInterface();
        JPH::RVec3 origin;
        JPH::Quat rotation;
        interface.GetPositionAndRotation(this->bodies.at(handle), origin, rotation);
        // Jolt cylinders use the Y axis; the tires' axle is along body X.
        const JPH::Quat axle = rotation * JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -1.57079632679f);
        for (std::size_t i = 0; i < vehicle.wheelCount(); ++i) {
            const WheelCollisionShape &wheel = vehicle.wheels[i];
            Vector center = wheel.center;
            if (!nominal) {
                const aowis::physics::WheelSuspensionGeometry suspension = vehicleWheelSuspension(wheel.radius,vehicle.buggy);
                const double length = vehicle.constraint->GetWheel(static_cast<JPH::uint>(i))->GetSuspensionLength();
                if (std::isfinite(length))
                    center.y += suspension.nominalLength - std::clamp(length, suspension.minLength, suspension.maxLength);
            }
            const JPH::Quat wheelAxle = vehicle.motorcycle && i == 0
                ? rotation * JPH::Quat::sRotation(JPH::Vec3(0,.902f,.431f).Normalized(),
                    vehicle.constraint->GetWheel(0)->GetSteerAngle())
                    * JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -1.57079632679f)
                : vehicle.buggy && i < 2
                    ? rotation * JPH::Quat::sRotation(JPH::Vec3::sAxisY(),
                        vehicle.constraint->GetWheel(static_cast<JPH::uint>(i))->GetSteerAngle())
                        * JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -1.57079632679f)
                    : axle;
            interface.SetPositionAndRotation(vehicle.wheelProxies[i], origin + rotation * vector(center),
                                             wheelAxle, JPH::EActivation::DontActivate);
        }
        if (!vehicle.fenderProxy.IsInvalid())
            interface.SetPositionAndRotation(vehicle.fenderProxy, origin, rotation, JPH::EActivation::DontActivate);
    }
    void detachVehicle(Body handle) {
        const std::unordered_map<Body, VehicleRecord>::iterator it = this->vehicles.find(handle);
        if (it == this->vehicles.end()) return;
        if (!it->second.crashed) {
            this->system.RemoveStepListener(it->second.constraint.GetPtr());
            this->system.RemoveConstraint(it->second.constraint.GetPtr());
        }
        JPH::BodyInterface &interface = this->system.GetBodyInterface();
        for (const JPH::BodyID &proxy : it->second.wheelProxies) {
            if (proxy.IsInvalid()) continue;
            interface.RemoveBody(proxy);
            interface.DestroyBody(proxy);
        }
        if (!it->second.fenderProxy.IsInvalid()) {
            interface.RemoveBody(it->second.fenderProxy);
            interface.DestroyBody(it->second.fenderProxy);
        }
        this->vehicles.erase(it);
    }
    void wakeVehiclesAfterGeometryChange() {
        if (!this->vehicleContactsDirty) return;
        JPH::BodyInterface &interface = this->system.GetBodyInterface();
        for (const std::pair<const Body, VehicleRecord> &entry : this->vehicles)
            interface.ActivateBody(this->bodies.at(entry.first));
        this->vehicleContactsDirty = false;
    }
    static SkidSteerController &controllerOf(const VehicleRecord &vehicle) {
        return *static_cast<SkidSteerController *>(vehicle.constraint->GetController());
    }
    static JPH::MotorcycleController &motorcycleOf(const VehicleRecord &vehicle) {
        return *static_cast<JPH::MotorcycleController *>(vehicle.constraint->GetController());
    }
    // One fixed step of the virtual rider: controls plus his balancing.
    void advanceMotorbikeRider(Body handle, VehicleRecord &vehicle, double seconds) {
        const JPH::BodyID id = this->bodies.at(handle);
        JPH::BodyInterface &interface = this->system.GetBodyInterface();
        // A sleeping parked bike stays exactly where it stands.
        if (vehicle.rider.parked() && vehicleDriverIdle(vehicle.requested) && !interface.IsActive(id)) return;
        JPH::RVec3 position;
        JPH::Quat rotation;
        JPH::Vec3 linear, angular;
        interface.GetPositionAndRotation(id, position, rotation);
        interface.GetLinearAndAngularVelocity(id, linear, angular);
        const JPH::Vec3 right = rotation * JPH::Vec3::sAxisX();
        const JPH::Vec3 up = rotation * JPH::Vec3::sAxisY();
        const JPH::Vec3 forward = -(rotation * JPH::Vec3::sAxisZ());
        const JPH::Wheel &front = *vehicle.constraint->GetWheel(0);
        const JPH::Wheel &rear = *vehicle.constraint->GetWheel(1);
        MotorbikeMotion motion;
        motion.forwardMps = linear.Dot(forward);
        motion.leanRad = std::atan2(-right.GetY(), up.GetY());
        motion.leanRateRadPerSec = angular.Dot(forward);
        motion.yawRightRadPerSec = -angular.GetY();
        motion.rearTreadMps = rear.GetAngularVelocity() * rear.GetSettings()->mRadius;
        motion.wheelbaseM = vehicle.wheelbaseM;
        motion.casterCos = front.GetSettings()->mSteeringAxis.GetY();
        motion.grounded = front.HasContact() || rear.HasContact();
        motion.frontLifted = !front.HasContact() && rear.HasContact();
        motion.rearLifted = front.HasContact() && !rear.HasContact();
        motion.frontSideMps = linear.Dot(right) + 0.5 * vehicle.wheelbaseM * motion.yawRightRadPerSec;
        const MotorbikeControls controls = vehicle.rider.advance(vehicle.requested, motion, seconds);

        JPH::MotorcycleController &controller = motorcycleOf(vehicle);
        controller.SetDriverInput(static_cast<float>(controls.throttle),
            static_cast<float>(controls.steerAngle / MotorbikeMaxSteerAngle),
            static_cast<float>(controls.brake), static_cast<float>(controls.hold));
        if (!vehicle.rider.parked()) interface.ActivateBody(id);

        double mass = 0.0, inertia = 0.0;
        {
            const JPH::BodyLockRead lock(this->system.GetBodyLockInterface(), id);
            if (!lock.Succeeded()) return;
            const JPH::Body &body = lock.GetBody();
            mass = 1.0 / body.GetMotionProperties()->GetInverseMass();
            inertia = 1.0 / std::max(1.0e-6f, forward.Dot(body.GetInverseInertia().Multiply3x3(forward)));
        }
        if ((!motion.grounded || motion.rearLifted) && motion.forwardMps > 4.0) {
            // Without its rear tire nothing keeps the bike pointing where it goes but the rider.
            constexpr double Align = 24.0, Calm = 9.0, Most = 10.0;
            const double slip = std::atan2(static_cast<double>(linear.Dot(right)), motion.forwardMps);
            const double yaw = std::clamp(Align * slip - Calm * motion.yawRightRadPerSec, -Most, Most);
            double upright = 0.0;
            {
                const JPH::BodyLockRead lock(this->system.GetBodyLockInterface(), id);
                if (!lock.Succeeded()) return;
                upright = 1.0 / std::max(1.0e-6f, up.Dot(lock.GetBody().GetInverseInertia().Multiply3x3(up)));
            }
            interface.AddTorque(id, up * static_cast<float>(-upright * yaw), JPH::EActivation::DontActivate);
        }
        if (!motion.grounded && vehicle.rider.parked()) {
            // Nobody on it: only calm the tumbling.
            interface.AddTorque(id, forward * static_cast<float>(-2.0 * inertia * motion.leanRateRadPerSec),
                JPH::EActivation::DontActivate);
            return;
        }
        if (!motion.grounded) {
            // Nothing to balance against in the air. With his body he brings the bike upright
            // and its nose to where it flies, so that it comes down on both wheels.
            constexpr double Rate = 5.0, MostRoll = 14.0, MostPitch = 8.0;
            const double roll = std::clamp(-Rate * Rate * motion.leanRad - 2.0 * Rate * motion.leanRateRadPerSec, -MostRoll, MostRoll);
            double across = 0.0, pitch = 0.0;
            if (linear.Length() > 5.0f) {
                const double wanted = std::asin(std::clamp(linear.GetY() / linear.Length(), -0.7f, 0.7f));
                const double has = std::asin(std::clamp(forward.GetY(), -1.0f, 1.0f));
                pitch = std::clamp(0.5 * Rate * Rate * (wanted - has) - 1.4 * Rate * static_cast<double>(angular.Dot(right)), -MostPitch, MostPitch);
                const JPH::BodyLockRead lock(this->system.GetBodyLockInterface(), id);
                if (!lock.Succeeded()) return;
                across = 1.0 / std::max(1.0e-6f, right.Dot(lock.GetBody().GetInverseInertia().Multiply3x3(right)));
            }
            interface.AddTorque(id, forward * static_cast<float>(inertia * roll) + right * static_cast<float>(across * pitch),
                JPH::EActivation::DontActivate);
            return;
        }
        // Lean about the tires' contact line, not the centre of mass: the
        // torque turns the body while the matching force carries its mass
        // sideways, so that the tires feel no extra side force. On top, make
        // up for whatever cornering and gravity leave unbalanced.
        const double height = vehicle.massCentreHeightM;
        const double cornering = std::clamp(motion.forwardMps * motion.yawRightRadPerSec, -12.0, 12.0);
        const double toppling = mass * height * (MotorbikeGravity * std::sin(motion.leanRad) -
            cornering * std::cos(motion.leanRad)) / (inertia + mass * height * height);
        // A stand is not as strong as somebody who balances.
        const double strongest = vehicle.rider.parked() ? 16.0 : 40.0;
        const double accel = std::clamp(controls.leanAccel - toppling, -strongest, strongest);
        JPH::Vec3 force = right * static_cast<float>(mass * height * accel);
        if (controls.pushing) {
            // Feet on the ground: firm enough for a moderate slope.
            const double push = std::clamp(8.0 * mass * (controls.pushForwards - motion.forwardMps), -900.0, 900.0);
            force += forward * static_cast<float>(push);
        }
        interface.AddForceAndTorque(id, force, forward * static_cast<float>(inertia * accel),
            JPH::EActivation::DontActivate);
    }
    static JPH::WheeledVehicleController &buggyOf(const VehicleRecord &vehicle) {
        return *static_cast<JPH::WheeledVehicleController *>(vehicle.constraint->GetController());
    }
    void advanceBuggyDriver(Body handle, VehicleRecord &vehicle, double seconds) {
        JPH::BodyInterface &interface = this->system.GetBodyInterface();
        const JPH::BodyID id = this->bodies.at(handle);
        if (vehicle.buggyDriver.parked() && vehicleDriverIdle(vehicle.requested) && !interface.IsActive(id)) return;
        JPH::RVec3 position;
        JPH::Quat rotation;
        interface.GetPositionAndRotation(id, position, rotation);
        const JPH::Vec3 velocity = interface.GetLinearVelocity(id);
        BuggyMotion motion;
        motion.speed = -velocity.Dot(rotation * JPH::Vec3::sAxisZ());
        const double sideways = velocity.Dot(rotation * JPH::Vec3::sAxisX());
        if (motion.speed > 0 && std::hypot(motion.speed,sideways) > 2.0) motion.slide = std::atan2(sideways,motion.speed);
        const BuggyControls controls = vehicle.buggyDriver.advance(vehicle.requested,motion,seconds);
        buggyOf(vehicle).SetDriverInput(controls.throttle,controls.steer,controls.brake,controls.hold);
        if (!vehicle.buggyDriver.parked()) interface.ActivateBody(id);
    }
    // One fixed step of the virtual driver: feel the motion, move the levers.
    void advanceVehicleDriver(Body handle, VehicleRecord &vehicle, double seconds) {
        if (vehicle.motorcycle) {
            advanceMotorbikeRider(handle, vehicle, seconds);
            return;
        }
        if (vehicle.buggy) {
            advanceBuggyDriver(handle, vehicle, seconds);
            return;
        }
        // Leave parked vehicles alone, so they can sleep.
        if (vehicle.driver.parked() && vehicleDriverIdle(vehicle.requested)) return;
        SkidSteerController &controller = controllerOf(vehicle);
        JPH::BodyInterface &interface = this->system.GetBodyInterface();
        const JPH::BodyID id = this->bodies.at(handle);
        JPH::RVec3 position;
        JPH::Quat rotation;
        JPH::Vec3 linear, angular;
        interface.GetPositionAndRotation(id, position, rotation);
        interface.GetLinearAndAngularVelocity(id, linear, angular);
        unsigned grounded = 0;
        for (JPH::uint i = 0; i < 4; ++i)
            if (vehicle.constraint->GetWheel(i)->HasContact()) ++grounded;
        VehicleMotion motion;
        motion.forwardMps = -linear.Dot(rotation * JPH::Vec3::sAxisZ());
        motion.yawRightRadPerSec = -angular.Dot(rotation * JPH::Vec3::sAxisY());
        motion.drivelineMps = controller.drivelineSpeed();
        motion.sideGravityMps2 = this->system.GetGravity().Dot(rotation * JPH::Vec3::sAxisX());
        motion.trackWidthM = vehicle.trackWidthM;
        motion.grounded = grounded >= 2;
        controller.setLevers(vehicle.driver.advance(vehicle.requested, motion, seconds));
        controller.setAllowSleep(vehicle.driver.holding());
        if (!vehicle.driver.holding()) interface.ActivateBody(id);
    }
    // The tyre models let a braked vehicle creep or slide off a slope. With
    // the handbrake on, and hardly moving, the wheels that touch the
    // ground hold it by friction alone.
    void holdParkedVehicle(Body handle, VehicleRecord &vehicle, double seconds) {
        JPH::BodyInterface &interface = this->system.GetBodyInterface();
        const JPH::BodyID id = this->bodies.at(handle);
        if (!vehicle.handbrakeOn) {
            vehicle.standsAt.reset();
            return;
        }
        if (!interface.IsActive(id)) return;
        JPH::Vec3 normal = JPH::Vec3::sZero();
        JPH::Vec3 ground = JPH::Vec3::sZero();
        unsigned touching = 0;
        for (std::size_t i = 0; i < vehicle.wheelCount(); ++i) {
            const JPH::Wheel &wheel = *vehicle.constraint->GetWheel(static_cast<JPH::uint>(i));
            if (!wheel.HasContact()) continue;
            normal += wheel.GetContactNormal();
            ground += wheel.GetContactPointVelocity();
            ++touching;
        }
        if (touching < (vehicle.motorcycle ? 1u : 2u) || normal.LengthSq() < .01f) return;
        normal = normal.Normalized();
        JPH::Vec3 moving = interface.GetLinearVelocity(id) - ground / static_cast<float>(touching);
        moving -= normal * moving.Dot(normal);
        if (moving.Length() > ParkedHoldMps) {
            vehicle.standsAt.reset();
            return;
        }
        const JPH::Vec3 gravity = this->system.GetGravity();
        const float pressing = -gravity.Dot(normal);
        if (pressing <= 0) return;
        const JPH::Vec3 downhill = gravity + normal * pressing;
        JPH::Vec3 wanted = -downhill - moving * static_cast<float>(.5 / seconds);
        // At rest it also keeps its place, unless it is pushed away.
        const JPH::RVec3 position = interface.GetPosition(id);
        JPH::Vec3 away = vehicle.standsAt ? JPH::Vec3(position - *vehicle.standsAt) : JPH::Vec3::sZero();
        away -= normal * away.Dot(normal);
        if (ground.LengthSq() > 1.0e-6f || away.Length() > .15f) vehicle.standsAt.reset();
        else if (vehicle.standsAt) wanted -= away * 60.0f;
        else if (moving.Length() < .15f) vehicle.standsAt = position;
        const float strongest = ParkedGrip * pressing;
        if (wanted.Length() > strongest) wanted *= strongest / wanted.Length();
        double mass = 0;
        {
            const JPH::BodyLockRead lock(this->system.GetBodyLockInterface(), id);
            if (!lock.Succeeded()) return;
            mass = 1.0 / lock.GetBody().GetMotionProperties()->GetInverseMass();
        }
        interface.AddForce(id, wanted * static_cast<float>(mass), JPH::EActivation::DontActivate);
    }
    static constexpr float ParkedHoldMps = 5.0f;
    static constexpr float ParkedGrip = 1.0f; // holds on 45 degrees
    void advanceVehicleDrivers(double seconds) {
        for (std::pair<const Body, VehicleRecord> &entry : this->vehicles) {
            if (entry.second.crashed) continue;
            advanceVehicleDriver(entry.first, entry.second, seconds);
            holdParkedVehicle(entry.first, entry.second, seconds);
        }
    }
    // --- Falling over ---------------------------------------------------
    static constexpr float CrashMps = 4.0f;
    // A landing may be harder: the springs and the rider's legs take it.
    static constexpr float CrashUpShare = 0.34f;
    static constexpr float CrashUpright = 0.56f;  // cosine of 56 degrees
    static constexpr float ParkedLean = 0.49f;    // 28 degrees: over the stand
    void crash(Body handle, VehicleRecord &vehicle, JPH::Vec3 before) {
        if (!vehicle.motorcycle || vehicle.crashed) return;
        const JPH::BodyID id = this->bodies.at(handle);
        JPH::BodyInterface &interface = this->system.GetBodyInterface();
        for (JPH::uint i = 0; i < 2; ++i)
            vehicle.spin[i] = vehicle.constraint->GetWheel(i)->GetAngularVelocity();
        this->system.RemoveStepListener(vehicle.constraint.GetPtr());
        this->system.RemoveConstraint(vehicle.constraint.GetPtr());
        vehicle.crashed = true;
        vehicle.requested = {};
        vehicle.rider.park();
        vehicle.standsAt.reset();
        vehicle.raise.reset();
        interface.SetShape(id, vehicle.fallen, false, JPH::EActivation::Activate);
        interface.SetFriction(id, 0.6f);
        const JPH::Vec3 after = interface.GetLinearVelocity(id);
        vehicle.crash = {{before.GetX(), before.GetY(), before.GetZ()}, {after.GetX(), after.GetY(), after.GetZ()}, false};
    }
    void watchMotorbikes(const std::vector<std::pair<Body, JPH::Vec3>> &velocities, float seconds) {
        const JPH::BodyInterface &interface = this->system.GetBodyInterface();
        for (const std::pair<Body, JPH::Vec3> &entry : velocities) {
            VehicleRecord &vehicle = this->vehicles.at(entry.first);
            const JPH::BodyID id = this->bodies.at(entry.first);
            const JPH::Vec3 up = interface.GetRotation(id) * JPH::Vec3::sAxisY();
            const float lean = std::atan2(-(interface.GetRotation(id) * JPH::Vec3::sAxisX()).GetY(), up.GetY());
            const JPH::Vec3 change = interface.GetLinearVelocity(id) - entry.second - this->system.GetGravity() * seconds;
            if (vehicle.shock.LengthSq() < 0.25f) vehicle.before = entry.second;
            vehicle.shock = 0.6f * vehicle.shock + (interface.IsActive(id) ? change : JPH::Vec3::sZero());
            const float upwards = vehicle.shock.Dot(up);
            const float hit = std::hypot((vehicle.shock - upwards * up).Length(), CrashUpShare * upwards);
            if (hit > CrashMps) crash(entry.first, vehicle, vehicle.before);
            else if (up.GetY() < CrashUpright || (vehicle.rider.parked() && std::abs(lean) > ParkedLean)) crash(entry.first, vehicle, entry.second);
        }
    }
    void advanceCrashed(Body handle, VehicleRecord &vehicle, double seconds) {
        for (JPH::uint i = 0; i < 2; ++i) {
            vehicle.spin[i] *= static_cast<float>(std::exp(-0.7 * seconds));
            if (std::abs(vehicle.spin[i]) < 0.1f) vehicle.spin[i] = 0.0f;
            JPH::Wheel &wheel = *vehicle.constraint->GetWheel(i);
            wheel.SetAngularVelocity(vehicle.spin[i]);
            wheel.SetRotationAngle(std::fmod(wheel.GetRotationAngle() + vehicle.spin[i] * static_cast<float>(seconds), 6.2831853f));
        }
        if (!vehicle.raise) return;
        VehicleRecord::Raise &raise = *vehicle.raise;
        raise.elapsed = std::min(raise.seconds, raise.elapsed + seconds);
        const float t = static_cast<float>(raise.elapsed / raise.seconds);
        const float share = t * t * (3.0f - 2.0f * t);
        JPH::BodyInterface &interface = this->system.GetBodyInterface();
        const JPH::BodyID id = this->bodies.at(handle);
        interface.SetPositionAndRotation(id, raise.from + JPH::Vec3(raise.to - raise.from) * share,
            raise.turnFrom.SLERP(raise.turnTo, share).Normalized(), JPH::EActivation::Activate);
        interface.SetLinearAndAngularVelocity(id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
        if (raise.elapsed < raise.seconds) return;
        interface.SetShape(id, vehicle.ridden, false, JPH::EActivation::Activate);
        interface.SetFriction(id, 0.8f);
        vehicle.raise.reset();
        vehicle.crashed = false;
        vehicle.crash = {};
        vehicle.shock = JPH::Vec3::sZero();
        this->system.AddConstraint(vehicle.constraint.GetPtr());
        this->system.AddStepListener(vehicle.constraint.GetPtr());
        parkVehicle(handle, vehicle);
    }

    // --- People hit by vehicles -----------------------------------------
    static constexpr float HitMps = 4.0f;
    std::vector<CharacterHit> hits;
    void findHits(float seconds) {
        const JPH::BodyInterface &interface = this->system.GetBodyInterface();
        for (const std::pair<const Body, VehicleRecord> &entry : this->vehicles) {
            const JPH::BodyID hull = this->bodies.at(entry.first);
            const JPH::Vec3 velocity = interface.GetLinearVelocity(hull);
            if (velocity.Length() < HitMps) continue;
            std::vector<JPH::BodyID> solid{hull};
            for (std::size_t i = 0; i < entry.second.wheelCount(); ++i) solid.push_back(entry.second.wheelProxies[i]);
            if (!entry.second.fenderProxy.IsInvalid()) solid.push_back(entry.second.fenderProxy);
            for (const std::pair<const Character, CharacterRecord> &who : this->characters) {
                const JPH::CharacterVirtual &body = *who.second.body;
                if (JPH::Vec3(body.GetPosition() - interface.GetPosition(hull)).Length() > 6.0f) continue;
                if (std::any_of(this->hits.begin(), this->hits.end(), [&who](const CharacterHit &hit) { return hit.character == who.first; }))
                    continue;
                const JPH::Vec3 middle(0.0f, 0.5f * static_cast<float>(who.second.height), 0.0f);
                const JPH::RVec3 at = body.GetPosition() + middle;
                JPH::CollideShapeSettings settings;
                // Where it is going to be in the next step.
                settings.mMaxSeparationDistance = velocity.Length() * seconds;
                for (const JPH::BodyID &part : solid) {
                    JPH::ClosestHitCollisionCollector<JPH::CollideShapeCollector> collector;
                    interface.GetTransformedShape(part).CollideShape(body.GetShape(), JPH::Vec3::sReplicate(1.0f),
                        JPH::RMat44::sTranslation(body.GetPosition()).PreTranslated(body.GetShape()->GetCenterOfMass()),
                        settings, at, collector);
                    if (!collector.HadHit()) continue;
                    const JPH::Vec3 speed = interface.GetPointVelocity(hull, at);
                    // Towards him, whichever side of the vehicle it is.
                    JPH::Vec3 towards(JPH::Vec3(at - interface.GetPosition(hull)));
                    towards.SetY(0.0f);
                    const JPH::Vec3 axis = collector.mHit.mPenetrationAxis;
                    JPH::Vec3 normal(axis.GetX(), 0.0f, axis.GetZ());
                    normal = normal.NormalizedOr(towards.NormalizedOr(JPH::Vec3::sAxisX()));
                    if (normal.Dot(towards) < 0.0f) normal = -normal;
                    if (speed.Dot(normal) < HitMps) continue;
                    const JPH::Vec3 own = body.GetLinearVelocity();
                    this->hits.push_back({who.first, entry.first, {own.GetX(), own.GetY(), own.GetZ()},
                                          {speed.GetX(), speed.GetY(), speed.GetZ()}});
                    break;
                }
            }
        }
    }

    // --- Ragdolls -------------------------------------------------------
    struct RagdollRecord {
        JPH::Ref<RagdollFilter> filter;
        std::vector<JPH::BodyID> parts;
        std::vector<JPH::Ref<JPH::Constraint>> joints;
        std::vector<std::pair<JPH::RVec3, JPH::Quat>> previous; // before the last step
        Body through = 0;
        double inside = 0; // seconds spent in it
    };
    std::map<Ragdoll, RagdollRecord> ragdolls;
    void removeRagdoll(RagdollRecord &record) {
        JPH::BodyInterface &interface = this->system.GetBodyInterface();
        for (const JPH::Ref<JPH::Constraint> &joint : record.joints) this->system.RemoveConstraint(joint);
        for (const JPH::BodyID &part : record.parts) {
            interface.RemoveBody(part);
            interface.DestroyBody(part);
        }
    }
    void leaveVehicle(RagdollRecord &record, double seconds) {
        constexpr double LongestS = 1.5;
        if (record.through == 0) return;
        const JPH::BodyInterface &interface = this->system.GetBodyInterface();
        const std::unordered_map<Body, JPH::BodyID>::const_iterator vehicle = this->bodies.find(record.through);
        record.inside += seconds;
        if (vehicle != this->bodies.end() && record.inside < LongestS) {
            const JPH::TransformedShape hull = interface.GetTransformedShape(vehicle->second);
            for (const JPH::BodyID &part : record.parts) {
                const JPH::TransformedShape own = interface.GetTransformedShape(part);
                JPH::AnyHitCollisionCollector<JPH::CollideShapeCollector> collector;
                hull.CollideShape(own.mShape, JPH::Vec3::sReplicate(1.0f), own.GetCenterOfMassTransform(), {}, own.mShapePositionCOM, collector);
                if (collector.HadHit()) return;
            }
        }
        record.through = 0;
        record.filter->setThrough(JPH::CollisionGroup::cInvalidGroup);
        // Forget that they did not collide before.
        JPH::BodyInterface &changing = this->system.GetBodyInterface();
        for (const JPH::BodyID &part : record.parts) changing.InvalidateContactCache(part);
    }

    void parkVehicle(Body handle, VehicleRecord &vehicle) {
        if (vehicle.crashed) return;
        vehicle.handbrakeOn = true;
        if (vehicle.motorcycle)
        {
            const bool wasParked = vehicle.rider.parked();
            vehicle.requested = {};
            vehicle.rider.park();
            motorcycleOf(vehicle).SetDriverInput(0,0,1,1);
            if (!wasParked) this->system.GetBodyInterface().ActivateBody(this->bodies.at(handle));
            return;
        }
        if (vehicle.buggy) {
            const bool wasParked = vehicle.buggyDriver.parked();
            vehicle.requested = {};
            vehicle.buggyDriver.park();
            buggyOf(vehicle).SetDriverInput(0,0,1,1);
            if (!wasParked) this->system.GetBodyInterface().ActivateBody(this->bodies.at(handle));
            return;
        }
        const bool wasParked = vehicle.driver.parked();
        vehicle.requested = {};
        vehicle.driver.park();
        SkidSteerController &controller = controllerOf(vehicle);
        controller.setLevers({});
        controller.setAllowSleep(true);
        if (!wasParked) this->system.GetBodyInterface().ActivateBody(this->bodies.at(handle));
    }
    std::map<Character, CharacterRecord> characters;
    JPH::CharacterVsCharacterCollisionSimple betweenCharacters;
    WalkingFilter walkingFilter;
    JPH::CharacterVsCharacterCollisionSimple apartCharacters; // from the one who moves
    void dirtyCharacterContacts() {
        for (std::pair<const Character, CharacterRecord> &entry : this->characters) entry.second.contactsDirty = true;
    }
    Body next = 1;
    double accumulator = 0;
    Impl() {
        this->system.Init(4096, 0, 8192, 8192, this->layers, this->broad, this->pair);
        this->system.SetGravity(JPH::Vec3(0, -9.81f, 0));
    }
    void refreshCharacterContacts(CharacterRecord &record) {
        record.body->RefreshContacts(JPH::BroadPhaseLayerFilter(),
                                         this->walkingFilter,
                                         JPH::BodyFilter(), JPH::ShapeFilter(), this->allocator);
        record.contactsDirty = false;
    }
    // People may stand closer to each other than their capsules are wide. They
    // are not thrown apart then, but can only go where they get no closer.
    JPH::Vec3 awayFromClose(CharacterRecord &record) {
        // Until they are clear of each other, or parting ends with a push.
        constexpr double Closer = -0.02, Clear = 0.03;
        JPH::Vec3 velocity(static_cast<float>(record.desiredVelocity.x), 0, static_cast<float>(record.desiredVelocity.z));
        const JPH::RVec3 own = record.body->GetPosition();
        this->apartCharacters.mCharacters.clear();
        for (const std::pair<const Character, CharacterRecord> &entry : this->characters) {
            const CharacterRecord &other = entry.second;
            if (&other == &record) continue;
            const JPH::RVec3 at = other.body->GetPosition();
            const JPH::Vec3 towards(static_cast<float>(at.GetX() - own.GetX()), 0, static_cast<float>(at.GetZ() - own.GetZ()));
            const double higher = static_cast<double>(at.GetY() - own.GetY());
            if (static_cast<double>(towards.Length()) >= record.radius + other.radius + (record.close.contains(entry.first) ? Clear : Closer)
                || higher >= record.height - record.radius || -higher >= other.height - other.radius) {
                this->apartCharacters.Add(other.body);
                record.close.erase(entry.first);
                continue;
            }
            record.close.insert(entry.first);
            const JPH::Vec3 direction = towards.NormalizedOr(JPH::Vec3::sZero());
            velocity -= std::max(0.0f, velocity.Dot(direction)) * direction;
        }
        return velocity;
    }
    void advanceCharacter(CharacterRecord &record, float seconds) {
        // Who does not want to move is not pushed either; whoever walks into him stops.
        const bool wants = std::hypot(record.desiredVelocity.x, record.desiredVelocity.z) > 1e-3;
        record.body->SetCharacterVsCharacterCollision(wants ? &this->apartCharacters : nullptr);
        const JPH::Vec3 horizontal = wants ? awayFromClose(record) : JPH::Vec3::sZero();
        // Streaming terrain may have replaced the body that supported us.
        if (record.contactsDirty) refreshCharacterContacts(record);
        record.body->UpdateGroundVelocity();
        const JPH::Vec3 gravity = this->system.GetGravity();
        const JPH::Vec3 current = record.body->GetLinearVelocity();
        const JPH::Vec3 groundVelocity = record.body->GetGroundVelocity();
        const bool supported = record.body->GetGroundState() == JPH::CharacterBase::EGroundState::OnGround
                               && current.GetY() <= groundVelocity.GetY() + 0.1f;
        JPH::Vec3 baseVelocity = supported ? groundVelocity : JPH::Vec3(0, current.GetY(), 0);
        if (record.jumpPending && supported)
            baseVelocity += JPH::Vec3(0, 4.5f, 0);
        record.jumpPending = false;
        record.body->SetLinearVelocity(record.body->CancelVelocityTowardsSteepSlopes(horizontal)
                                           + baseVelocity + gravity * seconds);
        const JPH::RVec3 previous = record.body->GetPosition();
        record.previousFeet = {previous.GetX(), previous.GetY(), previous.GetZ()};
        const JPH::CharacterVirtual::ExtendedUpdateSettings settings;
        record.body->ExtendedUpdate(seconds, gravity, settings,
                                        JPH::BroadPhaseLayerFilter(),
                                        this->walkingFilter,
                                        JPH::BodyFilter(), JPH::ShapeFilter(), this->allocator);
        const JPH::RVec3 currentPosition = record.body->GetPosition();
        record.actualVelocity = {(currentPosition.GetX() - previous.GetX()) / seconds,
                                        (currentPosition.GetY() - previous.GetY()) / seconds,
                                        (currentPosition.GetZ() - previous.GetZ()) / seconds};
    }
    Body addDynamicBody(const JPH::Shape *shape, const BodyState &initial, double massKg);
    ~Impl() {
        this->betweenCharacters.mCharacters.clear();
        this->apartCharacters.mCharacters.clear();
        this->characters.clear();
        for (std::pair<const Ragdoll, RagdollRecord> &entry : this->ragdolls) removeRagdoll(entry.second);
        this->ragdolls.clear();
        while (!this->vehicles.empty()) detachVehicle(this->vehicles.begin()->first);
        JPH::BodyInterface &interface = this->system.GetBodyInterface();
        for (const std::pair<const Body, JPH::BodyID> &entry : this->bodies) { interface.RemoveBody(entry.second); interface.DestroyBody(entry.second); }
    }
};
World::World() : impl(std::make_unique<Impl>()) {}
World::~World() = default;
World::Body World::addBox(Vector center, Vector halfExtent, bool dynamic, double yawRadians) {
    if (!valid(center) || !valid(halfExtent) || !std::isfinite(yawRadians) ||
        std::min({halfExtent.x, halfExtent.y, halfExtent.z}) < 0.001) return 0;
    const JPH::Vec3 extent(static_cast<float>(halfExtent.x), static_cast<float>(halfExtent.y), static_cast<float>(halfExtent.z));
    const JPH::Quat rotation = JPH::Quat::sRotation(JPH::Vec3::sAxisY(),
        static_cast<float>(std::remainder(yawRadians, 6.2831853071795864769)));
    JPH::BodyCreationSettings settings(new JPH::BoxShape(extent, std::min(0.05f, 0.5f * std::min({extent.GetX(), extent.GetY(), extent.GetZ()}))), JPH::RVec3(center.x, center.y, center.z), rotation, dynamic ? JPH::EMotionType::Dynamic : JPH::EMotionType::Static, dynamic ? 1 : 0);
    if (!dynamic) settings.mFriction = VehicleGroundFriction;
    JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    const JPH::BodyID id = interface.CreateAndAddBody(settings, dynamic ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
    if (id.IsInvalid()) return 0;
    const Body handle = this->impl->next++;
    this->impl->bodies.emplace(handle, id);
    this->impl->dirtyCharacterContacts();
    this->impl->vehicleContactsDirty = true;
    return handle;
}
World::Body World::Impl::addDynamicBody(const JPH::Shape *shape, const BodyState &initial, double massKg) {
    if (!valid(initial.center) || !valid(initial.axisX) || !valid(initial.axisY) || !valid(initial.axisZ) ||
        !valid(initial.linearVelocity) || !valid(initial.angularVelocity) ||
        std::hypot(initial.linearVelocity.x, initial.linearVelocity.y, initial.linearVelocity.z) > 50.01 ||
        std::hypot(initial.angularVelocity.x, initial.angularVelocity.y, initial.angularVelocity.z) > 20.01 ||
        !std::isfinite(massKg) || massKg < 0.1 || massKg > 1e6) return 0;

    JPH::Vec3 (*const vec3)(Vector) = [](Vector v) {
        return JPH::Vec3(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z));
    };
    const JPH::Vec3 x = vec3(initial.axisX), y = vec3(initial.axisY), z = vec3(initial.axisZ);
    // Reject malformed/reflected axes before constructing a quaternion.
    if (std::abs(x.LengthSq() - 1.0f) > 0.001f || std::abs(y.LengthSq() - 1.0f) > 0.001f ||
        std::abs(z.LengthSq() - 1.0f) > 0.001f || std::abs(x.Dot(y)) > 0.001f ||
        std::abs(x.Dot(z)) > 0.001f || std::abs(y.Dot(z)) > 0.001f ||
        x.Cross(y).Dot(z) < 0.999f) return 0;
    JPH::Mat44 rotation = JPH::Mat44::sIdentity();
    rotation.SetAxisX(x);
    rotation.SetAxisY(y);
    rotation.SetAxisZ(z);
    JPH::BodyCreationSettings settings(
        shape,
        JPH::RVec3(initial.center.x, initial.center.y, initial.center.z),
        rotation.GetQuaternion().Normalized(), JPH::EMotionType::Dynamic, 1);
    settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
    settings.mMassPropertiesOverride.mMass = static_cast<float>(massKg);
    settings.mLinearVelocity = vec3(initial.linearVelocity);
    settings.mAngularVelocity = vec3(initial.angularVelocity);
    settings.mFriction = 0.8f;
    settings.mRestitution = 0.0f;
    settings.mAngularDamping = 0.2f;
    settings.mMotionQuality = JPH::EMotionQuality::LinearCast;
    // Conservative limit for the undriven prototype, and for streaming.
    settings.mMaxLinearVelocity = 50.0f;
    settings.mMaxAngularVelocity = 20.0f;
    JPH::BodyInterface &interface = this->system.GetBodyInterface();
    const JPH::BodyID id = interface.CreateAndAddBody(settings, JPH::EActivation::Activate);
    if (id.IsInvalid()) return 0;
    const Body handle = this->next++;
    this->bodies.emplace(handle, id);
    dirtyCharacterContacts();
    this->vehicleContactsDirty = true;
    return handle;
}

World::Body World::addDynamicBox(Vector halfExtent, const BodyState &initial, double massKg) {
    if (!valid(halfExtent) || std::min({halfExtent.x, halfExtent.y, halfExtent.z}) < 0.001) return 0;
    const JPH::Vec3 extent(static_cast<float>(halfExtent.x), static_cast<float>(halfExtent.y), static_cast<float>(halfExtent.z));
    const JPH::RefConst<JPH::Shape> shape = new JPH::BoxShape(extent,
        std::min(0.05f, 0.5f * std::min({extent.GetX(), extent.GetY(), extent.GetZ()})));
    return this->impl->addDynamicBody(shape.GetPtr(), initial, massKg);
}

// The buggies' mass centre: high enough above the ground that they lean in
// curves, dive when braking and squat when pulling away.
constexpr double BuggyMassCentreHeight = .60;
constexpr double BuggyMassCentreZ = .08;

static double buggyMassCentreY(const VehicleCollisionShape &shape) {
    double ground = 0;
    for (const WheelCollisionShape &wheel : shape.wheels)
        ground += .25 * (wheel.center.y - wheel.radius);
    return ground + BuggyMassCentreHeight;
}

// Soft desert racer springs. Each one carries its share of the standing buggy
// at the nominal length, so front and rear sit level whatever the wheelbase;
// the long way down to that length makes them soft (about 1 Hz). The light
// damping lets the body sway once and settle.
static JPH::SpringSettings buggySpring(const VehicleCollisionShape &shape, std::size_t wheel, double massKg, double gravity) {
    constexpr double DampingRatio = .33;
    const double front = shape.wheels[0].center.z, rear = shape.wheels[2].center.z;
    const double frontShare = std::clamp((rear - BuggyMassCentreZ) / std::max(.1, rear - front), .2, .8);
    const double carried = .5 * massKg * (wheel < 2 ? frontShare : 1.0 - frontShare);
    const WheelSuspensionGeometry suspension = vehicleWheelSuspension(shape.wheels[wheel].radius, true);
    const double stiffness = carried * gravity / (suspension.maxLength - suspension.nominalLength);
    return JPH::SpringSettings(JPH::ESpringMode::StiffnessAndDamping, static_cast<float>(stiffness),
        static_cast<float>(2.0 * DampingRatio * std::sqrt(stiffness * carried)));
}

// What a motorbike lies on: a narrow frame, its wheels and all that stands out.
// The same mass centre as on its wheels.
static JPH::RefConst<JPH::Shape> fallenMotorbike(const VehicleCollisionShape &shape, JPH::Vec3 massCentre) {
    JPH::StaticCompoundShapeSettings compound;
    const std::function<void(Vector, Vector, double)> addBox = [&compound](Vector center, Vector half, double pitch) {
        const JPH::Vec3 extent(static_cast<float>(half.x), static_cast<float>(half.y), static_cast<float>(half.z));
        compound.AddShape(JPH::Vec3(static_cast<float>(center.x), static_cast<float>(center.y), static_cast<float>(center.z)),
            JPH::Quat::sRotation(JPH::Vec3::sAxisX(), static_cast<float>(pitch)),
            new JPH::BoxShape(extent, std::min({0.03f, 0.5f * extent.GetX(), 0.5f * extent.GetY(), 0.5f * extent.GetZ()})));
    };
    Vector frame = shape.chassisHalfExtent;
    frame.x *= 0.65;
    addBox(shape.chassisCenter, frame, 0);
    for (const VehicleCharacterBox &part : shape.characterBoxes) addBox(part.center, part.halfExtent, part.pitchRadians);
    for (std::size_t i = 0; i < 2; ++i) {
        const WheelCollisionShape &wheel = shape.wheels[i];
        const float width = static_cast<float>(wheel.halfWidth), radius = static_cast<float>(wheel.radius);
        compound.AddShape(JPH::Vec3(static_cast<float>(wheel.center.x), static_cast<float>(wheel.center.y), static_cast<float>(wheel.center.z)),
            JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -1.57079632679f), new JPH::CylinderShape(width, radius, std::min(0.03f, 0.4f * width)));
    }
    const JPH::ShapeSettings::ShapeResult parts = compound.Create();
    if (parts.HasError()) return nullptr;
    const JPH::ShapeSettings::ShapeResult result = JPH::OffsetCenterOfMassShapeSettings(massCentre - parts.Get()->GetCenterOfMass(), parts.Get()).Create();
    return result.HasError() ? nullptr : result.Get();
}

World::Body World::addDynamicVehicleBody(const VehicleCollisionShape &shape, const BodyState &initial,
    double massKg, const VehicleWheelStates *previousWheels) {
    if (previousWheels)
        for (const VehicleWheelState &wheel : *previousWheels)
            if (!std::isfinite(wheel.rotationAngle)) return 0;
    bool (*const validPart)(Vector) = [](Vector v) {
        return valid(v) && std::min({v.x, v.y, v.z}) >= 0.001 &&
            std::max({v.x, v.y, v.z}) <= 50.0;
    };
    bool (*const validOffset)(Vector) = [](Vector v) {
        return valid(v) && std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)}) <= 50.0;
    };
    if (shape.motorcycle && shape.buggy) return 0;
    if (!validOffset(shape.chassisCenter) || !validPart(shape.chassisHalfExtent)) return 0;
    for (std::size_t i = 0; i < shape.wheelCount(); ++i) {
        const WheelCollisionShape &wheel = shape.wheels[i];
        if (!validOffset(wheel.center) || !validPart({wheel.halfWidth, wheel.radius, wheel.radius})) return 0;
    }
    if (shape.characterBoxes.size() > 32) return 0;
    for (const VehicleCharacterBox &part : shape.characterBoxes)
        if (!validOffset(part.center) || !validPart(part.halfExtent) ||
            !std::isfinite(part.pitchRadians)) return 0;
    JPH::Vec3 (*const vec3)(Vector) = [](Vector v) {
        return JPH::Vec3(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z));
    };
    if (!std::isfinite(massKg) || massKg < 0.1 || massKg > 1e6) return 0;
    const JPH::Vec3 extent = vec3(shape.chassisHalfExtent);
    const JPH::RefConst<JPH::Shape> chassis = new JPH::BoxShape(extent,
        std::min(0.05f, 0.5f * std::min({extent.GetX(), extent.GetY(), extent.GetZ()})));
    const JPH::RotatedTranslatedShapeSettings translated(vec3(shape.chassisCenter),
        JPH::Quat::sIdentity(), chassis.GetPtr());
    const JPH::ShapeSettings::ShapeResult translatedShape = translated.Create();
    if (translatedShape.HasError()) return 0;
    // On the open buggy the cage, bumpers and rack are physical parts of
    // the hull, so a rollover cannot visually sink the roof into terrain.
    // The other vehicles retain their existing character-only detail boxes.
    JPH::RefConst<JPH::Shape> solid = translatedShape.Get().GetPtr();
    if (shape.buggy && !shape.characterBoxes.empty()) {
        JPH::StaticCompoundShapeSettings compound;
        compound.AddShape(vec3(shape.chassisCenter),JPH::Quat::sIdentity(),chassis.GetPtr());
        for (const VehicleCharacterBox &part : shape.characterBoxes) {
            const JPH::Vec3 half = vec3(part.halfExtent);
            const JPH::RefConst<JPH::Shape> box = new JPH::BoxShape(half,
                std::min({0.005f, half.GetX()*0.5f, half.GetY()*0.5f, half.GetZ()*0.5f}));
            compound.AddShape(vec3(part.center),JPH::Quat::sRotation(JPH::Vec3::sAxisX(),
                static_cast<float>(part.pitchRadians)),box.GetPtr());
        }
        const JPH::ShapeSettings::ShapeResult result = compound.Create();
        if (result.HasError()) return 0;
        solid = result.Get().GetPtr();
    }
    // Preserve the model/physics shape origin and lower the provisional COM.
    const float lowerBy = static_cast<float>(shape.buggy ? -buggyMassCentreY(shape) : std::min(0.2, 0.2 * shape.chassisHalfExtent.y));
    const JPH::Vec3 comOffset = shape.buggy
        ? JPH::Vec3(0,-lowerBy,static_cast<float>(BuggyMassCentreZ))-solid->GetCenterOfMass()
        : JPH::Vec3(0,-lowerBy-static_cast<float>(shape.chassisCenter.y),0);
    const JPH::OffsetCenterOfMassShapeSettings offset(comOffset,solid.GetPtr());
    const JPH::ShapeSettings::ShapeResult hull = offset.Create();
    if (hull.HasError()) return 0;

    JPH::VehicleConstraintSettings settings;
    settings.mUp = JPH::Vec3::sAxisY();
    settings.mForward = -JPH::Vec3::sAxisZ();
    // A SHERP has no steerable axles: each side is chained together and has
    // its own steering clutch and brake. Forces scale with the mass.
    SkidSteerParameters parameters;
    const float scale = static_cast<float>(massKg / 1500.0);
    parameters.sideInertiaKg *= scale;
    parameters.drivelineInertiaKg *= scale;
    parameters.maxDriveForceN *= scale;
    parameters.drivePowerW *= scale;
    parameters.clutchForceN *= scale;
    parameters.brakeForceN *= scale;
    parameters.engineDragN *= scale;
    if (shape.motorcycle)
    {
        JPH::Ref<JPH::MotorcycleControllerSettings> controller = new JPH::MotorcycleControllerSettings();
        controller->mEngine.mMaxTorque = 150.0f;
        controller->mEngine.mMaxRPM = 7600.0f;
        // Jolt's own value is that of a car: in first gear it is as hard to speed up
        // as another motorcycle.
        controller->mEngine.mInertia = 0.1f;
        controller->mTransmission.mShiftUpRPM = 6400.0f;
        controller->mTransmission.mShiftDownRPM = 3300.0f;
        controller->mTransmission.mSwitchTime = 0.15f;
        controller->mTransmission.mClutchReleaseTime = 0.15f;
        controller->mTransmission.mSwitchLatency = 0.3f;
        controller->mDifferentials.resize(1);
        controller->mDifferentials[0].mLeftWheel = 1;
        controller->mDifferentials[0].mRightWheel = -1;
        controller->mDifferentials[0].mLeftRightSplit = 0.0f;
        controller->mDifferentials[0].mDifferentialRatio = 3.2f;
        settings.mController = controller.GetPtr();
    }
    else if (shape.buggy)
    {
        JPH::Ref<JPH::WheeledVehicleControllerSettings> controller = new JPH::WheeledVehicleControllerSettings();
        controller->mEngine.mMaxTorque = 330.0f;
        controller->mEngine.mMaxRPM = 6500.0f;
        // Low first gear and late shifts: it keeps pulling on steep climbs.
        controller->mTransmission.mGearRatios = {3.6f, 2.2f, 1.5f, 1.1f, .85f};
        controller->mTransmission.mShiftUpRPM = 5600.0f;
        controller->mTransmission.mShiftDownRPM = 2900.0f;
        controller->mTransmission.mSwitchTime = .25f;
        controller->mDifferentials.resize(1);
        controller->mDifferentials[0].mLeftWheel = 2;
        controller->mDifferentials[0].mRightWheel = 3;
        controller->mDifferentials[0].mLeftRightSplit = .5f;
        controller->mDifferentials[0].mDifferentialRatio = 4.1f;
        settings.mController = controller.GetPtr();
    }
    else
        settings.mController = new SkidSteerControllerSettings(parameters);
    const double trackWidth = 0.5 * (std::abs(shape.wheels[1].center.x-shape.wheels[0].center.x) +
                                    std::abs(shape.wheels[3].center.x-shape.wheels[2].center.x));
    for (std::size_t i = 0; i < shape.wheelCount(); ++i) {
        const WheelCollisionShape &part = shape.wheels[i];
        JPH::Ref<JPH::WheelSettings> wheel;
        if (shape.motorcycle)
        {
            JPH::Ref<JPH::WheelSettingsWV> motorcycleWheel = new JPH::WheelSettingsWV();
            motorcycleWheel->mMaxSteerAngle = i == 0 ? 0.55f : 0.0f;
            motorcycleWheel->mMaxBrakeTorque = i == 0 ? 1000.0f : 280.0f;
            // Rear wheel only: holds a stopped bike on a slope together with
            // the service brakes, and locks that wheel for a skid. The service
            // brakes above are matched to the grip, most of it at the front.
            motorcycleWheel->mMaxHandBrakeTorque = i == 0 ? 0.0f : 900.0f;
            motorcycleWheel->mInertia = i == 0 ? 0.85f : 1.2f;
            if (i == 1)
            {
                // A coarse tread, for climbing.
                motorcycleWheel->mLongitudinalFriction.mPoints.clear();
                motorcycleWheel->mLongitudinalFriction.AddPoint(0.0f, 0.0f);
                motorcycleWheel->mLongitudinalFriction.AddPoint(.08f, 1.70f);
                motorcycleWheel->mLongitudinalFriction.AddPoint(.40f, 1.60f);
            }
            wheel = motorcycleWheel.GetPtr();
        }
        else if (shape.buggy)
        {
            JPH::Ref<JPH::WheelSettingsWV> buggyWheel = new JPH::WheelSettingsWV();
            buggyWheel->mMaxSteerAngle = i < 2 ? static_cast<float>(BuggyDriver::MaxSteerAngle) : 0.0f;
            buggyWheel->mMaxBrakeTorque = i < 2 ? 1500.0f : 1100.0f;
            buggyWheel->mMaxHandBrakeTorque = i >= 2 ? 1800.0f : 0.0f;
            buggyWheel->mInertia = 2.1f;
            // The rear tyres let go a little earlier and more gently than the
            // front ones: the tail comes round before the nose washes out.
            if (i >= 2)
            {
                // Coarse rear treads, for climbing.
                buggyWheel->mLongitudinalFriction.mPoints.clear();
                buggyWheel->mLongitudinalFriction.AddPoint(0.0f, 0.0f);
                buggyWheel->mLongitudinalFriction.AddPoint(.08f, 1.70f);
                buggyWheel->mLongitudinalFriction.AddPoint(.40f, 1.60f);
            }
            buggyWheel->mLateralFriction.mPoints.clear();
            buggyWheel->mLateralFriction.AddPoint(0.0f, 0.0f);
            buggyWheel->mLateralFriction.AddPoint(i < 2 ? 4.0f : 4.5f, i < 2 ? 1.25f : 1.15f);
            buggyWheel->mLateralFriction.AddPoint(20.0f, i < 2 ? 1.15f : 1.0f);
            wheel = buggyWheel.GetPtr();
        }
        else
            wheel = new JPH::WheelSettings();
        // Scale suspension travel to the tire size, with nominal ride
        // height near the original GLB wheel centre at equilibrium.
        const WheelSuspensionGeometry suspension = vehicleWheelSuspension(part.radius,shape.buggy);
        wheel->mPosition = vec3({part.center.x, part.center.y + suspension.nominalLength, part.center.z});
        wheel->mSuspensionDirection = -JPH::Vec3::sAxisY();
        wheel->mSteeringAxis = shape.motorcycle && i == 0
            ? JPH::Vec3(0,.902f,.431f).Normalized() : JPH::Vec3::sAxisY();
        wheel->mWheelUp = settings.mUp;
        wheel->mWheelForward = settings.mForward;
        wheel->mRadius = static_cast<float>(part.radius);
        wheel->mWidth = static_cast<float>(2.0 * part.halfWidth);
        wheel->mSuspensionMinLength = static_cast<float>(suspension.minLength);
        wheel->mSuspensionMaxLength = static_cast<float>(suspension.maxLength);
        wheel->mSuspensionSpring = shape.buggy
            ? buggySpring(shape, i, massKg, this->impl->system.GetGravity().Length())
            : JPH::SpringSettings(JPH::ESpringMode::FrequencyAndDamping, 2.6f, 0.8f);
        settings.mWheels.push_back(wheel.GetPtr());
    }

    const Body handle = this->impl->addDynamicBody(hull.Get().GetPtr(), initial, massKg);
    if (handle == 0) return 0;
    JPH::Ref<JPH::VehicleConstraint> constraint;
    {
        JPH::BodyLockWrite lock(this->impl->system.GetBodyLockInterface(), this->impl->bodies.at(handle));
        if (lock.Succeeded())
            constraint = new JPH::VehicleConstraint(lock.GetBody(), settings);
    }
    if (constraint.GetPtr() == nullptr) {
        remove(handle);
        return 0;
    }
    // Restore spin phase across local-world recreation. The new constraint
    // starts parked, with fresh contacts and spring state, not old impulses.
    if (previousWheels)
        for (std::size_t i = 0; i < shape.wheelCount(); ++i) {
            constexpr double turn = 6.2831853071795864769;
            double angle = std::fmod((*previousWheels)[i].rotationAngle, turn);
            if (angle < 0) angle += turn;
            constraint->GetWheel(static_cast<JPH::uint>(i))->SetRotationAngle(static_cast<float>(angle));
        }
    // Cast the actual cylinder width and radius along each suspension, not
    // merely a vertical ray. Jolt excludes the owning body from the cast.
    // Motorcycle tires are round across their width and roll over to the side
    // while leaning; a square edge would push the bike upright again.
    constraint->SetVehicleCollisionTester(shape.motorcycle
        ? new JPH::VehicleCollisionTesterCastCylinder(SolidQueryLayer, 1.0f)
        : new JPH::VehicleCollisionTesterCastCylinder(SolidQueryLayer));
    constraint->SetNumStepsBetweenCollisionTestActive(1);
    constraint->SetNumStepsBetweenCollisionTestInactive(1);
    // The rigid chassis still owns the only simulated mass. Separate
    // kinematic query bodies are visible to CharacterVirtual, but not to
    // rigid-body broad/narrow phase pairs, wheel casts or chase-camera casts.
    Impl::VehicleRecord record;
    record.constraint = constraint;
    record.trackWidthM = trackWidth;
    record.motorcycle = shape.motorcycle;
    record.buggy = shape.buggy;
    if (shape.buggy)
    {
        Impl::buggyOf(record).SetDriverInput(0,0,1,1);
        // A tyre has one grip for both directions: a wheel that spins or locks
        // has little left to hold sideways. Jolt keeps the two apart.
        Impl::buggyOf(record).SetTireMaxImpulseCallback([](JPH::uint, float &longitudinal, float &lateral,
            float suspension, float longitudinalFriction, float lateralFriction, float longitudinalSlip, float, float) {
            const float used = longitudinalSlip / .16f;
            longitudinal = longitudinalFriction * suspension;
            lateral = lateralFriction * suspension * std::max(.42f, 1.0f / std::sqrt(1.0f + used * used));
        });
    }
    if (shape.motorcycle)
    {
        JPH::MotorcycleController &controller = Impl::motorcycleOf(record);
        controller.EnableLeanController(false);
        // Taken over while it is ridden (a rebuilt local world): in the gear and with the
        // turning wheels that belong to its speed, or it would start from first again.
        const double rolling = -(initial.linearVelocity.x * initial.axisZ.x + initial.linearVelocity.y * initial.axisZ.y
            + initial.linearVelocity.z * initial.axisZ.z);
        if (rolling > 3.0) {
            for (JPH::uint i = 0; i < 2; ++i)
                constraint->GetWheel(i)->SetAngularVelocity(static_cast<float>(rolling / shape.wheels[i].radius));
            JPH::VehicleTransmission &transmission = controller.GetTransmission();
            const double perRatio = rolling / shape.wheels[1].radius * controller.GetDifferentials()[0].mDifferentialRatio
                * 30.0 / std::numbers::pi;
            int gear = 1;
            while (gear < static_cast<int>(transmission.mGearRatios.size())
                && perRatio * transmission.mGearRatios[static_cast<std::size_t>(gear - 1)] > transmission.mShiftUpRPM) ++gear;
            transmission.Set(gear, 1.0f);
            controller.GetEngine().SetCurrentRPM(static_cast<float>(perRatio * transmission.mGearRatios[static_cast<std::size_t>(gear - 1)]));
        }
        controller.EnableLeanSteeringLimit(false);
        controller.SetDriverInput(0,0,1,1);
        record.wheelbaseM = std::abs(shape.wheels[1].center.z - shape.wheels[0].center.z);
        record.massCentreHeightM = -lowerBy - 0.5 * (shape.wheels[0].center.y - shape.wheels[0].radius +
                                                    shape.wheels[1].center.y - shape.wheels[1].radius);
    }
    record.wheels = shape.wheels;
    JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    interface.SetCollisionGroup(this->impl->bodies.at(handle), JPH::CollisionGroup(nullptr, static_cast<JPH::CollisionGroup::GroupID>(handle), 0));
    if (shape.motorcycle) {
        record.ridden = interface.GetShape(this->impl->bodies.at(handle));
        record.fallen = fallenMotorbike(shape, record.ridden->GetCenterOfMass());
        if (!record.fallen) {
            remove(handle);
            return 0;
        }
    }
    const std::function<JPH::BodyID(const JPH::Shape *)> addProxy = [&](const JPH::Shape *proxyShape) {
        const JPH::BodyCreationSettings proxy(proxyShape,
            JPH::RVec3(initial.center.x, initial.center.y, initial.center.z),
            JPH::Quat::sIdentity(), JPH::EMotionType::Kinematic, CharacterObstacleLayer);
        return interface.CreateAndAddBody(proxy, JPH::EActivation::DontActivate);
    };
    const std::function<void()> rollbackProxies = [&]() {
        for (const JPH::BodyID &id : record.wheelProxies) {
            if (id.IsInvalid()) continue;
            interface.RemoveBody(id);
            interface.DestroyBody(id);
        }
        if (!record.fenderProxy.IsInvalid()) {
            interface.RemoveBody(record.fenderProxy);
            interface.DestroyBody(record.fenderProxy);
        }
        remove(handle);
    };
    for (std::size_t i = 0; i < shape.wheelCount(); ++i) {
        const WheelCollisionShape &wheel = shape.wheels[i];
        const float radius = static_cast<float>(wheel.radius);
        const float width = static_cast<float>(wheel.halfWidth);
        const JPH::RefConst<JPH::Shape> cylinder = new JPH::CylinderShape(width, radius,
            std::min({0.025f, radius * 0.25f, width * 0.25f}));
        record.wheelProxies[i] = addProxy(cylinder.GetPtr());
        if (record.wheelProxies[i].IsInvalid()) {
            rollbackProxies();
            return 0;
        }
    }
    if (!shape.buggy && !shape.characterBoxes.empty()) {
        JPH::StaticCompoundShapeSettings compound;
        for (const VehicleCharacterBox &part : shape.characterBoxes) {
            const JPH::Vec3 half = vec3(part.halfExtent);
            const JPH::RefConst<JPH::Shape> box = new JPH::BoxShape(half,
                std::min({0.005f, half.GetX()*0.5f, half.GetY()*0.5f, half.GetZ()*0.5f}));
            compound.AddShape(vec3(part.center), JPH::Quat::sRotation(JPH::Vec3::sAxisX(),
                static_cast<float>(part.pitchRadians)), box.GetPtr());
        }
        const JPH::ShapeSettings::ShapeResult fenders = compound.Create();
        if (fenders.HasError()) {
            rollbackProxies();
            return 0;
        }
        record.fenderProxy = addProxy(fenders.Get().GetPtr());
        if (record.fenderProxy.IsInvalid()) {
            rollbackProxies();
            return 0;
        }
    }
    this->impl->vehicles.emplace(handle, std::move(record));
    this->impl->system.AddConstraint(constraint.GetPtr());
    this->impl->system.AddStepListener(constraint.GetPtr());
    this->impl->syncVehicleProxies(handle, this->impl->vehicles.at(handle), true);
    return handle;
}

bool World::bodyState(Body body, BodyState &result) const {
    const std::unordered_map<Body, JPH::BodyID>::iterator it = this->impl->bodies.find(body);
    if (it == this->impl->bodies.end()) return false;
    const JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    JPH::RVec3 position;
    JPH::Quat rotation;
    JPH::Vec3 linear, angular;
    interface.GetPositionAndRotation(it->second, position, rotation);
    interface.GetLinearAndAngularVelocity(it->second, linear, angular);
    Vector (*const vector)(JPH::Vec3) = [](JPH::Vec3 value) {
        return Vector{value.GetX(), value.GetY(), value.GetZ()};
    };
    BodyState state;
    state.center = {position.GetX(), position.GetY(), position.GetZ()};
    state.axisX = vector(rotation * JPH::Vec3::sAxisX());
    state.axisY = vector(rotation * JPH::Vec3::sAxisY());
    state.axisZ = vector(rotation * JPH::Vec3::sAxisZ());
    state.linearVelocity = vector(linear);
    state.angularVelocity = vector(angular);
    if (!valid(state.center) || !valid(state.axisX) || !valid(state.axisY) || !valid(state.axisZ) ||
        !valid(state.linearVelocity) || !valid(state.angularVelocity)) return false;
    result = state;
    return true;
}

bool World::vehicleWheelStates(Body body, VehicleWheelStates &result) const {
    const std::unordered_map<Body, Impl::VehicleRecord>::iterator it = this->impl->vehicles.find(body);
    if (it == this->impl->vehicles.end()) return false;
    VehicleWheelStates states{};
    for (std::size_t i = 0; i < it->second.wheelCount(); ++i) {
        const JPH::Wheel *wheel = it->second.constraint->GetWheel(static_cast<JPH::uint>(i));
        VehicleWheelState state;
        state.suspensionLength = wheel->GetSuspensionLength();
        state.rotationAngle = wheel->GetRotationAngle();
        state.angularVelocity = wheel->GetAngularVelocity();
        state.grounded = wheel->HasContact();
        state.steerAngle = wheel->GetSteerAngle();
        if (!std::isfinite(state.suspensionLength) || !std::isfinite(state.rotationAngle) ||
            !std::isfinite(state.angularVelocity) || !std::isfinite(state.steerAngle)) return false;
        states[i] = state;
    }
    result = states;
    return true;
}

bool World::setVehicleDriveInput(Body body, VehicleDriverInput input) {
    const std::unordered_map<Body, Impl::VehicleRecord>::iterator it = this->impl->vehicles.find(body);
    if (!validVehicleDriverInput(input) || it == this->impl->vehicles.end()) return false;
    it->second.requested = input;
    if (!vehicleDriverIdle(input)) it->second.handbrakeOn = false;
    return true;
}

bool World::vehicleDriveState(Body body, VehicleDriveState &result) const {
    const std::unordered_map<Body, Impl::VehicleRecord>::const_iterator it = this->impl->vehicles.find(body);
    if (it == this->impl->vehicles.end() || (it->second.motorcycle || it->second.buggy)) return false;
    const SkidSteerController &controller = Impl::controllerOf(it->second);
    result.requested = it->second.requested;
    result.levers = controller.currentLevers();
    result.parked = it->second.driver.parked();
    result.drivelineMps = controller.drivelineSpeed();
    result.leftMps = controller.sideSpeed(0);
    result.rightMps = controller.sideSpeed(1);
    return true;
}

bool World::parkVehicle(Body body) {
    const std::unordered_map<Body, Impl::VehicleRecord>::iterator it = this->impl->vehicles.find(body);
    if (it == this->impl->vehicles.end()) return false;
    this->impl->parkVehicle(it->first, it->second);
    return true;
}

void World::parkVehicles() {
    for (std::pair<const Body, Impl::VehicleRecord> &entry : this->impl->vehicles)
        this->impl->parkVehicle(entry.first, entry.second);
}

bool World::crashVehicle(Body body) {
    const std::unordered_map<Body, Impl::VehicleRecord>::iterator it = this->impl->vehicles.find(body);
    if (it == this->impl->vehicles.end() || !it->second.motorcycle) return false;
    this->impl->crash(body, it->second, this->impl->system.GetBodyInterface().GetLinearVelocity(this->impl->bodies.at(body)));
    return true;
}

bool World::vehicleCrash(Body body, VehicleCrash &result) const {
    const std::unordered_map<Body, Impl::VehicleRecord>::const_iterator it = this->impl->vehicles.find(body);
    if (it == this->impl->vehicles.end() || !it->second.crashed) return false;
    result = it->second.crash;
    result.raising = it->second.raise.has_value();
    return true;
}

bool World::raiseVehicle(Body body, const BodyState &upright, double seconds) {
    const std::unordered_map<Body, Impl::VehicleRecord>::iterator it = this->impl->vehicles.find(body);
    if (it == this->impl->vehicles.end() || !it->second.crashed || it->second.raise || !(seconds > 0.0) || !(seconds < 10.0)
        || !valid(upright.center) || !valid(upright.axisX) || !valid(upright.axisY) || !valid(upright.axisZ)) return false;
    JPH::Mat44 rotation = JPH::Mat44::sIdentity();
    rotation.SetAxisX(Impl::vector(upright.axisX));
    rotation.SetAxisY(Impl::vector(upright.axisY));
    rotation.SetAxisZ(Impl::vector(upright.axisZ));
    Impl::VehicleRecord::Raise raise;
    this->impl->system.GetBodyInterface().GetPositionAndRotation(this->impl->bodies.at(body), raise.from, raise.turnFrom);
    raise.to = JPH::RVec3(upright.center.x, upright.center.y, upright.center.z);
    raise.turnTo = rotation.GetQuaternion().Normalized();
    raise.seconds = seconds;
    it->second.raise = raise;
    return true;
}

World::Body World::addTerrainMesh(Vector origin, const std::vector<Vector> &vertices,
                                  const std::vector<std::uint32_t> &indices) {
    if (!valid(origin) || vertices.size() < 3 || indices.empty() || indices.size() % 3 != 0 ||
        vertices.size() > 1000000 || indices.size() > 6000000) return 0;
    JPH::VertexList points;
    points.reserve(vertices.size());
    for (const Vector &v : vertices) {
        if (!valid(v)) return 0;
        points.emplace_back(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z));
    }
    JPH::IndexedTriangleList triangles;
    triangles.reserve(indices.size() / 3);
    for (std::size_t i = 0; i < indices.size(); i += 3) {
        const std::uint32_t a = indices[i], b = indices[i + 1], c = indices[i + 2];
        if (a >= points.size() || b >= points.size() || c >= points.size() || a == b || b == c || a == c) return 0;
        const JPH::Vec3 ab = JPH::Vec3(points[b].x, points[b].y, points[b].z) - JPH::Vec3(points[a].x, points[a].y, points[a].z);
        const JPH::Vec3 ac = JPH::Vec3(points[c].x, points[c].y, points[c].z) - JPH::Vec3(points[a].x, points[a].y, points[a].z);
        if (ab.Cross(ac).LengthSq() < 1e-12f) return 0;
        triangles.emplace_back(a, b, c, 0);
    }
    JPH::MeshShapeSettings mesh(std::move(points), std::move(triangles));
    const JPH::ShapeSettings::ShapeResult shape = mesh.Create();
    if (shape.HasError()) return 0;
    JPH::BodyCreationSettings settings(shape.Get().GetPtr(), JPH::RVec3(origin.x, origin.y, origin.z),
                                       JPH::Quat::sIdentity(), JPH::EMotionType::Static, 0);
    settings.mFriction = VehicleGroundFriction;
    settings.mUserData = TerrainUserData;
    JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    const JPH::BodyID id = interface.CreateAndAddBody(settings, JPH::EActivation::DontActivate);
    if (id.IsInvalid()) return 0;
    const Body handle = this->impl->next++;
    this->impl->bodies.emplace(handle, id);
    this->impl->dirtyCharacterContacts();
    this->impl->vehicleContactsDirty = true;
    return handle;
}
bool World::remove(Body body) {
    const std::unordered_map<Body, JPH::BodyID>::iterator it = this->impl->bodies.find(body);
    if (it == this->impl->bodies.end()) return false;
    this->impl->detachVehicle(body);
    JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    interface.RemoveBody(it->second);
    interface.DestroyBody(it->second);
    this->impl->bodies.erase(it);
    this->impl->dirtyCharacterContacts();
    this->impl->vehicleContactsDirty = true;
    return true;
}
double World::cameraCastFraction(Vector start, Vector end, double radius, Body ignored, bool terrain) const {
    if (!valid(start) || !valid(end) || !std::isfinite(radius) || radius <= 0.0 || radius > 2.0)
        return 0.0;
    const JPH::Vec3 direction(static_cast<float>(end.x-start.x), static_cast<float>(end.y-start.y),
                              static_cast<float>(end.z-start.z));
    if (direction.LengthSq() < 1e-10f) return 1.0;
    JPH::SphereShape sphere(static_cast<float>(radius));
    sphere.SetEmbedded();
    const JPH::RVec3 origin(start.x,start.y,start.z);
    const JPH::RShapeCast cast = JPH::RShapeCast::sFromWorldTransform(
        &sphere, JPH::Vec3::sReplicate(1.0f), JPH::RMat44::sTranslation(origin), direction);
    JPH::ShapeCastSettings settings;
    settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
    JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> collector;
    const std::unordered_map<Body, JPH::BodyID>::iterator it = this->impl->bodies.find(ignored);
    class Filter final : public JPH::IgnoreSingleBodyFilter {
    public:
        Filter(const JPH::BodyID &ignored, bool terrain) : JPH::IgnoreSingleBodyFilter(ignored), terrain(terrain) {}
        bool ShouldCollideLocked(const JPH::Body &body) const override { return this->terrain || body.GetUserData() != TerrainUserData; }
    private:
        bool terrain;
    };
    const Filter filter(it == this->impl->bodies.end() ? JPH::BodyID() : it->second, terrain);
    this->impl->system.GetNarrowPhaseQuery().CastShape(cast, settings, origin, collector,
        this->impl->system.GetDefaultBroadPhaseLayerFilter(SolidQueryLayer),
        this->impl->system.GetDefaultLayerFilter(SolidQueryLayer), filter);
    return collector.HadHit() ? std::clamp(static_cast<double>(collector.mHit.mFraction), 0.0, 1.0) : 1.0;
}

bool World::position(Body body, Vector &result) const {
    const std::unordered_map<Body, JPH::BodyID>::iterator it = this->impl->bodies.find(body);
    if (it == this->impl->bodies.end()) return false;
    const JPH::RVec3 p = this->impl->system.GetBodyInterface().GetPosition(it->second);
    result = {p.GetX(), p.GetY(), p.GetZ()};
    return true;
}
namespace {
// The base of the character shape is at its local origin, the feet.
JPH::RefConst<JPH::Shape> uprightCapsule(double radius_m, double height_m) {
    const float radius = static_cast<float>(radius_m);
    const float halfHeight = static_cast<float>(height_m * 0.5);
    if (halfHeight <= radius) return nullptr;
    const JPH::RefConst<JPH::Shape> capsule = new JPH::CapsuleShape(halfHeight - radius, radius);
    const JPH::RotatedTranslatedShapeSettings translated(JPH::Vec3(0, halfHeight, 0),
                                                         JPH::Quat::sIdentity(), capsule.GetPtr());
    const JPH::ShapeSettings::ShapeResult shape = translated.Create();
    return shape.HasError() ? JPH::RefConst<JPH::Shape>() : JPH::RefConst<JPH::Shape>(shape.Get().GetPtr());
}
constexpr std::size_t MaximumCharacters = 16;
constexpr double StepSeconds = 1.0 / 60.0;
}
World::Character World::addCharacter(Vector feet, double radius_m, double height_m) {
    if (this->impl->characters.size() >= MaximumCharacters || !valid(feet) ||
        !std::isfinite(radius_m) || !std::isfinite(height_m) ||
        radius_m < 0.05 || radius_m > 2.0 || height_m <= 2.0 * radius_m || height_m > 5.0) return 0;
    const JPH::RefConst<JPH::Shape> shape = uprightCapsule(radius_m, height_m);
    if (!shape) return 0;

    JPH::CharacterVirtualSettings settings;
    settings.mShape = shape;
    settings.mSupportingVolume = JPH::Plane(JPH::Vec3::sAxisY(), -static_cast<float>(radius_m));
    settings.mMaxSlopeAngle = JPH::DegreesToRadians(45.0f);
    settings.mEnhancedInternalEdgeRemoval = true;
    const Character handle = this->impl->next++;
    Impl::CharacterRecord &record = this->impl->characters[handle];
    record.body = new JPH::CharacterVirtual(&settings, JPH::RVec3(feet.x, feet.y, feet.z),
                                            JPH::Quat::sIdentity(), &this->impl->system);
    record.previousFeet = feet;
    record.radius = radius_m;
    record.height = height_m;
    record.body->SetCharacterVsCharacterCollision(&this->impl->betweenCharacters);
    this->impl->betweenCharacters.Add(record.body);
    this->impl->refreshCharacterContacts(record);
    return handle;
}
bool World::standingRoom(Vector feet, double radius_m, double height_m) const {
    if (!valid(feet) || !(radius_m > 0.05) || !(height_m > 2.0 * radius_m)) return false;
    const JPH::RefConst<JPH::Shape> shape = uprightCapsule(radius_m, height_m);
    if (!shape) return false;
    class Solid final : public JPH::BodyFilter {
    public:
        bool ShouldCollideLocked(const JPH::Body &body) const override { return body.GetUserData() != TerrainUserData; }
    };
    const Solid solid;
    const JPH::RVec3 at(feet.x, feet.y, feet.z);
    JPH::AnyHitCollisionCollector<JPH::CollideShapeCollector> collector;
    this->impl->system.GetNarrowPhaseQuery().CollideShape(shape, JPH::Vec3::sReplicate(1.0f),
        JPH::RMat44::sTranslation(at).PreTranslated(shape->GetCenterOfMass()), {}, at, collector,
        JPH::BroadPhaseLayerFilter(), this->impl->walkingFilter, solid);
    return !collector.HadHit();
}
bool World::removeCharacter(Character character) {
    const std::map<Character, Impl::CharacterRecord>::iterator it = this->impl->characters.find(character);
    if (it == this->impl->characters.end()) return false;
    this->impl->betweenCharacters.Remove(it->second.body);
    for (std::pair<const Character, Impl::CharacterRecord> &entry : this->impl->characters) entry.second.close.erase(character);
    this->impl->characters.erase(it);
    // Others must not remember touching him.
    this->impl->dirtyCharacterContacts();
    return true;
}
bool World::setCharacterVelocity(Character character, Vector horizontal_mps) {
    const std::map<Character, Impl::CharacterRecord>::iterator it = this->impl->characters.find(character);
    if (it == this->impl->characters.end() || !valid(horizontal_mps) ||
        horizontal_mps.y != 0 || std::hypot(horizontal_mps.x, horizontal_mps.z) > 20.0) return false;
    it->second.desiredVelocity = horizontal_mps;
    return true;
}
bool World::setCharacterHeight(Character character, double height_m) {
    const std::map<Character, Impl::CharacterRecord>::iterator it = this->impl->characters.find(character);
    if (it == this->impl->characters.end() || !std::isfinite(height_m) || height_m > 5.0) return false;
    Impl::CharacterRecord &record = it->second;
    if (record.height == height_m) return true;
    const JPH::RefConst<JPH::Shape> shape = uprightCapsule(record.radius, height_m);
    if (!shape) return false;
    // Shrinking always fits; growing only where nothing is overhead.
    const float penetration = height_m < record.height ? FLT_MAX : 0.05f;
    if (!record.body->SetShape(shape, penetration, JPH::BroadPhaseLayerFilter(), this->impl->walkingFilter,
                               JPH::BodyFilter(), JPH::ShapeFilter(), this->impl->allocator)) return false;
    record.height = height_m;
    return true;
}
bool World::requestCharacterJump(Character character) {
    const std::map<Character, Impl::CharacterRecord>::iterator it = this->impl->characters.find(character);
    if (it == this->impl->characters.end()) return false;
    if (it->second.body->GetGroundState() != JPH::CharacterBase::EGroundState::OnGround) return false;
    it->second.jumpPending = true;
    return true;
}
bool World::characterState(Character character, CharacterState &result) const {
    const std::map<Character, Impl::CharacterRecord>::const_iterator it = this->impl->characters.find(character);
    if (it == this->impl->characters.end()) return false;
    const JPH::RVec3 p = it->second.body->GetPosition();
    result.feet = {p.GetX(), p.GetY(), p.GetZ()};
    const Vector &before = it->second.previousFeet;
    const double share = std::clamp(this->impl->accumulator / StepSeconds, 0.0, 1.0);
    result.shownFeet = {std::lerp(before.x, result.feet.x, share), std::lerp(before.y, result.feet.y, share),
                        std::lerp(before.z, result.feet.z, share)};
    result.velocity = it->second.actualVelocity;
    switch (it->second.body->GetGroundState()) {
    case JPH::CharacterBase::EGroundState::OnGround: result.ground = CharacterGroundState::OnGround; break;
    case JPH::CharacterBase::EGroundState::OnSteepGround: result.ground = CharacterGroundState::OnSteepGround; break;
    case JPH::CharacterBase::EGroundState::NotSupported: result.ground = CharacterGroundState::NotSupported; break;
    case JPH::CharacterBase::EGroundState::InAir: result.ground = CharacterGroundState::InAir; break;
    }
    const JPH::Vec3 normal = it->second.body->GetGroundNormal();
    result.groundNormal = result.ground != CharacterGroundState::InAir && normal.GetY() > 0.1f
        ? Vector{normal.GetX(), normal.GetY(), normal.GetZ()} : Vector{0, 1, 0};
    return true;
}
std::vector<CharacterHit> World::takeCharacterHits() {
    return std::exchange(this->impl->hits, {});
}
namespace {
// Nearest distance between two lines from a to b and from c to d.
float lineDistance(JPH::Vec3 a, JPH::Vec3 b, JPH::Vec3 c, JPH::Vec3 d) {
    float nearest = FLT_MAX;
    constexpr int Parts = 8;
    for (int i = 0; i <= Parts; ++i) {
        const JPH::Vec3 p = a + (b - a) * (static_cast<float>(i) / Parts);
        const JPH::Vec3 along = d - c;
        const float length = along.LengthSq();
        const float t = length > 1e-8f ? std::clamp((p - c).Dot(along) / length, 0.0f, 1.0f) : 0.0f;
        nearest = std::min(nearest, (c + along * t - p).Length());
    }
    return nearest;
}
}
World::Ragdoll World::addRagdoll(std::span<const RagdollPart> parts, Body through) {
    if (parts.empty() || parts.size() > 32 || this->impl->ragdolls.size() >= 16) return 0;
    JPH::Vec3 (*const vec3)(Vector) = Impl::vector;
    for (std::size_t i = 0; i < parts.size(); ++i) {
        const RagdollPart &part = parts[i];
        const BodyState &pose = part.pose;
        if (!valid(pose.center) || !valid(pose.axisX) || !valid(pose.axisY) || !valid(pose.axisZ) || !valid(pose.linearVelocity)
            || !valid(pose.angularVelocity) || !valid(part.from) || !valid(part.to) || !valid(part.bone) || !valid(part.middle)
            || !valid(part.hinge) || !(part.radius > 0.01) || !(part.radius < 1.0) || !(part.massKg > 0.1) || !(part.massKg < 500.0)
            || (i == 0 ? part.parent != -1 : part.parent < 0 || part.parent >= static_cast<int>(i))
            || vec3(pose.axisX).Cross(vec3(pose.axisY)).Dot(vec3(pose.axisZ)) < 0.99f
            || vec3(part.bone).Length() < 0.5f || vec3(part.middle).Length() < 0.5f || vec3(part.hinge).Length() < 0.5f) return 0;
    }
    const Ragdoll handle = this->impl->next++;
    Impl::RagdollRecord record;
    record.filter = new RagdollFilter(static_cast<JPH::CollisionGroup::GroupID>(handle), parts.size());
    record.through = through;
    if (through != 0) record.filter->setThrough(static_cast<JPH::CollisionGroup::GroupID>(through));
    std::vector<JPH::Quat> turned;
    std::vector<std::pair<JPH::Vec3, JPH::Vec3>> lines;
    JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    for (std::size_t i = 0; i < parts.size(); ++i) {
        const RagdollPart &part = parts[i];
        JPH::Mat44 rotation = JPH::Mat44::sIdentity();
        rotation.SetAxisX(vec3(part.pose.axisX));
        rotation.SetAxisY(vec3(part.pose.axisY));
        rotation.SetAxisZ(vec3(part.pose.axisZ));
        turned.push_back(rotation.GetQuaternion().Normalized());
        const JPH::Vec3 from = vec3(part.from), to = vec3(part.to);
        const float half = 0.5f * (to - from).Length(), radius = static_cast<float>(part.radius);
        JPH::RefConst<JPH::Shape> round;
        if (half > 0.002f) round = new JPH::CapsuleShape(half, radius);
        else round = new JPH::SphereShape(radius);
        const JPH::ShapeSettings::ShapeResult shape = JPH::RotatedTranslatedShapeSettings(0.5f * (from + to),
            JPH::Quat::sFromTo(JPH::Vec3::sAxisY(), (to - from).NormalizedOr(JPH::Vec3::sAxisY())), round).Create();
        const JPH::RVec3 place(part.pose.center.x, part.pose.center.y, part.pose.center.z);
        JPH::BodyID id;
        if (!shape.HasError()) {
            JPH::BodyCreationSettings settings(shape.Get(), place, turned.back(), JPH::EMotionType::Dynamic, RagdollLayer);
            settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
            settings.mMassPropertiesOverride.mMass = static_cast<float>(part.massKg);
            // Thin limbs in long chains would tremble.
            settings.mInertiaMultiplier = 2.5f;
            settings.mCollisionGroup = JPH::CollisionGroup(record.filter, static_cast<JPH::CollisionGroup::GroupID>(handle), static_cast<JPH::uint32>(i));
            settings.mLinearVelocity = vec3(part.pose.linearVelocity);
            settings.mAngularVelocity = vec3(part.pose.angularVelocity);
            settings.mFriction = 0.75f;
            settings.mRestitution = 0.05f;
            settings.mLinearDamping = 0.05f;
            settings.mAngularDamping = 0.6f;
            settings.mMotionQuality = JPH::EMotionQuality::LinearCast;
            settings.mMaxLinearVelocity = 45.0f;
            settings.mMaxAngularVelocity = 25.0f;
            settings.mNumVelocityStepsOverride = 16;
            settings.mNumPositionStepsOverride = 6;
            id = interface.CreateAndAddBody(settings, JPH::EActivation::Activate);
        }
        if (id.IsInvalid()) {
            this->impl->removeRagdoll(record);
            return 0;
        }
        record.parts.push_back(id);
        record.previous.emplace_back(place, turned.back());
        const JPH::Vec3 away(place - JPH::RVec3(parts[0].pose.center.x, parts[0].pose.center.y, parts[0].pose.center.z));
        lines.emplace_back(away + turned.back() * from, away + turned.back() * to);
        for (std::size_t other = 0; other < i; ++other)
            if (part.parent == static_cast<int>(other) || lineDistance(lines[i].first, lines[i].second, lines[other].first, lines[other].second)
                    < radius + static_cast<float>(parts[other].radius) + 0.02f)
                record.filter->setTouching(i, other);
        if (i == 0) continue;
        JPH::SwingTwistConstraintSettings joint;
        const JPH::Vec3 bone = vec3(part.bone).Normalized(), middle = vec3(part.middle).Normalized();
        const JPH::Vec3 hinge = (vec3(part.hinge) - bone * bone.Dot(vec3(part.hinge))).NormalizedOr(bone.GetNormalizedPerpendicular());
        const JPH::Quat parent = turned[static_cast<std::size_t>(part.parent)];
        joint.mPosition1 = joint.mPosition2 = place;
        joint.mTwistAxis1 = parent * middle;
        joint.mPlaneAxis1 = parent * (JPH::Quat::sFromTo(bone, middle) * hinge);
        joint.mTwistAxis2 = turned.back() * bone;
        joint.mPlaneAxis2 = turned.back() * hinge;
        joint.mPlaneHalfConeAngle = static_cast<float>(part.bend);
        joint.mNormalHalfConeAngle = static_cast<float>(part.aside);
        joint.mTwistMinAngle = -static_cast<float>(part.twist);
        joint.mTwistMaxAngle = static_cast<float>(part.twist);
        joint.mMaxFrictionTorque = static_cast<float>(part.stiffness);
        const JPH::BodyID pair[2] = {record.parts[static_cast<std::size_t>(part.parent)], id};
        JPH::Ref<JPH::Constraint> constraint;
        {
            const JPH::BodyLockMultiWrite lock(this->impl->system.GetBodyLockInterface(), pair, 2);
            if (lock.GetBody(0) != nullptr && lock.GetBody(1) != nullptr)
                constraint = joint.Create(*lock.GetBody(0), *lock.GetBody(1));
        }
        if (constraint == nullptr) {
            this->impl->removeRagdoll(record);
            return 0;
        }
        this->impl->system.AddConstraint(constraint);
        record.joints.push_back(constraint);
    }
    this->impl->ragdolls.emplace(handle, std::move(record));
    return handle;
}
bool World::removeRagdoll(Ragdoll ragdoll) {
    const std::map<Ragdoll, Impl::RagdollRecord>::iterator it = this->impl->ragdolls.find(ragdoll);
    if (it == this->impl->ragdolls.end()) return false;
    this->impl->removeRagdoll(it->second);
    this->impl->ragdolls.erase(it);
    return true;
}
bool World::ragdollState(Ragdoll ragdoll, std::vector<BodyState> &parts) const {
    const std::map<Ragdoll, Impl::RagdollRecord>::const_iterator it = this->impl->ragdolls.find(ragdoll);
    if (it == this->impl->ragdolls.end()) return false;
    const float share = static_cast<float>(std::clamp(this->impl->accumulator / StepSeconds, 0.0, 1.0));
    const JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    Vector (*const vector)(JPH::Vec3) = [](JPH::Vec3 value) { return Vector{value.GetX(), value.GetY(), value.GetZ()}; };
    parts.clear();
    for (std::size_t i = 0; i < it->second.parts.size(); ++i) {
        JPH::RVec3 place;
        JPH::Quat turn;
        interface.GetPositionAndRotation(it->second.parts[i], place, turn);
        const std::pair<JPH::RVec3, JPH::Quat> &before = it->second.previous[i];
        const JPH::RVec3 shown = before.first + JPH::Vec3(place - before.first) * share;
        const JPH::Quat turned = before.second.SLERP(turn, share).Normalized();
        BodyState state;
        state.center = {shown.GetX(), shown.GetY(), shown.GetZ()};
        state.axisX = vector(turned * JPH::Vec3::sAxisX());
        state.axisY = vector(turned * JPH::Vec3::sAxisY());
        state.axisZ = vector(turned * JPH::Vec3::sAxisZ());
        state.linearVelocity = vector(interface.GetLinearVelocity(it->second.parts[i]));
        state.angularVelocity = vector(interface.GetAngularVelocity(it->second.parts[i]));
        if (!valid(state.center) || !valid(state.linearVelocity)) return false;
        parts.push_back(state);
    }
    return true;
}
bool World::advance(double seconds) {
    if (!std::isfinite(seconds) || seconds < 0) return false;
    constexpr double step = StepSeconds;
    this->impl->accumulator = std::min(this->impl->accumulator + seconds, 8 * step);
    for (int i = 0; i < 8 && this->impl->accumulator + 1e-12 >= step; ++i) {
        this->impl->accumulator = std::max(0.0, this->impl->accumulator - step);
        this->impl->wakeVehiclesAfterGeometryChange();
        this->impl->advanceVehicleDrivers(step);
        std::vector<std::pair<Body, JPH::Vec3>> ridden;
        for (std::pair<const Body, Impl::VehicleRecord> &entry : this->impl->vehicles)
            if (entry.second.crashed) this->impl->advanceCrashed(entry.first, entry.second, step);
            else if (entry.second.motorcycle)
                ridden.emplace_back(entry.first, this->impl->system.GetBodyInterface().GetLinearVelocity(this->impl->bodies.at(entry.first)));
        for (std::pair<const Ragdoll, Impl::RagdollRecord> &entry : this->impl->ragdolls) {
            this->impl->leaveVehicle(entry.second, step);
            for (std::size_t part = 0; part < entry.second.parts.size(); ++part)
                this->impl->system.GetBodyInterface().GetPositionAndRotation(entry.second.parts[part], entry.second.previous[part].first,
                                                                             entry.second.previous[part].second);
        }
        this->impl->findHits(static_cast<float>(step));
        for (std::pair<const Character, Impl::CharacterRecord> &entry : this->impl->characters)
            this->impl->advanceCharacter(entry.second, static_cast<float>(step));
        if (this->impl->system.Update(static_cast<float>(step), 1, &this->impl->allocator, &this->impl->jobs) != JPH::EPhysicsUpdateError::None) return false;
        this->impl->watchMotorbikes(ridden, static_cast<float>(step));
        for (std::pair<const Body, Impl::VehicleRecord> &entry : this->impl->vehicles)
            this->impl->syncVehicleProxies(entry.first, entry.second);
    }
    return true;
}
}
