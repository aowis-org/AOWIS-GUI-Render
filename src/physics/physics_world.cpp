#include "physics_world.h"
#include "vehicle_tire_grip.h"
#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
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
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/VehicleCollisionTester.h>
#include <Jolt/Physics/Vehicle/TrackedVehicleController.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <algorithm>
#include <cmath>
#include <mutex>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace aowis::physics {
namespace {
std::mutex runtimeMutex;
unsigned runtimeUsers = 0;
class Runtime {
public:
    Runtime() {
        std::lock_guard<std::mutex> lock(runtimeMutex);
        if (runtimeUsers == 0) {
            if (JPH::Factory::sInstance) throw std::runtime_error("Jolt runtime already owned externally");
            JPH::RegisterDefaultAllocator();
            JPH::Factory::sInstance = new JPH::Factory();
            JPH::RegisterTypes();
        }
        ++runtimeUsers;
    }
    ~Runtime() {
        std::lock_guard<std::mutex> lock(runtimeMutex);
        if (--runtimeUsers == 0) {
            JPH::UnregisterTypes();
            delete JPH::Factory::sInstance;
            JPH::Factory::sInstance = nullptr;
        }
    }
};
constexpr JPH::ObjectLayer CharacterObstacleLayer = 2;
class Layers final : public JPH::BroadPhaseLayerInterface {
public:
    JPH::uint GetNumBroadPhaseLayers() const override { return 3; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override { return JPH::BroadPhaseLayer(static_cast<JPH::uint8>(layer)); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char *GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override { return layer == JPH::BroadPhaseLayer(0) ? "Static" :
        (layer == JPH::BroadPhaseLayer(1) ? "Dynamic" : "Character only"); }
#endif
};
class Broad final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::BroadPhaseLayer b) const override { return a != CharacterObstacleLayer && b != JPH::BroadPhaseLayer(CharacterObstacleLayer)
            && (a != 0 || b != JPH::BroadPhaseLayer(0)); }
};
class Pair final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override { return a != CharacterObstacleLayer && b != CharacterObstacleLayer && (a != 0 || b != 0); }
};
bool valid(Vector v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z) && std::abs(v.x) < 1e6 && std::abs(v.y) < 1e6 && std::abs(v.z) < 1e6; }
}
struct World::Impl {
    Runtime runtime;
    Layers layers;
    Broad broad;
    Pair pair;
    JPH::TempAllocatorImpl allocator{16 * 1024 * 1024};
    JPH::JobSystemSingleThreaded jobs{JPH::cMaxPhysicsJobs};
    JPH::PhysicsSystem system;
    std::unordered_map<Body, JPH::BodyID> bodies;
    // Constraints refer to their chassis bodies and are also registered
    // step listeners; detach both before removing/destroying a body.
    struct VehicleRecord {
        JPH::Ref<JPH::VehicleConstraint> constraint;
        VehicleTrackedDrive requested;
        std::array<WheelCollisionShape, 4> wheels;
        std::array<JPH::BodyID, 4> wheelProxies;
        JPH::BodyID fenderProxy;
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
        for (std::size_t i = 0; i < vehicle.wheels.size(); ++i) {
            const auto &wheel = vehicle.wheels[i];
            Vector center = wheel.center;
            if (!nominal) {
                const auto suspension = vehicleWheelSuspension(wheel.radius);
                const double length = vehicle.constraint->GetWheel(static_cast<JPH::uint>(i))->GetSuspensionLength();
                if (std::isfinite(length))
                    center.y += suspension.nominalLength - std::clamp(length, suspension.minLength, suspension.maxLength);
            }
            interface.SetPositionAndRotation(vehicle.wheelProxies[i], origin + rotation * vector(center),
                                             axle, JPH::EActivation::DontActivate);
        }
        if (!vehicle.fenderProxy.IsInvalid())
            interface.SetPositionAndRotation(vehicle.fenderProxy, origin, rotation, JPH::EActivation::DontActivate);
    }
    void detachVehicle(Body handle) {
        const auto it = this->vehicles.find(handle);
        if (it == this->vehicles.end()) return;
        this->system.RemoveStepListener(it->second.constraint.GetPtr());
        this->system.RemoveConstraint(it->second.constraint.GetPtr());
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
        for (const auto &entry : this->vehicles)
            interface.ActivateBody(this->bodies.at(entry.first));
        this->vehicleContactsDirty = false;
    }
    static VehicleTrackedDrive appliedDriver(const JPH::TrackedVehicleController &controller) {
        return {controller.GetForwardInput(), controller.GetLeftRatio(),
                controller.GetRightRatio(), controller.GetBrakeInput()};
    }
    void updateVehicleDriver(Body handle, VehicleRecord &vehicle) {
        JPH::TrackedVehicleController *controller =
            static_cast<JPH::TrackedVehicleController *>(vehicle.constraint->GetController());
        VehicleTrackedDrive command = vehicle.requested;
        JPH::BodyInterface &interface = this->system.GetBodyInterface();
        const JPH::BodyID id = this->bodies.at(handle);
        // Only intervene on equal-ratio driving on the ground. Keep the
        // new, now-working steering mapping and emergency parking intact.
        if (command.brake == 0.0f && command.throttle != 0.0f &&
            std::abs(command.leftRatio-command.rightRatio) <= 0.001f) {
            unsigned grounded = 0;
            for (JPH::uint i=0; i<4; ++i)
                if (vehicle.constraint->GetWheel(i)->HasContact()) ++grounded;
            if (grounded >= 2) {
                JPH::RVec3 position;
                JPH::Quat rotation;
                JPH::Vec3 linear, angular;
                interface.GetPositionAndRotation(id, position, rotation);
                interface.GetLinearAndAngularVelocity(id, linear, angular);
                const double yaw = angular.Dot(rotation * JPH::Vec3::sAxisY());
                const double side = linear.Dot(rotation * JPH::Vec3::sAxisX());
                command = vehicleStraightRecovery(vehicle.requested,yaw,side,true);
            }
        }
        if (sameVehicleDrive(appliedDriver(*controller), command)) return;
        controller->SetDriverInput(command.throttle, command.leftRatio,
            command.rightRatio, command.brake);
        interface.ActivateBody(id);
    }
    void advanceVehicleDrivers() {
        for (auto &entry : this->vehicles)
            if (entry.second.requested.brake == 0.0f)
                updateVehicleDriver(entry.first, entry.second);
    }
    JPH::Ref<JPH::CharacterVirtual> character;
    Character characterHandle = 0;
    Vector characterDesiredVelocity;
    Vector characterActualVelocity;
    bool characterJumpPending = false;
    bool characterContactsDirty = false;
    Body next = 1;
    double accumulator = 0;
    Impl() {
        this->system.Init(4096, 0, 8192, 8192, this->layers, this->broad, this->pair);
        this->system.SetGravity(JPH::Vec3(0, -9.81f, 0));
    }
    void refreshCharacterContacts() {
        this->character->RefreshContacts(JPH::BroadPhaseLayerFilter(),
                                         JPH::ObjectLayerFilter(),
                                         JPH::BodyFilter(), JPH::ShapeFilter(), this->allocator);
        this->characterContactsDirty = false;
    }
    void advanceCharacter(float seconds) {
        if (this->characterHandle == 0) return;
        // Streaming terrain may have replaced the body that supported us.
        if (this->characterContactsDirty) refreshCharacterContacts();
        this->character->UpdateGroundVelocity();
        const JPH::Vec3 gravity = this->system.GetGravity();
        const JPH::Vec3 current = this->character->GetLinearVelocity();
        const JPH::Vec3 groundVelocity = this->character->GetGroundVelocity();
        const bool supported = this->character->GetGroundState() == JPH::CharacterBase::EGroundState::OnGround
                               && current.GetY() <= groundVelocity.GetY() + 0.1f;
        const JPH::Vec3 horizontal(static_cast<float>(this->characterDesiredVelocity.x), 0,
                                  static_cast<float>(this->characterDesiredVelocity.z));
        JPH::Vec3 baseVelocity = supported ? groundVelocity : JPH::Vec3(0, current.GetY(), 0);
        if (this->characterJumpPending && supported)
            baseVelocity += JPH::Vec3(0, 4.5f, 0);
        this->characterJumpPending = false;
        this->character->SetLinearVelocity(this->character->CancelVelocityTowardsSteepSlopes(horizontal)
                                           + baseVelocity + gravity * seconds);
        const JPH::RVec3 previous = this->character->GetPosition();
        const JPH::CharacterVirtual::ExtendedUpdateSettings settings;
        this->character->ExtendedUpdate(seconds, gravity, settings,
                                        JPH::BroadPhaseLayerFilter(),
                                        JPH::ObjectLayerFilter(),
                                        JPH::BodyFilter(), JPH::ShapeFilter(), this->allocator);
        const JPH::RVec3 currentPosition = this->character->GetPosition();
        this->characterActualVelocity = {(currentPosition.GetX() - previous.GetX()) / seconds,
                                        (currentPosition.GetY() - previous.GetY()) / seconds,
                                        (currentPosition.GetZ() - previous.GetZ()) / seconds};
    }
    Body addDynamicBody(const JPH::Shape *shape, const BodyState &initial, double massKg);
    ~Impl() {
        this->character = nullptr;
        while (!this->vehicles.empty()) detachVehicle(this->vehicles.begin()->first);
        JPH::BodyInterface &interface = this->system.GetBodyInterface();
        for (const auto &entry : this->bodies) { interface.RemoveBody(entry.second); interface.DestroyBody(entry.second); }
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
    JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    const JPH::BodyID id = interface.CreateAndAddBody(settings, dynamic ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
    if (id.IsInvalid()) return 0;
    const Body handle = this->impl->next++;
    this->impl->bodies.emplace(handle, id);
    this->impl->characterContactsDirty = true;
    this->impl->vehicleContactsDirty = true;
    return handle;
}
World::Body World::Impl::addDynamicBody(const JPH::Shape *shape, const BodyState &initial, double massKg) {
    if (!valid(initial.center) || !valid(initial.axisX) || !valid(initial.axisY) || !valid(initial.axisZ) ||
        !valid(initial.linearVelocity) || !valid(initial.angularVelocity) ||
        std::hypot(initial.linearVelocity.x, initial.linearVelocity.y, initial.linearVelocity.z) > 50.01 ||
        std::hypot(initial.angularVelocity.x, initial.angularVelocity.y, initial.angularVelocity.z) > 20.01 ||
        !std::isfinite(massKg) || massKg < 0.1 || massKg > 1e6) return 0;

    const auto vec3 = [](Vector v) {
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
    this->characterContactsDirty = true;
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

World::Body World::addDynamicVehicleBody(const VehicleCollisionShape &shape, const BodyState &initial,
    double massKg, const VehicleWheelStates *previousWheels) {
    if (previousWheels)
        for (const VehicleWheelState &wheel : *previousWheels)
            if (!std::isfinite(wheel.rotationAngle)) return 0;
    const auto validPart = [](Vector v) {
        return valid(v) && std::min({v.x, v.y, v.z}) >= 0.001 &&
            std::max({v.x, v.y, v.z}) <= 50.0;
    };
    const auto validOffset = [](Vector v) {
        return valid(v) && std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)}) <= 50.0;
    };
    if (!validOffset(shape.chassisCenter) || !validPart(shape.chassisHalfExtent)) return 0;
    for (const WheelCollisionShape &wheel : shape.wheels) {
        if (!validOffset(wheel.center) || !validPart({wheel.halfWidth, wheel.radius, wheel.radius})) return 0;
    }
    if (shape.characterBoxes.size() > 32) return 0;
    for (const VehicleCharacterBox &part : shape.characterBoxes)
        if (!validOffset(part.center) || !validPart(part.halfExtent) ||
            !std::isfinite(part.pitchRadians)) return 0;
    const auto vec3 = [](Vector v) {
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
    // The hull is above the tires; use a provisional lower mass centre for
    // stable support without changing the model/physics shape origin.
    const float lowerBy = static_cast<float>(std::min(0.2, 0.2 * shape.chassisHalfExtent.y));
    const JPH::OffsetCenterOfMassShapeSettings offset(
        JPH::Vec3(0, -lowerBy - static_cast<float>(shape.chassisCenter.y), 0),
        translatedShape.Get().GetPtr());
    const JPH::ShapeSettings::ShapeResult hull = offset.Create();
    if (hull.HasError()) return 0;

    JPH::VehicleConstraintSettings settings;
    settings.mUp = JPH::Vec3::sAxisY();
    settings.mForward = -JPH::Vec3::sAxisZ();
    // A SHERP has no steerable axles. Use Jolt's tracked controller as
    // two coupled wheel groups, without adding any physical track shape.
    JPH::Ref<JPH::TrackedVehicleControllerSettings> controllerSettings = new JPH::TrackedVehicleControllerSettings();
    controllerSettings->mEngine.mMaxTorque = static_cast<float>(0.12 * massKg);
    controllerSettings->mEngine.mMinRPM = 800.0f;
    controllerSettings->mEngine.mMaxRPM = 3200.0f;
    // A low-range prototype transmission, not a measured SHERP gearbox.
    controllerSettings->mTransmission.mGearRatios = {5.0f};
    controllerSettings->mTransmission.mReverseGearRatios = {-6.0f};
    controllerSettings->mTransmission.mShiftUpRPM = 2800.0f;
    controllerSettings->mTransmission.mShiftDownRPM = 1200.0f;
    for (JPH::uint side = 0; side < 2; ++side) {
        JPH::VehicleTrackSettings &track = controllerSettings->mTracks[side];
        track.mDrivenWheel = side;
        track.mWheels = {side, side + 2};
        const double radius = shape.wheels[side].radius;
        // Two wheels per side, each approximated as 5% of total mass.
        // Inertia is reflected to the directly driven wheel.
        track.mInertia = static_cast<float>(0.05 * massKg * radius * radius);
        track.mMaxBrakeTorque = static_cast<float>(0.5 * massKg * 9.81 * radius);
        track.mDifferentialRatio = 6.0f;
    }
    settings.mController = controllerSettings.GetPtr();
    // Lateral scrub moment scales with wheelbase, whereas longitudinal
    // traction's turning moment scales with track width. Compute the
    // coefficient from the actual axle centres rather than chassis bounds.
    const double trackWidth = 0.5 * (std::abs(shape.wheels[1].center.x-shape.wheels[0].center.x) +
                                    std::abs(shape.wheels[3].center.x-shape.wheels[2].center.x));
    const double wheelbase = 0.5 * (std::abs(shape.wheels[2].center.z-shape.wheels[0].center.z) +
                                   std::abs(shape.wheels[3].center.z-shape.wheels[1].center.z));
    const float scrubGrip = vehicleScrubGripForGeometry(trackWidth, wheelbase);
    for (const WheelCollisionShape &part : shape.wheels) {
        JPH::Ref<JPH::WheelSettingsTV> wheel = new JPH::WheelSettingsTV();
        // Scale suspension travel to the tire size, with nominal ride
        // height near the original GLB wheel centre at equilibrium.
        const WheelSuspensionGeometry suspension = vehicleWheelSuspension(part.radius);
        wheel->mPosition = vec3({part.center.x, part.center.y + suspension.nominalLength, part.center.z});
        wheel->mSuspensionDirection = -JPH::Vec3::sAxisY();
        wheel->mSteeringAxis = JPH::Vec3::sAxisY();
        wheel->mWheelUp = settings.mUp;
        wheel->mWheelForward = settings.mForward;
        wheel->mRadius = static_cast<float>(part.radius);
        wheel->mWidth = static_cast<float>(2.0 * part.halfWidth);
        wheel->mSuspensionMinLength = static_cast<float>(suspension.minLength);
        wheel->mSuspensionMaxLength = static_cast<float>(suspension.maxLength);
        wheel->mSuspensionSpring = JPH::SpringSettings(JPH::ESpringMode::FrequencyAndDamping, 2.6f, 0.8f);
        // Baseline tire coefficients. The per-contact friction callback
        // below allows steering scrub without sacrificing straight-line grip.
        wheel->mLongitudinalFriction = VehicleLongitudinalGrip;
        wheel->mLateralFriction = scrubGrip;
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
        for (std::size_t i = 0; i < previousWheels->size(); ++i) {
            constexpr double turn = 6.2831853071795864769;
            double angle = std::fmod((*previousWheels)[i].rotationAngle, turn);
            if (angle < 0) angle += turn;
            constraint->GetWheel(static_cast<JPH::uint>(i))->SetRotationAngle(static_cast<float>(angle));
        }
    // Cast the actual cylinder width and radius along each suspension, not
    // merely a vertical ray. Jolt excludes the owning body from the cast.
    constraint->SetVehicleCollisionTester(new JPH::VehicleCollisionTesterCastCylinder(1));
    constraint->SetNumStepsBetweenCollisionTestActive(1);
    constraint->SetNumStepsBetweenCollisionTestInactive(1);
    JPH::TrackedVehicleController *controller =
        static_cast<JPH::TrackedVehicleController *>(constraint->GetController());
    controller->SetDriverInput(0.0f, 1.0f, 1.0f, 1.0f);
    // Jolt invokes its friction-combination callback for each contacted
    // wheel during the simulation step. This only changes friction limits;
    // the solver applies contact impulses, never a synthetic yaw/velocity
    // correction. Capture non-owning pointers whose lifetime is the
    // constraint's own lifetime (detached before the body is destroyed).
    const JPH::Body *chassisBody = constraint->GetVehicleBody();
    constraint->SetCombineFriction([chassisBody, controller, scrubGrip](
        JPH::uint, float &longitudinal, float &lateral,
        const JPH::Body &surfaceBody, const JPH::SubShapeID &) {
        const JPH::Quat rotation = chassisBody->GetRotation();
        const JPH::Vec3 right = rotation * JPH::Vec3::sAxisX();
        const JPH::Vec3 up = rotation * JPH::Vec3::sAxisY();
        const JPH::Vec3 surfaceVelocity = surfaceBody.IsStatic() ? JPH::Vec3::sZero()
                                                               : surfaceBody.GetLinearVelocity();
        const double sideSpeed = (chassisBody->GetLinearVelocity() - surfaceVelocity).Dot(right);
        const double yawRate = chassisBody->GetAngularVelocity().Dot(up);
        const float surfaceGrip = surfaceBody.GetFriction();
        longitudinal = vehicleCombinedGrip(longitudinal, surfaceGrip);
        lateral = vehicleCombinedGrip(vehicleLateralGrip(controller->GetLeftRatio(),
            controller->GetRightRatio(), sideSpeed, yawRate, scrubGrip), surfaceGrip);
    });
    // The rigid chassis still owns the only simulated mass. Separate
    // kinematic query bodies are visible to CharacterVirtual, but not to
    // rigid-body broad/narrow phase pairs, wheel casts or chase-camera casts.
    Impl::VehicleRecord record{constraint, {}, shape.wheels, {}, {}};
    JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    const auto addProxy = [&](const JPH::Shape *proxyShape) {
        const JPH::BodyCreationSettings proxy(proxyShape,
            JPH::RVec3(initial.center.x, initial.center.y, initial.center.z),
            JPH::Quat::sIdentity(), JPH::EMotionType::Kinematic, CharacterObstacleLayer);
        return interface.CreateAndAddBody(proxy, JPH::EActivation::DontActivate);
    };
    const auto rollbackProxies = [&]() {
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
    for (std::size_t i = 0; i < shape.wheels.size(); ++i) {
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
    if (!shape.characterBoxes.empty()) {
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
    const auto it = this->impl->bodies.find(body);
    if (it == this->impl->bodies.end()) return false;
    const JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    JPH::RVec3 position;
    JPH::Quat rotation;
    JPH::Vec3 linear, angular;
    interface.GetPositionAndRotation(it->second, position, rotation);
    interface.GetLinearAndAngularVelocity(it->second, linear, angular);
    const auto vector = [](JPH::Vec3 value) {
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
    const auto it = this->impl->vehicles.find(body);
    if (it == this->impl->vehicles.end()) return false;
    VehicleWheelStates states{};
    for (std::size_t i = 0; i < states.size(); ++i) {
        const JPH::Wheel *wheel = it->second.constraint->GetWheel(static_cast<JPH::uint>(i));
        VehicleWheelState state;
        state.suspensionLength = wheel->GetSuspensionLength();
        state.rotationAngle = wheel->GetRotationAngle();
        state.angularVelocity = wheel->GetAngularVelocity();
        state.grounded = wheel->HasContact();
        if (!std::isfinite(state.suspensionLength) || !std::isfinite(state.rotationAngle) ||
            !std::isfinite(state.angularVelocity)) return false;
        states[i] = state;
    }
    result = states;
    return true;
}

bool World::setVehicleDriveInput(Body body, VehicleDriveInput input) {
    const auto command = vehicleTrackedDrive(input);
    const auto it = this->impl->vehicles.find(body);
    if (!command || it == this->impl->vehicles.end()) return false;
    Impl::VehicleRecord &vehicle = it->second;
    if (sameVehicleDrive(vehicle.requested,*command)) return true;
    vehicle.requested = *command;
    // Apply changed requests immediately, including parking. Later fixed
    // steps recompute only the actual command, not the driver's request.
    this->impl->updateVehicleDriver(body,vehicle);
    return true;
}

bool World::vehicleDriveState(Body body, VehicleDriveState &result) const {
    const auto it = this->impl->vehicles.find(body);
    if (it == this->impl->vehicles.end()) return false;
    const JPH::TrackedVehicleController *controller =
        static_cast<const JPH::TrackedVehicleController *>(it->second.constraint->GetController());
    result = {it->second.requested, Impl::appliedDriver(*controller)};
    return true;
}

void World::parkVehicles() {
    for (const auto &entry : this->impl->vehicles)
        setVehicleDriveInput(entry.first, {});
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
    JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    const JPH::BodyID id = interface.CreateAndAddBody(settings, JPH::EActivation::DontActivate);
    if (id.IsInvalid()) return 0;
    const Body handle = this->impl->next++;
    this->impl->bodies.emplace(handle, id);
    this->impl->characterContactsDirty = true;
    this->impl->vehicleContactsDirty = true;
    return handle;
}
bool World::remove(Body body) {
    const auto it = this->impl->bodies.find(body);
    if (it == this->impl->bodies.end()) return false;
    this->impl->detachVehicle(body);
    JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    interface.RemoveBody(it->second);
    interface.DestroyBody(it->second);
    this->impl->bodies.erase(it);
    this->impl->characterContactsDirty = true;
    this->impl->vehicleContactsDirty = true;
    return true;
}
double World::cameraCastFraction(Vector start, Vector end, double radius, Body ignored) const {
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
    const auto it = this->impl->bodies.find(ignored);
    const JPH::IgnoreSingleBodyFilter filter(it == this->impl->bodies.end() ? JPH::BodyID() : it->second);
    this->impl->system.GetNarrowPhaseQuery().CastShape(cast, settings, origin, collector,
        this->impl->system.GetDefaultBroadPhaseLayerFilter(1),
        this->impl->system.GetDefaultLayerFilter(1), filter);
    return collector.HadHit() ? std::clamp(static_cast<double>(collector.mHit.mFraction), 0.0, 1.0) : 1.0;
}

bool World::position(Body body, Vector &result) const {
    const auto it = this->impl->bodies.find(body);
    if (it == this->impl->bodies.end()) return false;
    const JPH::RVec3 p = this->impl->system.GetBodyInterface().GetPosition(it->second);
    result = {p.GetX(), p.GetY(), p.GetZ()};
    return true;
}
World::Character World::addCharacter(Vector feet, double radius_m, double height_m) {
    if (this->impl->characterHandle != 0 || !valid(feet) ||
        !std::isfinite(radius_m) || !std::isfinite(height_m) ||
        radius_m < 0.05 || radius_m > 2.0 || height_m <= 2.0 * radius_m || height_m > 5.0) return 0;

    // Jolt expects the base of the character shape at its local origin.
    const float radius = static_cast<float>(radius_m);
    const float halfHeight = static_cast<float>(height_m * 0.5);
    if (halfHeight <= radius) return 0;
    const JPH::RefConst<JPH::Shape> capsule = new JPH::CapsuleShape(halfHeight - radius, radius);
    const JPH::RotatedTranslatedShapeSettings translated(JPH::Vec3(0, halfHeight, 0),
                                                         JPH::Quat::sIdentity(), capsule.GetPtr());
    const JPH::ShapeSettings::ShapeResult shape = translated.Create();
    if (shape.HasError()) return 0;

    JPH::CharacterVirtualSettings settings;
    settings.mShape = shape.Get().GetPtr();
    settings.mSupportingVolume = JPH::Plane(JPH::Vec3::sAxisY(), -radius);
    settings.mMaxSlopeAngle = JPH::DegreesToRadians(45.0f);
    settings.mEnhancedInternalEdgeRemoval = true;
    this->impl->character = new JPH::CharacterVirtual(&settings, JPH::RVec3(feet.x, feet.y, feet.z),
                                                      JPH::Quat::sIdentity(), &this->impl->system);
    this->impl->characterHandle = this->impl->next++;
    this->impl->characterDesiredVelocity = {};
    this->impl->characterActualVelocity = {};
    this->impl->characterJumpPending = false;
    this->impl->refreshCharacterContacts();
    return this->impl->characterHandle;
}
bool World::removeCharacter(Character character) {
    if (character == 0 || character != this->impl->characterHandle) return false;
    this->impl->character = nullptr;
    this->impl->characterHandle = 0;
    this->impl->characterDesiredVelocity = {};
    this->impl->characterActualVelocity = {};
    this->impl->characterJumpPending = false;
    this->impl->characterContactsDirty = false;
    return true;
}
bool World::setCharacterVelocity(Character character, Vector horizontal_mps) {
    if (character == 0 || character != this->impl->characterHandle || !valid(horizontal_mps) ||
        horizontal_mps.y != 0 || std::hypot(horizontal_mps.x, horizontal_mps.z) > 20.0) return false;
    this->impl->characterDesiredVelocity = horizontal_mps;
    return true;
}
bool World::requestCharacterJump(Character character) {
    if (character == 0 || character != this->impl->characterHandle) return false;
    if (this->impl->character->GetGroundState() != JPH::CharacterBase::EGroundState::OnGround) return false;
    this->impl->characterJumpPending = true;
    return true;
}
bool World::characterState(Character character, CharacterState &result) const {
    if (character == 0 || character != this->impl->characterHandle) return false;
    const JPH::RVec3 p = this->impl->character->GetPosition();
    result.feet = {p.GetX(), p.GetY(), p.GetZ()};
    result.velocity = this->impl->characterActualVelocity;
    switch (this->impl->character->GetGroundState()) {
    case JPH::CharacterBase::EGroundState::OnGround: result.ground = CharacterGroundState::OnGround; break;
    case JPH::CharacterBase::EGroundState::OnSteepGround: result.ground = CharacterGroundState::OnSteepGround; break;
    case JPH::CharacterBase::EGroundState::NotSupported: result.ground = CharacterGroundState::NotSupported; break;
    case JPH::CharacterBase::EGroundState::InAir: result.ground = CharacterGroundState::InAir; break;
    }
    return true;
}
bool World::advance(double seconds) {
    if (!std::isfinite(seconds) || seconds < 0) return false;
    constexpr double step = 1.0 / 60.0;
    this->impl->accumulator = std::min(this->impl->accumulator + seconds, 8 * step);
    for (int i = 0; i < 8 && this->impl->accumulator + 1e-12 >= step; ++i) {
        this->impl->accumulator = std::max(0.0, this->impl->accumulator - step);
        this->impl->wakeVehiclesAfterGeometryChange();
        this->impl->advanceVehicleDrivers();
        this->impl->advanceCharacter(static_cast<float>(step));
        if (this->impl->system.Update(static_cast<float>(step), 1, &this->impl->allocator, &this->impl->jobs) != JPH::EPhysicsUpdateError::None) return false;
        for (auto &entry : this->impl->vehicles)
            this->impl->syncVehicleProxies(entry.first, entry.second);
    }
    return true;
}
}
