#include "physics_world.h"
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
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <algorithm>
#include <cmath>
#include <mutex>
#include <stdexcept>
#include <unordered_map>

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
class Layers final : public JPH::BroadPhaseLayerInterface {
public:
    JPH::uint GetNumBroadPhaseLayers() const override { return 2; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override { return JPH::BroadPhaseLayer(static_cast<JPH::uint8>(layer)); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char *GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override { return layer == JPH::BroadPhaseLayer(0) ? "Static" : "Dynamic"; }
#endif
};
class Broad final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::BroadPhaseLayer b) const override { return a != 0 || b != JPH::BroadPhaseLayer(0); }
};
class Pair final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override { return a != 0 || b != 0; }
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
    JPH::Ref<JPH::CharacterVirtual> character;
    Character characterHandle = 0;
    Vector characterDesiredVelocity;
    Vector characterActualVelocity;
    bool characterContactsDirty = false;
    Body next = 1;
    double accumulator = 0;
    Impl() {
        this->system.Init(4096, 0, 8192, 8192, this->layers, this->broad, this->pair);
        this->system.SetGravity(JPH::Vec3(0, -9.81f, 0));
    }
    void refreshCharacterContacts() {
        this->character->RefreshContacts(this->system.GetDefaultBroadPhaseLayerFilter(1),
                                         this->system.GetDefaultLayerFilter(1),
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
        const JPH::Vec3 baseVelocity = supported ? groundVelocity : JPH::Vec3(0, current.GetY(), 0);
        this->character->SetLinearVelocity(this->character->CancelVelocityTowardsSteepSlopes(horizontal)
                                           + baseVelocity + gravity * seconds);
        const JPH::RVec3 previous = this->character->GetPosition();
        const JPH::CharacterVirtual::ExtendedUpdateSettings settings;
        this->character->ExtendedUpdate(seconds, gravity, settings,
                                        this->system.GetDefaultBroadPhaseLayerFilter(1),
                                        this->system.GetDefaultLayerFilter(1),
                                        JPH::BodyFilter(), JPH::ShapeFilter(), this->allocator);
        const JPH::RVec3 currentPosition = this->character->GetPosition();
        this->characterActualVelocity = {(currentPosition.GetX() - previous.GetX()) / seconds,
                                        (currentPosition.GetY() - previous.GetY()) / seconds,
                                        (currentPosition.GetZ() - previous.GetZ()) / seconds};
    }
    Body addDynamicBody(const JPH::Shape *shape, const BodyState &initial, double massKg);
    ~Impl() {
        this->character = nullptr;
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
    return handle;
}

World::Body World::addDynamicBox(Vector halfExtent, const BodyState &initial, double massKg) {
    if (!valid(halfExtent) || std::min({halfExtent.x, halfExtent.y, halfExtent.z}) < 0.001) return 0;
    const JPH::Vec3 extent(static_cast<float>(halfExtent.x), static_cast<float>(halfExtent.y), static_cast<float>(halfExtent.z));
    const JPH::RefConst<JPH::Shape> shape = new JPH::BoxShape(extent,
        std::min(0.05f, 0.5f * std::min({extent.GetX(), extent.GetY(), extent.GetZ()})));
    return this->impl->addDynamicBody(shape.GetPtr(), initial, massKg);
}

World::Body World::addDynamicVehicleBody(const VehicleCollisionShape &shape, const BodyState &initial, double massKg) {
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
    const auto vec3 = [](Vector v) {
        return JPH::Vec3(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z));
    };
    const JPH::Vec3 extent = vec3(shape.chassisHalfExtent);
    JPH::StaticCompoundShapeSettings compound;
    const JPH::RefConst<JPH::Shape> chassis = new JPH::BoxShape(extent,
        std::min(0.05f, 0.5f * std::min({extent.GetX(), extent.GetY(), extent.GetZ()})));
    compound.AddShape(vec3(shape.chassisCenter), JPH::Quat::sIdentity(), chassis.GetPtr());

    // Jolt cylinders use Y as their axial direction. Rotate their axle to X.
    const JPH::Quat wheelRotation = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), JPH::DegreesToRadians(-90.0f));
    for (const WheelCollisionShape &wheel : shape.wheels) {
        const float halfWidth = static_cast<float>(wheel.halfWidth);
        const float radius = static_cast<float>(wheel.radius);
        const JPH::RefConst<JPH::Shape> tire = new JPH::CylinderShape(halfWidth, radius,
            std::min(0.05f, 0.5f * std::min(halfWidth, radius)));
        compound.AddShape(vec3(wheel.center), wheelRotation, tire.GetPtr());
    }
    // StaticCompoundShape means immutable child transforms, not a static
    // body. The body's shape origin remains the original bounding-box
    // centre even though the compound's centre of mass is offset.
    const JPH::ShapeSettings::ShapeResult result = compound.Create();
    if (result.HasError()) return 0;
    return this->impl->addDynamicBody(result.Get().GetPtr(), initial, massKg);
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
    return handle;
}
bool World::remove(Body body) {
    const auto it = this->impl->bodies.find(body);
    if (it == this->impl->bodies.end()) return false;
    JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    interface.RemoveBody(it->second);
    interface.DestroyBody(it->second);
    this->impl->bodies.erase(it);
    this->impl->characterContactsDirty = true;
    return true;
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
    this->impl->refreshCharacterContacts();
    return this->impl->characterHandle;
}
bool World::removeCharacter(Character character) {
    if (character == 0 || character != this->impl->characterHandle) return false;
    this->impl->character = nullptr;
    this->impl->characterHandle = 0;
    this->impl->characterDesiredVelocity = {};
    this->impl->characterActualVelocity = {};
    this->impl->characterContactsDirty = false;
    return true;
}
bool World::setCharacterVelocity(Character character, Vector horizontal_mps) {
    if (character == 0 || character != this->impl->characterHandle || !valid(horizontal_mps) ||
        horizontal_mps.y != 0 || std::hypot(horizontal_mps.x, horizontal_mps.z) > 20.0) return false;
    this->impl->characterDesiredVelocity = horizontal_mps;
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
        this->impl->advanceCharacter(static_cast<float>(step));
        if (this->impl->system.Update(static_cast<float>(step), 1, &this->impl->allocator, &this->impl->jobs) != JPH::EPhysicsUpdateError::None) return false;
    }
    return true;
}
}
