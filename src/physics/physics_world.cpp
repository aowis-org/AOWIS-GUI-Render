#include "physics_world.h"
#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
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
    Body next = 1;
    double accumulator = 0;
    Impl() {
        this->system.Init(4096, 0, 8192, 8192, this->layers, this->broad, this->pair);
        this->system.SetGravity(JPH::Vec3(0, -9.81f, 0));
    }
    ~Impl() {
        JPH::BodyInterface &interface = this->system.GetBodyInterface();
        for (const auto &entry : this->bodies) { interface.RemoveBody(entry.second); interface.DestroyBody(entry.second); }
    }
};
World::World() : impl(std::make_unique<Impl>()) {}
World::~World() = default;
World::Body World::addBox(Vector center, Vector halfExtent, bool dynamic) {
    if (!valid(center) || !valid(halfExtent) || std::min({halfExtent.x, halfExtent.y, halfExtent.z}) < 0.001) return 0;
    const JPH::Vec3 extent(static_cast<float>(halfExtent.x), static_cast<float>(halfExtent.y), static_cast<float>(halfExtent.z));
    JPH::BodyCreationSettings settings(new JPH::BoxShape(extent, std::min(0.05f, 0.5f * std::min({extent.GetX(), extent.GetY(), extent.GetZ()}))), JPH::RVec3(center.x, center.y, center.z), JPH::Quat::sIdentity(), dynamic ? JPH::EMotionType::Dynamic : JPH::EMotionType::Static, dynamic ? 1 : 0);
    JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    const JPH::BodyID id = interface.CreateAndAddBody(settings, dynamic ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
    if (id.IsInvalid()) return 0;
    const Body handle = this->impl->next++;
    this->impl->bodies.emplace(handle, id);
    return handle;
}
bool World::remove(Body body) {
    const auto it = this->impl->bodies.find(body);
    if (it == this->impl->bodies.end()) return false;
    JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    interface.RemoveBody(it->second);
    interface.DestroyBody(it->second);
    this->impl->bodies.erase(it);
    return true;
}
bool World::position(Body body, Vector &result) const {
    const auto it = this->impl->bodies.find(body);
    if (it == this->impl->bodies.end()) return false;
    const JPH::RVec3 p = this->impl->system.GetBodyInterface().GetPosition(it->second);
    result = {p.GetX(), p.GetY(), p.GetZ()};
    return true;
}
bool World::advance(double seconds) {
    if (!std::isfinite(seconds) || seconds < 0) return false;
    constexpr double step = 1.0 / 60.0;
    this->impl->accumulator = std::min(this->impl->accumulator + seconds, 8 * step);
    for (int i = 0; i < 8 && this->impl->accumulator + 1e-12 >= step; ++i) {
        this->impl->accumulator = std::max(0.0, this->impl->accumulator - step);
        if (this->impl->system.Update(static_cast<float>(step), 1, &this->impl->allocator, &this->impl->jobs) != JPH::EPhysicsUpdateError::None) return false;
    }
    return true;
}
}
