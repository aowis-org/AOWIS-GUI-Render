#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <cmath>
#include <iostream>

namespace {
class Layers final : public JPH::BroadPhaseLayerInterface {
public:
    JPH::uint GetNumBroadPhaseLayers() const override { return 1; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer) const override { return JPH::BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char *GetBroadPhaseLayerName(JPH::BroadPhaseLayer) const override { return "Default"; }
#endif
};
class BroadFilter final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer, JPH::BroadPhaseLayer) const override { return true; }
};
class PairFilter final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override { return a != 0 || b != 0; }
};

bool run() {
    Layers layers;
    BroadFilter broad;
    PairFilter pairs;
    JPH::TempAllocatorImpl allocator(4 * 1024 * 1024);
    JPH::JobSystemSingleThreaded jobs(JPH::cMaxPhysicsJobs);
    JPH::PhysicsSystem physics;
    physics.Init(128, 0, 256, 256, layers, broad, pairs);
    physics.SetGravity(JPH::Vec3(0, -9.81f, 0));
    JPH::BodyInterface &bodies = physics.GetBodyInterface();
    JPH::BodyCreationSettings ground(new JPH::BoxShape(JPH::Vec3(10, 0.5f, 10)), JPH::RVec3(0, -0.5, 0), JPH::Quat::sIdentity(), JPH::EMotionType::Static, 0);
    JPH::BodyCreationSettings falling(new JPH::BoxShape(JPH::Vec3(0.5f, 0.5f, 0.5f)), JPH::RVec3(0, 5, 0), JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, 1);
    falling.mRestitution = 0;
    const JPH::BodyID floor = bodies.CreateAndAddBody(ground, JPH::EActivation::DontActivate);
    const JPH::BodyID box = bodies.CreateAndAddBody(falling, JPH::EActivation::Activate);
    bool ok = !floor.IsInvalid() && !box.IsInvalid();
    if (ok) {
        physics.OptimizeBroadPhase();
        for (int i = 0; i < 360; ++i) {
            if (physics.Update(1.0f / 60.0f, 1, &allocator, &jobs) != JPH::EPhysicsUpdateError::None) { ok = false; break; }
            if (i == 29) {
                const double y = bodies.GetPosition(box).GetY();
                ok = ok && y > 3.0 && y < 4.5 && bodies.GetLinearVelocity(box).GetY() < -3.0f;
            }
        }
        const double y = bodies.GetPosition(box).GetY();
        const float speed = bodies.GetLinearVelocity(box).Length();
        ok = ok && std::abs(y - 0.5) < 0.05 && speed < 0.1f && std::abs(bodies.GetPosition(floor).GetY() + 0.5) < 0.001;
        std::cout << "Settled height: " << y << ", speed: " << speed << '\n';
    }
    for (const JPH::BodyID id : {box, floor}) {
        if (!id.IsInvalid()) { bodies.RemoveBody(id); bodies.DestroyBody(id); }
    }
    return ok;
}
}

int main() {
    JPH::RegisterDefaultAllocator();
    JPH::Factory::sInstance = new JPH::Factory();
    JPH::RegisterTypes();
    const bool ok = run();
    JPH::UnregisterTypes();
    delete JPH::Factory::sInstance;
    JPH::Factory::sInstance = nullptr;
    if (!ok) std::cerr << "Jolt physics smoke test failed\n";
    return ok ? 0 : 1;
}
