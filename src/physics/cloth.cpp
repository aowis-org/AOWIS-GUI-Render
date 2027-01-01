#include "physics/cloth.h"
#include "physics/jolt_runtime.h"
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodyMotionProperties.h>
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <functional>
#include <map>

namespace aowis::physics {
namespace {
constexpr JPH::ObjectLayer BodyLayer = 0;
constexpr JPH::ObjectLayer ClothLayer = 1;
// Running legs are fast enough to jump through the cloth in a long step.
// Always the same, whatever the frame rate: every change of it disturbs the
// constraints, and cloth flutters as in the wind.
constexpr double StepS = 1.0 / 120.0;
constexpr int MostSteps = 8;
// The most a jerk of the figure throws the cloth per call [m/s].
constexpr float StillMps = 0.3f, StirringMps = 1.1f;
constexpr double SwingOutS = 0.6;
constexpr float MostPull = 1.2f;
// Half of it: whatever gets in on a slope comes out at the top again.
constexpr float GroundDepth = 4.0f;
constexpr std::size_t MostSupports = 6;

class Layers final : public JPH::BroadPhaseLayerInterface {
public:
    JPH::uint GetNumBroadPhaseLayers() const override { return 2; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override { return JPH::BroadPhaseLayer(static_cast<JPH::uint8>(layer)); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char *GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override { return layer == JPH::BroadPhaseLayer(0) ? "Body" : "Cloth"; }
#endif
};
class Broad final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::BroadPhaseLayer b) const override { return JPH::BroadPhaseLayer(static_cast<JPH::uint8>(a)) != b; }
};
class Pair final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override { return a != b; }
};

bool finite(const Cloth::Point &p) {
    return std::all_of(p.begin(), p.end(), [](float v) { return std::isfinite(v) && std::abs(v) < 100.0f; });
}
JPH::Vec3 apply(const Cloth::Transform &m, JPH::Vec3Arg p) {
    return JPH::Vec3(m[0]*p.GetX()+m[1]*p.GetY()+m[2]*p.GetZ()+m[3],
                     m[4]*p.GetX()+m[5]*p.GetY()+m[6]*p.GetZ()+m[7],
                     m[8]*p.GetX()+m[9]*p.GetY()+m[10]*p.GetZ()+m[11]);
}
JPH::Mat44 matrix(const Cloth::Transform &m) {
    return JPH::Mat44(JPH::Vec4(m[0],m[4],m[8],0),JPH::Vec4(m[1],m[5],m[9],0),
                      JPH::Vec4(m[2],m[6],m[10],0),JPH::Vec4(m[3],m[7],m[11],1));
}
}

struct Cloth::Impl {
    JoltRuntime runtime;
    Layers layers;
    Broad broad;
    Pair pair;
    JPH::TempAllocatorImplWithMallocFallback allocator{2 * 1024 * 1024};
    JPH::JobSystemSingleThreaded jobs{JPH::cMaxPhysicsJobs};
    JPH::PhysicsSystem system;
    std::vector<std::uint32_t> particle; // per vertex handed over
    std::vector<std::uint32_t> fixed; // particles without freedom
    std::vector<float> softness; // per particle
    std::vector<float> hold;
    bool limp = false; // some of it has little hold
    std::size_t joint_count = 0;
    struct Limb {
        JPH::BodyID body;
        std::uint8_t joint = 0;
        JPH::Vec3 from, to;
    };
    std::vector<Limb> limbs;
    JPH::BodyID ground;
    struct Solid {
        JPH::BodyID body;
        Point half{};
    };
    std::vector<Solid> supports;
    void setSupports(std::span<const Support> wanted);
    JPH::BodyID cloth;
    std::vector<Transform> last;
    JPH::Vec3 last_velocity = JPH::Vec3::sZero();
    bool started = false;
    float still = 1.0f; // 1 at rest, 0 while walking
    double behind_s = 0.0;
    double calm_s = 0.0; // since the body last moved
    std::vector<JPH::Vec3> before; // positions one step ago
    Material material;
    bool fibres = false;

    static void place(const Limb &limb, const Transform &joint, JPH::Vec3 &centre, JPH::Quat &turn) {
        const JPH::Vec3 a = apply(joint, limb.from), b = apply(joint, limb.to);
        centre = 0.5f * (a + b);
        turn = JPH::Quat::sFromTo(JPH::Vec3::sAxisY(), (b - a).NormalizedOr(JPH::Vec3::sAxisY()));
    }
};

Cloth::Cloth(std::span<const Vertex> vertices, std::span<const std::uint32_t> triangles,
             std::span<const Capsule> capsules, std::size_t joints, const Material &material)
    : Cloth(vertices, triangles, {}, capsules, joints, material) {
}

std::unique_ptr<Cloth> Cloth::fibres(std::span<const Vertex> vertices, std::span<const std::uint32_t> lengths,
                                     std::span<const Capsule> capsules, std::size_t joints, const Material &material) {
    return std::unique_ptr<Cloth>(new Cloth(vertices, {}, lengths, capsules, joints, material));
}

Cloth::Cloth(std::span<const Vertex> vertices, std::span<const std::uint32_t> triangles, std::span<const std::uint32_t> lengths,
             std::span<const Capsule> capsules, std::size_t joints, const Material &material) : impl(std::make_unique<Impl>()) {
    if (vertices.empty() || vertices.size() > 20000 || triangles.empty() == lengths.empty() || triangles.size() % 3 != 0
        || joints == 0 || joints > 256 || capsules.size() > 64
        || !(material.mass_kg > 0.0) || !(material.thickness_m >= 0.0f))
        throw std::invalid_argument("Unusable cloth");
    Impl &own = *this->impl;
    own.material = material;
    own.fibres = !lengths.empty();
    own.joint_count = joints;
    own.system.Init(JPH::uint(capsules.size() + 2 + MostSupports), 0, 1024, 1024, own.layers, own.broad, own.pair);

    JPH::Ref<JPH::SoftBodySharedSettings> shared = new JPH::SoftBodySharedSettings;
    std::map<std::array<long, 3>, std::uint32_t> known;
    std::vector<const Vertex *> particles;
    for (const Vertex &vertex : vertices) {
        if (!finite(vertex.position) || !(vertex.freedom >= 0.0f) || !(vertex.softness >= 0.0f && vertex.softness <= 1.0f)
            || !(vertex.hold >= 0.0f && vertex.hold <= 1.0f))
            throw std::invalid_argument("Unusable cloth vertex");
        if (!lengths.empty()) { // strands stay apart, also where their roots meet
            own.particle.push_back(std::uint32_t(particles.size()));
            particles.push_back(&vertex);
            continue;
        }
        const std::array<long, 3> key{std::lround(vertex.position[0] * 1e5f), std::lround(vertex.position[1] * 1e5f),
                                      std::lround(vertex.position[2] * 1e5f)};
        const std::pair<std::map<std::array<long, 3>, std::uint32_t>::iterator, bool> added =
            known.emplace(key, std::uint32_t(particles.size()));
        if (added.second) particles.push_back(&vertex);
        own.particle.push_back(added.first->second);
    }
    const float inverse_mass = float(double(particles.size()) / material.mass_kg);
    for (std::size_t i = 0; i < joints; ++i)
        shared->mInvBindMatrices.push_back(JPH::SoftBodySharedSettings::InvBind(JPH::uint32(i), JPH::Mat44::sIdentity()));
    for (std::uint32_t i = 0; i < particles.size(); ++i) {
        const Vertex &vertex = *particles[i];
        if (!(vertex.freedom > 0.0f)) own.fixed.push_back(i);
        own.softness.push_back(vertex.softness);
        own.hold.push_back(vertex.hold);
        own.limp = own.limp || vertex.hold < 1.0f;
        shared->mVertices.push_back(JPH::SoftBodySharedSettings::Vertex(
            JPH::Float3(vertex.position[0], vertex.position[1], vertex.position[2]), JPH::Float3(0, 0, 0),
            vertex.freedom > 0.0f ? inverse_mass : 0.0f));
        JPH::SoftBodySharedSettings::Skinned skin(i, vertex.freedom, FLT_MAX, 40.0f);
        JPH::uint used = 0;
        for (std::size_t k = 0; k < 4; ++k) {
            if (!(vertex.weights[k] > 0.0f)) continue;
            if (vertex.joints[k] >= joints) throw std::invalid_argument("Unusable cloth weight");
            skin.mWeights[used++] = JPH::SoftBodySharedSettings::SkinWeight(vertex.joints[k], vertex.weights[k]);
        }
        if (used == 0) throw std::invalid_argument("Unusable cloth weight");
        skin.NormalizeWeights();
        shared->mSkinnedConstraints.push_back(skin);
    }
    for (std::size_t i = 0; i < triangles.size(); i += 3) {
        if (triangles[i] >= vertices.size() || triangles[i+1] >= vertices.size() || triangles[i+2] >= vertices.size())
            throw std::invalid_argument("Unusable cloth triangle");
        const JPH::SoftBodySharedSettings::Face face(own.particle[triangles[i]], own.particle[triangles[i+1]], own.particle[triangles[i+2]]);
        if (face.IsDegenerate()) continue;
        shared->AddFace(face);
    }
    if ((shared->mFaces.empty() && lengths.empty()) || own.fixed.empty()) throw std::invalid_argument("Unusable cloth");
    if (lengths.empty()) {
        // A particle weighs less than a gram, so a compliance only tells above
        // about 1e-3: the material alone never folds as easily as soft parts do.
        constexpr float ShearCompliance = 1.0e-5f, LimpShear = 1.0e-1f, LimpBend = 1.0f;
        const float limper = std::max(1.0f, LimpBend / std::max(material.bend_compliance, 1.0e-9f));
        std::vector<JPH::SoftBodySharedSettings::VertexAttributes> fabric;
        fabric.reserve(own.softness.size());
        for (float soft : own.softness)
            fabric.push_back(JPH::SoftBodySharedSettings::VertexAttributes(1.0e-7f,
                ShearCompliance * std::pow(LimpShear / ShearCompliance, soft), material.bend_compliance * std::pow(limper, soft),
                JPH::SoftBodySharedSettings::ELRAType::GeodesicDistance, 1.03f + 0.10f * soft));
        shared->CreateConstraints(fabric.data(), JPH::uint(fabric.size()), JPH::SoftBodySharedSettings::EBendType::Distance);
    }
    else {
        std::size_t root = 0;
        for (std::uint32_t length : lengths) {
            if (length < 2 || length > vertices.size() - root) throw std::invalid_argument("Unusable strand");
            for (std::uint32_t i = std::uint32_t(root); i + 1 < root + length; ++i) {
                shared->mEdgeConstraints.push_back(JPH::SoftBodySharedSettings::Edge(i, i + 1, 1.0e-7f));
                if (i + 2 < root + length)
                    shared->mEdgeConstraints.push_back(JPH::SoftBodySharedSettings::Edge(i, i + 2, material.bend_compliance));
            }
            root += length;
        }
        if (root != vertices.size()) throw std::invalid_argument("Unusable strand");
        shared->CalculateEdgeLengths();
    }
    shared->Optimize();
    for (std::uint32_t i = 0; i < particles.size(); ++i)
        if (particles[i]->carried) {
            const Point &at = *particles[i]->carried;
            if (!finite(at)) throw std::invalid_argument("Unusable cloth vertex");
            shared->mVertices[i].mPosition = JPH::Float3(at[0], at[1], at[2]);
        }

    JPH::BodyInterface &interface = own.system.GetBodyInterface();
    for (const Capsule &capsule : capsules) {
        const JPH::Vec3 from(float(capsule.from.x), float(capsule.from.y), float(capsule.from.z));
        const JPH::Vec3 to(float(capsule.to.x), float(capsule.to.y), float(capsule.to.z));
        const float length = (to - from).Length();
        if (capsule.joint >= joints || !(capsule.radius > 0.001 && capsule.radius < 2.0) || !(length > 0.001f && length < 5.0f))
            throw std::invalid_argument("Unusable cloth collider");
        JPH::BodyCreationSettings settings(new JPH::CapsuleShape(0.5f * length, float(capsule.radius)), JPH::RVec3::sZero(),
            JPH::Quat::sIdentity(), JPH::EMotionType::Kinematic, BodyLayer);
        settings.mAllowSleeping = false;
        own.limbs.push_back({interface.CreateAndAddBody(settings, JPH::EActivation::Activate), capsule.joint, from, to});
    }
    JPH::BodyCreationSettings floor(new JPH::BoxShape(JPH::Vec3(6.0f, GroundDepth, 6.0f)), JPH::RVec3(0, -GroundDepth, 0),
        JPH::Quat::sIdentity(), JPH::EMotionType::Kinematic, BodyLayer);
    floor.mAllowSleeping = false;
    own.ground = interface.CreateAndAddBody(floor, JPH::EActivation::Activate);
    JPH::SoftBodyCreationSettings settings(shared, JPH::RVec3::sZero(), JPH::Quat::sIdentity(), ClothLayer);
    settings.mNumIterations = own.fibres ? 4 : 6;
    settings.mLinearDamping = material.damping;
    settings.mVertexRadius = material.thickness_m;
    settings.mFriction = 0.15f;
    settings.mMaxLinearVelocity = 25.0f;
    settings.mUpdatePosition = false;
    settings.mAllowSleeping = false;
    own.cloth = interface.CreateAndAddSoftBody(settings, JPH::EActivation::Activate);
    if (own.cloth.IsInvalid()) throw std::invalid_argument("Unusable cloth");
}

Cloth::~Cloth() {
    JPH::BodyInterface &interface = this->impl->system.GetBodyInterface();
    for (const Impl::Limb &limb : this->impl->limbs) {
        interface.RemoveBody(limb.body);
        interface.DestroyBody(limb.body);
    }
    this->impl->setSupports({});
    for (const JPH::BodyID &body : {this->impl->ground, this->impl->cloth}) {
        if (body.IsInvalid()) continue;
        interface.RemoveBody(body);
        interface.DestroyBody(body);
    }
}

void Cloth::Impl::setSupports(std::span<const Support> wanted) {
    JPH::BodyInterface &interface = this->system.GetBodyInterface();
    const std::size_t count = std::min(wanted.size(), MostSupports);
    const std::function<bool(std::size_t)> fits = [&](std::size_t i) { return i < count && this->supports[i].half == wanted[i].half; };
    for (std::size_t i = this->supports.size(); i-- > 0;)
        if (!fits(i)) {
            interface.RemoveBody(this->supports[i].body);
            interface.DestroyBody(this->supports[i].body);
            this->supports.erase(this->supports.begin() + std::ptrdiff_t(i));
        }
    for (std::size_t i = 0; i < count; ++i) {
        const Support &one = wanted[i];
        const bool usable = finite(one.half) && std::all_of(one.place.begin(), one.place.end(), [](float v) { return std::isfinite(v) && std::abs(v) < 100.0f; })
            && *std::min_element(one.half.begin(), one.half.end()) > 0.01f;
        if (!usable) return;
        const JPH::Mat44 place = matrix(one.place);
        const JPH::Quat turn = place.GetRotation().GetQuaternion().Normalized();
        if (i == this->supports.size()) {
            JPH::BodyCreationSettings settings(new JPH::BoxShape(JPH::Vec3(one.half[0], one.half[1], one.half[2]), 0.005f),
                JPH::RVec3(place.GetTranslation()), turn, JPH::EMotionType::Kinematic, BodyLayer);
            settings.mAllowSleeping = false;
            this->supports.push_back({interface.CreateAndAddBody(settings, JPH::EActivation::Activate), one.half});
        }
        else
            interface.SetPositionAndRotation(this->supports[i].body, JPH::RVec3(place.GetTranslation()), turn, JPH::EActivation::Activate);
    }
}

void Cloth::follow(const Cloth &other) {
    Impl &own = *this->impl;
    const Impl &from = *other.impl;
    if (!from.started || from.joint_count != own.joint_count || from.particle != own.particle) return;
    JPH::BodyInterface &interface = own.system.GetBodyInterface();
    own.last = from.last;
    own.last_velocity = from.last_velocity;
    own.behind_s = from.behind_s;
    own.before = from.before;
    own.still = from.still;
    own.started = true;
    for (const Impl::Limb &limb : own.limbs) {
        JPH::Vec3 centre;
        JPH::Quat turn;
        Impl::place(limb, own.last[limb.joint], centre, turn);
        interface.SetPositionAndRotation(limb.body, JPH::RVec3(centre), turn, JPH::EActivation::Activate);
    }
    std::vector<JPH::Mat44> matrices;
    for (const Transform &joint : own.last) matrices.push_back(matrix(joint));
    const JPH::BodyLockRead lock(from.system.GetBodyLockInterface(), from.cloth);
    const JPH::BodyLockWrite target(own.system.GetBodyLockInterface(), own.cloth);
    if (!lock.Succeeded() || !target.Succeeded()) return;
    const JPH::SoftBodyMotionProperties &there = *static_cast<const JPH::SoftBodyMotionProperties *>(lock.GetBody().GetMotionProperties());
    JPH::SoftBodyMotionProperties &cloth = *static_cast<JPH::SoftBodyMotionProperties *>(target.GetBody().GetMotionProperties());
    cloth.SkinVertices(target.GetBody().GetCenterOfMassTransform(), matrices.data(), JPH::uint(matrices.size()), true, own.allocator);
    for (JPH::uint i = 0; i < cloth.GetVertices().size(); ++i) {
        JPH::SoftBodyVertex &vertex = cloth.GetVertex(i);
        const JPH::SoftBodyVertex &as = there.GetVertex(i);
        vertex.mPosition = as.mPosition;
        vertex.mPreviousPosition = as.mPreviousPosition;
        vertex.mVelocity = as.mVelocity;
    }
}

bool Cloth::advance(double seconds, std::span<const Transform> joints, const Motion &motion) {
    Impl &own = *this->impl;
    const JPH::Vec3 velocity(float(motion.velocity.x), float(motion.velocity.y), float(motion.velocity.z));
    if (joints.size() != own.joint_count || !std::isfinite(seconds) || seconds < 0.0 || velocity.IsNaN()
        || !finite(motion.ground) || !finite(motion.upwards)
        || !(motion.reach > 0.0 && motion.reach <= 20.0) || !(velocity.LengthSq() < 1.0e4f) || !(motion.crouch >= 0.0 && motion.crouch <= 1.0))
        return false;
    for (const Transform &joint : joints)
        if (!std::all_of(joint.begin(), joint.end(), [](float v) { return std::isfinite(v) && std::abs(v) < 100.0f; }))
            return false;
    JPH::BodyInterface &interface = own.system.GetBodyInterface();
    const bool restart = motion.restart || !own.started;
    if (restart) {
        own.last.assign(joints.begin(), joints.end());
        own.last_velocity = velocity;
        for (const Impl::Limb &limb : own.limbs) {
            JPH::Vec3 centre;
            JPH::Quat turn;
            Impl::place(limb, joints[limb.joint], centre, turn);
            interface.SetPositionAndRotation(limb.body, JPH::RVec3(centre), turn, JPH::EActivation::Activate);
        }
        own.started = true;
    }
    const JPH::Vec3 upwards(motion.upwards[0], motion.upwards[1], motion.upwards[2]);
    const JPH::Vec3 ground(motion.ground[0], motion.ground[1], motion.ground[2]);
    // Whoever lies, kneels or sits still squeezes cloth between himself and what is below,
    // which would twitch without end: after a while it comes to rest and then stays as it is.
    constexpr float CalmMps = 0.12f, RestRate = 90.0f, UnnoticedM = 0.004f, RoughMps = 0.05f;
    constexpr double RestsS = 2.0;
    float moved = 0.0f;
    for (const Impl::Limb &limb : own.limbs)
        for (const JPH::Vec3 *const end : {&limb.from, &limb.to})
            moved = std::max(moved, (matrix(joints[limb.joint]) * *end - matrix(own.last[limb.joint]) * *end).Length());
    const bool windless = velocity.Length() < RoughMps;
    if (!restart && own.limp && windless && own.calm_s > RestsS) {
        if (moved < UnnoticedM) {
            own.behind_s = 0.0;
            return true;
        }
        own.calm_s = 0.5 * RestsS;
    }
    own.calm_s = restart || !windless || moved > std::max(UnnoticedM, CalmMps * float(seconds)) ? 0.0 : own.calm_s + seconds;
    interface.SetPositionAndRotation(own.ground, JPH::RVec3(motion.grounded ? ground - GroundDepth * upwards : JPH::Vec3(0, -30.0f, 0)),
        motion.grounded ? JPH::Quat::sFromTo(JPH::Vec3::sAxisY(), upwards) : JPH::Quat::sIdentity(), JPH::EActivation::Activate);
    own.setSupports(motion.supports);
    const double early = own.behind_s; // not simulated yet when the last call ended
    const double due = restart ? 0.0 : early + seconds;
    const int wanted = int(due / StepS + 1e-6), steps = std::min(wanted, MostSteps);
    constexpr float step = float(StepS);
    own.behind_s = std::clamp(due - steps * StepS, 0.0, StepS);
    const JPH::Vec3 pull = restart || steps == 0 ? JPH::Vec3::sZero() : (own.last_velocity - velocity) / float(steps);
    const JPH::Vec3 jerk = pull.LengthSq() > MostPull * MostPull / float(steps * steps) ? pull.Normalized() * (MostPull / float(steps)) : pull;
    if (steps > 0) own.last_velocity = velocity;
    // Breathing and shifting the weight hardly stir it; walking does. Coming to
    // a halt it swings out first.
    const float slow = 1.0f - std::clamp((velocity.Length() - StillMps) / (StirringMps - StillMps), 0.0f, 1.0f);
    own.still = restart ? slow : slow < own.still ? slow : own.still + (slow - own.still) * float(1.0 - std::exp(-seconds / SwingOutS));
    const float rest = 1.0f - std::exp(-RestRate * std::clamp(float(own.calm_s) - 0.8f, 0.0f, 1.0f) * step);
    const float crouch = float(motion.crouch);
    const float pull_back = own.fibres ? 1.0f : 1.0f - 0.85f * crouch;
    std::vector<JPH::Mat44> matrices(joints.size());
    std::vector<Transform> between(joints.begin(), joints.end());
    for (int i = restart ? 0 : 1; i <= steps; ++i) {
        // Where there are too few steps for all the time, they still go all the way.
        const float share = i == 0 ? 1.0f : wanted > steps ? float(i) / float(steps) : std::clamp(float((i * StepS - early) / seconds), 0.0f, 1.0f);
        for (std::size_t j = 0; j < joints.size(); ++j) {
            for (std::size_t k = 0; k < 12; ++k)
                between[j][k] = own.last[j][k] + (joints[j][k] - own.last[j][k]) * share;
            matrices[j] = matrix(between[j]);
        }
        {
            const JPH::BodyLockWrite lock(own.system.GetBodyLockInterface(), own.cloth);
            if (!lock.Succeeded()) return false;
            JPH::Body &body = lock.GetBody();
            JPH::SoftBodyMotionProperties &cloth = *static_cast<JPH::SoftBodyMotionProperties *>(body.GetMotionProperties());
            cloth.SetSkinnedMaxDistanceMultiplier(own.fibres ? 1.0f : std::max(1.0f + 3.0f * crouch, 1.0f) * float(motion.reach));
            cloth.SkinVertices(body.GetCenterOfMassTransform(), matrices.data(), JPH::uint(matrices.size()), i == 0, own.allocator);
            if (i == 0 || i == steps) {
                own.before.clear();
                for (const JPH::SoftBodyVertex &vertex : cloth.GetVertices()) own.before.push_back(vertex.mPosition);
            }
            if (i == 0) continue;
            // The figure is the frame of reference: when it speeds up, the
            // cloth stays behind, and the air streams against it.
            const JPH::Vec3 air = -own.material.air_share * velocity;
            const float follow = 1.0f - std::exp(-std::lerp(own.material.air_rate, own.material.still_air_rate, own.still) * step);
            const JPH::StridedPtr<const JPH::Vec3> carried = cloth.GetSkinnedVertexPositions();
            JPH::Vec3 middle = JPH::Vec3::sZero();
            for (std::uint32_t k : own.fixed) middle += carried[int(k)] / float(own.fixed.size());
            for (JPH::uint k = 0; k < cloth.GetVertices().size(); ++k) {
                JPH::SoftBodyVertex &vertex = cloth.GetVertex(k);
                if (!(vertex.mInvMass > 0.0f)) continue;
                const JPH::Vec3 back = carried[int(k)] - vertex.mPosition;
                JPH::Vec3 outwards = carried[int(k)] - middle;
                outwards.SetY(0.0f);
                outwards = outwards.NormalizedOr(JPH::Vec3::sZero());
                const float shape = (1.0f - 0.8f * own.softness[k]) * own.hold[k];
                vertex.mVelocity += 0.8f * jerk + follow * (air - vertex.mVelocity)
                    + step * shape * (pull_back * std::lerp(own.material.shape_rate, own.material.still_shape_rate, own.still) * back + pull_back * own.material.spread_rate * std::max(0.0f, back.Dot(outwards)) * outwards);
                if (own.hold[k] < 1.0f) vertex.mVelocity -= rest * (1.0f - own.hold[k]) * vertex.mVelocity;
            }
        }
        for (const Impl::Limb &limb : own.limbs) {
            JPH::Vec3 centre;
            JPH::Quat turn;
            Impl::place(limb, between[limb.joint], centre, turn);
            interface.MoveKinematic(limb.body, JPH::RVec3(centre), turn, step);
        }
        if (own.system.Update(step, 1, &own.allocator, &own.jobs) != JPH::EPhysicsUpdateError::None) return false;
    }
    own.last.assign(joints.begin(), joints.end());
    return true;
}

void Cloth::changeAxes(const Transform &to) {
    Impl &own = *this->impl;
    if (!std::all_of(to.begin(), to.end(), [](float v) { return std::isfinite(v) && std::abs(v) < 100.0f; })) return;
    const JPH::Mat44 change = matrix(to);
    JPH::BodyInterface &interface = own.system.GetBodyInterface();
    for (Transform &joint : own.last) {
        const JPH::Mat44 now = change * matrix(joint);
        for (JPH::uint row = 0; row < 3; ++row)
            for (JPH::uint k = 0; k < 4; ++k) joint[4 * row + k] = now(row, k);
    }
    for (const Impl::Limb &limb : own.limbs) {
        if (limb.joint >= own.last.size()) continue;
        JPH::Vec3 centre;
        JPH::Quat turn;
        Impl::place(limb, own.last[limb.joint], centre, turn);
        interface.SetPositionAndRotation(limb.body, JPH::RVec3(centre), turn, JPH::EActivation::Activate);
    }
    for (JPH::Vec3 &place : own.before) place = change * place;
    const JPH::BodyLockWrite lock(own.system.GetBodyLockInterface(), own.cloth);
    if (!lock.Succeeded()) return;
    JPH::SoftBodyMotionProperties &cloth = *static_cast<JPH::SoftBodyMotionProperties *>(lock.GetBody().GetMotionProperties());
    for (JPH::SoftBodyVertex &vertex : cloth.GetVertices()) {
        vertex.mPosition = change * vertex.mPosition;
        vertex.mPreviousPosition = change * vertex.mPreviousPosition;
        vertex.mVelocity = change.Multiply3x3(vertex.mVelocity);
    }
    // The next step begins where the joints carried it last, in the new axes.
    std::vector<JPH::Mat44> matrices;
    for (const Transform &joint : own.last) matrices.push_back(matrix(joint));
    if (matrices.size() == own.joint_count)
        cloth.SkinVertices(lock.GetBody().GetCenterOfMassTransform(), matrices.data(), JPH::uint(matrices.size()), false, own.allocator);
}

void Cloth::positions(std::vector<Point> &result) const {
    result.clear();
    const JPH::BodyLockRead lock(this->impl->system.GetBodyLockInterface(), this->impl->cloth);
    if (!lock.Succeeded()) return;
    const JPH::Body &body = lock.GetBody();
    const JPH::SoftBodyMotionProperties &cloth = *static_cast<const JPH::SoftBodyMotionProperties *>(body.GetMotionProperties());
    const JPH::Vec3 origin(body.GetCenterOfMassPosition());
    // On by the time that has not been simulated yet.
    const float ahead = this->impl->before.size() == cloth.GetVertices().size() ? float(this->impl->behind_s / StepS) : 0.0f;
    result.reserve(this->impl->particle.size());
    for (std::uint32_t particle : this->impl->particle) {
        const JPH::Vec3 now = cloth.GetVertex(particle).mPosition;
        const JPH::Vec3 p = origin + (ahead > 0.0f ? now + ahead * (now - this->impl->before[particle]) : now);
        result.push_back({p.GetX(), p.GetY(), p.GetZ()});
    }
}
}
