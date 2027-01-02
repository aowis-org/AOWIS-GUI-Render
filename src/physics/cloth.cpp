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
// At fewer than 30 pictures a second it falls behind rather than slow them down further.
constexpr int MostSteps = 4;
// Counts as walking: lever arm of the cloth when the figure turns [m].
constexpr float TurningReachM = 0.5f;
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
    // Limp cloth lies in layers, which stay apart. What is opposite at rest meets with
    // the insides only.
    struct Layer {
        std::array<std::uint32_t, 3> corner;
        JPH::Vec3 aside; // from the middle of the cloth, at rest
    };
    std::vector<Layer> layers_of;
    std::vector<std::uint32_t> layered; // the particles of them
    std::vector<JPH::Vec3> aside; // per particle
    std::vector<std::int32_t> cells, next;
    void separate(JPH::SoftBodyMotionProperties &cloth);
    bool limp = false; // some of it has little hold
    std::size_t joint_count = 0;
    struct Limb {
        JPH::BodyID body;
        std::uint8_t joint = 0;
        JPH::Vec3 from, to;
        float radius = 0.0f;
    };
    std::vector<Limb> limbs;
    JPH::BodyID ground;
    std::vector<float> widths;
    std::vector<float> heights; // at rest, per particle
    std::vector<float> radii; // from the vertical axis
    std::vector<Obstacle> near_by; // as of the last call
    struct Entry {
        float way = FLT_MAX;
        float depth = 0.0f; // 1 through the middle, 0 where it only grazes
    };
    static Entry entered(JPH::Vec3Arg from, JPH::Vec3Arg direction, JPH::Vec3Arg a, JPH::Vec3Arg b, float radius);
    static float width(std::span<const float> widths, float height);
    float pressed(JPH::Vec3Arg at, const Obstacle &one, std::span<const Obstacle> body, JPH::Vec3Arg towards) const;
    void giveWay(JPH::SoftBodyMotionProperties &cloth, std::span<const Obstacle> obstacles, std::span<const Obstacle> body, const Motion &motion, float step) const;
    struct Solid {
        JPH::BodyID body;
        Point half{};
    };
    std::vector<Solid> supports;
    void setSupports(std::span<const Support> wanted);
    // Free particles below a height, in polar coordinates about the fixed ones at the top.
    struct Shell {
        float top = 0.0f;
        std::vector<std::uint32_t> ring, below;
        float top_radius = 0.0f, drop_m = 0.0f;
        float edge_far = 0.0f, edge_angle = 0.0f; // polar
        std::vector<float> spread; // largest angle per distance band
        float lifted = 0.0f; // 0 to 1, smoothed contact
        float strain = 0.0f; // 0 to 1, correction of the targets
    } shell;
    static constexpr float ShellBandM = 0.05f;
    void findShell(float top);
    void fitShell(JPH::SoftBodyMotionProperties &cloth, std::span<const JPH::Mat44> joints, const Motion &motion, float step, bool restart);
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
        own.heights.push_back(vertex.position[1]);
        own.radii.push_back(std::hypot(vertex.position[0], vertex.position[2]));
        if (vertex.freedom > 0.0f && vertex.position[1] > -0.5f * WidthsEveryM) {
            const std::size_t band = std::size_t(vertex.position[1] / WidthsEveryM + 0.5f);
            if (own.widths.size() <= band) own.widths.resize(band + 1, 0.0f);
            own.widths[band] = std::max(own.widths[band], std::hypot(vertex.position[0], vertex.position[2]));
        }
        own.hold.push_back(vertex.hold);
        own.aside.push_back(JPH::Vec3(vertex.position[0], 0.0f, vertex.position[2]).NormalizedOr(JPH::Vec3::sZero()));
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
    // Heights without a vertex are as wide as those around them, and below the edge as the edge.
    for (std::size_t k = own.widths.size(), above = own.widths.size(); k-- > 0;) {
        if (own.widths[k] > 0.0f) {
            for (std::size_t gap = k + 1; gap < above && above < own.widths.size(); ++gap)
                own.widths[gap] = std::lerp(own.widths[k], own.widths[above], float(gap - k) / float(above - k));
            above = k;
        }
        else if (k == 0 && above < own.widths.size())
            std::fill(own.widths.begin(), own.widths.begin() + std::ptrdiff_t(above), own.widths[above]);
    }
    for (std::size_t i = 0; i < triangles.size(); i += 3) {
        if (triangles[i] >= vertices.size() || triangles[i+1] >= vertices.size() || triangles[i+2] >= vertices.size())
            throw std::invalid_argument("Unusable cloth triangle");
        const JPH::SoftBodySharedSettings::Face face(own.particle[triangles[i]], own.particle[triangles[i+1]], own.particle[triangles[i+2]]);
        if (face.IsDegenerate()) continue;
        shared->AddFace(face);
    }
    if (own.limp && lengths.empty()) {
        std::vector<bool> used(particles.size(), false);
        for (const JPH::SoftBodySharedSettings::Face &face : shared->mFaces) {
            std::array<std::uint32_t, 3> corner{face.mVertex[0], face.mVertex[1], face.mVertex[2]};
            if (std::any_of(corner.begin(), corner.end(), [&own](std::uint32_t i) { return !(own.hold[i] < 1.0f); })) continue;
            const std::function<JPH::Vec3(std::uint32_t)> at = [&particles](std::uint32_t i) {
                return JPH::Vec3(particles[i]->position[0], particles[i]->position[1], particles[i]->position[2]);
            };
            const JPH::Vec3 middle = (at(corner[0]) + at(corner[1]) + at(corner[2])) / 3.0f;
            const JPH::Vec3 outwards = JPH::Vec3(middle.GetX(), 0.0f, middle.GetZ()).NormalizedOr(JPH::Vec3::sZero());
            if ((at(corner[1]) - at(corner[0])).Cross(at(corner[2]) - at(corner[0])).Dot(outwards) < 0.0f) std::swap(corner[1], corner[2]);
            own.layers_of.push_back({corner, outwards});
            for (std::uint32_t i : corner) used[i] = true;
        }
        for (std::uint32_t i = 0; i < used.size(); ++i)
            if (used[i]) own.layered.push_back(i);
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
        own.limbs.push_back({interface.CreateAndAddBody(settings, JPH::EActivation::Activate), capsule.joint, from, to, float(capsule.radius)});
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

const std::vector<float> &Cloth::widths() const {
    return this->impl->widths;
}

float Cloth::Impl::width(std::span<const float> widths, float height) {
    const float at = height / WidthsEveryM;
    if (widths.empty() || !(at < float(widths.size() - 1))) return 0.0f;
    const std::size_t band = std::size_t(std::max(0.0f, at));
    return std::lerp(widths[band], widths[band + 1], std::max(0.0f, at) - float(band));
}

// How far along a ray it gets into a capsule; far away if never, or if it begins inside.
Cloth::Impl::Entry Cloth::Impl::entered(JPH::Vec3Arg from, JPH::Vec3Arg direction, JPH::Vec3Arg a, JPH::Vec3Arg b, float radius) {
    Entry first;
    const JPH::Vec3 bone = b - a, off = from - a;
    const float length = bone.LengthSq(), along = bone.Dot(direction), start = bone.Dot(off);
    const float square = length - along * along;
    if (square > 1.0e-8f) {
        const float half = length * off.Dot(direction) - along * start;
        const float root = half * half - square * (length * (off.LengthSq() - radius * radius) - start * start);
        const float way = root >= 0.0f ? (-half - std::sqrt(root)) / square : -1.0f;
        if (way >= 0.0f && start + way * along >= 0.0f && start + way * along <= length)
            first = {way, root / (square * length * radius * radius)};
    }
    for (const JPH::Vec3 end : {JPH::Vec3(a), JPH::Vec3(b)}) {
        const float half = (from - end).Dot(direction), root = half * half - (from - end).LengthSq() + radius * radius;
        const float way = root >= 0.0f ? -half - std::sqrt(root) : -1.0f;
        if (way >= 0.0f && way < first.way) first = {way, root / (radius * radius)};
    }
    return first;
}

// Distance along `towards` until the point has left the obstacle, limited by the body.
float Cloth::Impl::pressed(JPH::Vec3Arg at, const Obstacle &one, std::span<const Obstacle> body, JPH::Vec3Arg towards) const {
    constexpr float Beyond = 3.0f, FarthestM = 0.35f, ApartM = 0.008f;
    const Entry back = entered(at + Beyond * towards, -towards, JPH::Vec3(one.from[0], one.from[1], one.from[2]),
                               JPH::Vec3(one.to[0], one.to[1], one.to[2]), one.radius + ApartM);
    const float past = Beyond - back.way;
    if (!(back.way < Beyond) || past > FarthestM) return 0.0f;
    const float middle = std::clamp(back.depth / 0.5f, 0.0f, 1.0f);
    float way = middle * middle * (3.0f - 2.0f * middle) * past;
    for (const Obstacle &limb : body) {
        const Entry skin = entered(at, towards, JPH::Vec3(limb.from[0], limb.from[1], limb.from[2]),
                                   JPH::Vec3(limb.to[0], limb.to[1], limb.to[2]), limb.radius + this->material.thickness_m + 0.002f);
        way = std::min(way, skin.way);
    }
    return std::max(0.0f, way);
}

void Cloth::Impl::giveWay(JPH::SoftBodyMotionProperties &cloth, std::span<const Obstacle> obstacles, std::span<const Obstacle> body, const Motion &motion, float step) const {
    // So fast at most, however suddenly somebody is there.
    constexpr float MostMps = 3.0f, ApartM = 0.012f, ClosestM = 0.11f, Softly = 0.6f, Rubs = 0.85f;
    for (JPH::uint i = 0; i < cloth.GetVertices().size(); ++i) {
        JPH::SoftBodyVertex &vertex = cloth.GetVertex(i);
        if (!(vertex.mInvMass > 0.0f)) continue;
        const JPH::Vec3 before = vertex.mPosition;
        JPH::Vec3 at = before;
        if (motion.around) {
            for (const Hanging &other : motion.others) {
                const JPH::Vec3 between(other.foot[0], 0.0f, other.foot[2]), flat(at.GetX(), 0.0f, at.GetZ());
                const float distance = between.Length();
                const float theirs = width(other.widths, at.GetY() - other.foot[1]), ours = width(this->widths, at.GetY());
                if (!(distance > 0.05f) || (flat - between).LengthSq() > theirs * theirs) continue;
                // Through the two lines where both are as wide as they are.
                const JPH::Vec3 towards = between / distance;
                const float plane = std::max(ClosestM, 0.5f * (distance + (ours * ours - theirs * theirs) / distance) - 0.5f * ApartM);
                if (flat.Dot(towards) > plane) at -= (flat.Dot(towards) - plane) * towards;
            }
            const JPH::Vec3 flat(at.GetX(), 0.0f, at.GetZ()), axis(0.0f, at.GetY(), 0.0f);
            const float out = flat.Length();
            if (out > ClosestM) {
                // Gradually towards the edges of a limb, or what hangs there would
                // flap between its front and its side.
                float inwards = 0.0f;
                for (const Obstacle &one : obstacles) {
                    if (!(this->heights[i] < one.below)) continue;
                    const Entry entry = entered(axis, flat / out, JPH::Vec3(one.from[0], one.from[1], one.from[2]),
                                                JPH::Vec3(one.to[0], one.to[1], one.to[2]), one.radius + ApartM);
                    const float middle = std::clamp(entry.depth / 0.6f, 0.0f, 1.0f);
                    if (entry.way < out) inwards = std::max(inwards, middle * middle * (3.0f - 2.0f * middle) * (out - std::max(entry.way, ClosestM)));
                }
                // Between a hand and the body it ends at the body.
                if (inwards > 0.0f) {
                    constexpr float Beyond = 3.0f;
                    const JPH::Vec3 direction = flat / out;
                    for (const Obstacle &one : body) {
                        const Entry back = entered(axis + Beyond * direction, -direction, JPH::Vec3(one.from[0], one.from[1], one.from[2]),
                                                   JPH::Vec3(one.to[0], one.to[1], one.to[2]), one.radius + this->material.thickness_m + 0.002f);
                        if (back.way < Beyond) inwards = std::min(inwards, std::max(0.0f, out - (Beyond - back.way)));
                    }
                }
                at = axis + (1.0f - inwards / out) * flat;
            }
        }
        else
            for (const Obstacle &one : obstacles) {
                if (!(this->heights[i] < one.below)) continue;
                const JPH::Vec3 towards(one.towards[0], one.towards[1], one.towards[2]);
                if (towards.LengthSq() > 0.25f) {
                    at += pressed(at, one, body, towards) * towards;
                    continue;
                }
                const JPH::Vec3 from(one.from[0], one.from[1], one.from[2]), bone = JPH::Vec3(one.to[0], one.to[1], one.to[2]) - from;
                const float share = std::clamp((at - from).Dot(bone) / std::max(1.0e-8f, bone.LengthSq()), 0.0f, 1.0f);
                const JPH::Vec3 off = at - from - share * bone;
                const float distance = off.Length();
                if (distance < one.radius + ApartM && distance > 1.0e-5f) at += (one.radius + ApartM - distance) / distance * off;
            }
        const JPH::Vec3 push = at - before;
        const float length = push.Length();
        if (!(length > 1.0e-6f)) continue;
        const JPH::Vec3 direction = push / length;
        vertex.mPosition = before + std::min(Softly * length, MostMps * step) * direction;
        // Held between two it also rubs.
        vertex.mVelocity -= std::min(0.0f, vertex.mVelocity.Dot(direction)) * direction;
        vertex.mVelocity *= Rubs;
    }
}

void Cloth::Impl::separate(JPH::SoftBodyMotionProperties &cloth) {
    constexpr float CellM = 0.10f, ApartM = 0.016f, ThroughM = 0.08f, MostM = 0.004f;
    constexpr float Opposite = 0.5f; // cosine in the cut: at least 60 degrees round the body
    constexpr std::size_t Cells = 4096;
    const std::function<std::size_t(int, int, int)> cell = [](int x, int y, int z) {
        return std::size_t(std::uint32_t(x * 73856093) ^ std::uint32_t(y * 19349663) ^ std::uint32_t(z * 83492791)) % Cells;
    };
    const std::function<int(float)> along = [](float v) { return int(std::floor(v / CellM)); };
    this->cells.assign(Cells, -1);
    this->next.assign(this->layers_of.size(), -1);
    for (std::size_t i = 0; i < this->layers_of.size(); ++i) {
        const std::array<std::uint32_t, 3> &corner = this->layers_of[i].corner;
        const JPH::Vec3 middle = (cloth.GetVertex(corner[0]).mPosition + cloth.GetVertex(corner[1]).mPosition + cloth.GetVertex(corner[2]).mPosition) / 3.0f;
        std::int32_t &first = this->cells[cell(along(middle.GetX()), along(middle.GetY()), along(middle.GetZ()))];
        this->next[i] = first;
        first = std::int32_t(i);
    }
    for (std::uint32_t k : this->layered) {
        JPH::SoftBodyVertex &vertex = cloth.GetVertex(k);
        const JPH::Vec3 at = vertex.mPosition;
        float nearest = ThroughM;
        const Layer *met = nullptr;
        JPH::Vec3 normal = JPH::Vec3::sZero(), shares = JPH::Vec3::sZero();
        const JPH::Vec3 reach = JPH::Vec3::sReplicate(0.5f * CellM);
        const JPH::Vec3 low = at - reach, high = at + reach;
        for (int x = along(low.GetX()); x <= along(high.GetX()); ++x)
            for (int y = along(low.GetY()); y <= along(high.GetY()); ++y)
                for (int z = along(low.GetZ()); z <= along(high.GetZ()); ++z)
                    for (std::int32_t i = this->cells[cell(x, y, z)]; i >= 0; i = this->next[std::size_t(i)]) {
                        const Layer &layer = this->layers_of[std::size_t(i)];
                        if (layer.aside.Dot(this->aside[k]) > Opposite) continue;
                        const JPH::Vec3 a = cloth.GetVertex(layer.corner[0]).mPosition, b = cloth.GetVertex(layer.corner[1]).mPosition,
                                        c = cloth.GetVertex(layer.corner[2]).mPosition;
                        const JPH::Vec3 cross = (b - a).Cross(c - a);
                        const float area = cross.LengthSq();
                        if (area < 1.0e-12f) continue;
                        const JPH::Vec3 n = cross / std::sqrt(area);
                        // Positive outside, where it must not be.
                        const float out = (at - a).Dot(n);
                        if (out < -ApartM || std::abs(out) > nearest) continue;
                        const float u = (c - b).Cross(at - b).Dot(cross) / area, v = (a - c).Cross(at - c).Dot(cross) / area;
                        if (u < -0.02f || v < -0.02f || u + v > 1.02f) continue;
                        nearest = std::abs(out);
                        met = &layer;
                        normal = n;
                        shares = JPH::Vec3(u, v, 1.0f - u - v);
                    }
        if (!met) continue;
        const float out = (at - cloth.GetVertex(met->corner[0]).mPosition).Dot(normal);
        const JPH::Vec3 push = std::min(MostM, 0.5f * (out + ApartM)) * normal;
        if (vertex.mInvMass > 0.0f) vertex.mPosition -= push;
        for (int corner = 0; corner < 3; ++corner) {
            JPH::SoftBodyVertex &other = cloth.GetVertex(met->corner[std::size_t(corner)]);
            if (other.mInvMass > 0.0f) other.mPosition += shares[JPH::uint(corner)] * push;
        }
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

void Cloth::Impl::findShell(float top) {
    this->shell = {};
    this->shell.top = top;
    constexpr float RingM = 0.08f;
    float highest = 0.0f, lowest = top;
    for (std::uint32_t k = 0; k < this->heights.size(); ++k)
        if (this->heights[k] < top) highest = std::max(highest, this->heights[k]), lowest = std::min(lowest, this->heights[k]);
    for (std::uint32_t k : this->fixed)
        if (this->heights[k] < top && this->heights[k] > highest - RingM) this->shell.ring.push_back(k);
    if (this->shell.ring.size() < 3) return;
    for (std::uint32_t k : this->shell.ring) this->shell.top_radius += this->radii[k] / float(this->shell.ring.size());
    this->shell.drop_m = highest - lowest;
    for (std::uint32_t k = 0; k < this->heights.size(); ++k) {
        if (!(this->heights[k] < top) || std::find(this->fixed.begin(), this->fixed.end(), k) != this->fixed.end()) continue;
        this->shell.below.push_back(k);
        const float out = this->radii[k] - this->shell.top_radius, down = highest - this->heights[k];
        const std::size_t band = std::size_t(std::hypot(out, down) / ShellBandM);
        if (this->shell.spread.size() <= band) this->shell.spread.resize(band + 1, 0.0f);
        this->shell.spread[band] = std::max(this->shell.spread[band], std::atan2(out, std::max(down, 0.01f)));
        if (std::hypot(out, down) > this->shell.edge_far) {
            this->shell.edge_far = std::hypot(out, down);
            this->shell.edge_angle = std::atan2(out, std::max(down, 0.01f));
        }
    }
}

void Cloth::Impl::fitShell(JPH::SoftBodyMotionProperties &cloth, std::span<const JPH::Mat44> joints, const Motion &motion, float step, bool restart) {
    const float was = this->shell.strain;
    this->shell.strain = 0.0f;
    if (!(motion.shell_top > 0.0f)) return;
    if (this->shell.top != motion.shell_top) findShell(motion.shell_top);
    if (this->shell.below.empty()) return;
    const JPH::StridedPtr<const JPH::Vec3> carried = cloth.GetSkinnedVertexPositions();
    JPH::Vec3 top = JPH::Vec3::sZero();
    for (std::uint32_t k : this->shell.ring) top += carried[int(k)] / float(this->shell.ring.size());

    // Skinning targets inside a capsule are rotated about the top until they are outside,
    // with a smooth falloff. Keeps their distance from the top.
    struct Push { JPH::Vec3 aside; float out, far, turn, width; };
    constexpr float ClearM = 0.030f, MostAngle = 1.75f;
    std::vector<Push> pushes;
    if (motion.around)
        for (const Limb &limb : this->limbs) {
            constexpr int Places = 5;
            constexpr float FootM = 0.13f, Toes = 1.7f;
            const float length = limb.from.GetY() < FootM && limb.to.GetY() < FootM ? Toes : 1.0f;
            for (int i = 0; i < Places; ++i) {
                const JPH::Vec3 at = joints[limb.joint] * (limb.from + length * float(i) / float(Places - 1) * (limb.to - limb.from)) - top;
                const JPH::Vec3 flat(at.GetX(), 0.0f, at.GetZ());
                const float radius = flat.Length(), out = radius - this->shell.top_radius, far = std::hypot(out, at.GetY()), around = limb.radius + ClearM;
                if (!(radius > 0.05f) || !(far > around) || at.GetY() > 0.12f) continue;
                const float angle = std::min(MostAngle, std::atan2(out, -at.GetY()) + std::asin(std::min(1.0f, around / far)));
                const std::size_t band = std::min(std::size_t(far / ShellBandM), this->shell.spread.size() - 1);
                constexpr float MarginRad = 0.09f;
                const float turn = angle - this->shell.spread[band] + MarginRad;
                if (turn > 0.0f) pushes.push_back({flat / radius, radius, far, turn, limb.radius});
            }
        }
    constexpr float GroundS = 0.12f;
    const bool slopes = motion.upwards[1] < 0.9995f && motion.upwards[1] > 0.3f;
    this->shell.lifted = restart ? float(motion.grounded) : this->shell.lifted + (float(motion.grounded) - this->shell.lifted) * (1.0f - std::exp(-step / GroundS));
    const bool lifts = slopes && this->shell.lifted > 0.01f;
    if (pushes.empty() && !lifts) return;
    const float east = -motion.upwards[0] / motion.upwards[1], south = -motion.upwards[2] / motion.upwards[1];
    const float level = motion.ground[1] - east * motion.ground[0] - south * motion.ground[2];
    const std::function<float(const JPH::Vec3 &)> groundBelow = [&](const JPH::Vec3 &p) { return level + east * p.GetX() + south * p.GetZ(); };
    const std::function<float(float)> smooth = [](float t) { const float s = std::clamp(t, 0.0f, 1.0f); return s * s * (3.0f - 2.0f * s); };
    constexpr float AboveM = 0.025f, MostTilt = 0.85f, MostRaised = 1.60f;
    float most = 0.0f;
    for (std::uint32_t k : this->shell.below) {
        const JPH::Vec3 from = carried[int(k)];
        JPH::Vec3 at = from - top;
        const JPH::Vec3 flat(at.GetX(), 0.0f, at.GetZ());
        const float radius = flat.Length();
        if (!(radius > 1.0e-3f)) continue;
        const JPH::Vec3 aside = flat / radius;
        const float out = radius - this->shell.top_radius, far = std::hypot(out, at.GetY());
        float own = std::atan2(out, -at.GetY());
        float rise = 0.0f;
        if (lifts) {
            // Rotated until the lowest target is above the ground plane, the remainder is a translation.
            const JPH::Vec3 ring = top + this->shell.top_radius * aside;
            const float climbs = aside.GetX() * east + aside.GetZ() * south, high = ring.GetY() - groundBelow(ring) - AboveM;
            const float length = std::sqrt(1.0f + climbs * climbs), share = high / std::max(0.05f, this->shell.edge_far * length);
            const float needed = std::atan(climbs) + std::acos(std::clamp(share, -1.0f, 1.0f)) - this->shell.edge_angle;
            const float tilt = this->shell.lifted * std::clamp(needed, 0.0f, MostTilt);
            const float turned = this->shell.edge_angle + tilt;
            const JPH::Vec3 edge = ring + this->shell.edge_far * (std::sin(turned) * aside - JPH::Vec3(0, std::cos(turned), 0));
            rise = this->shell.lifted * std::max(0.0f, groundBelow(edge) + AboveM - edge.GetY());
            const float along = std::min(1.0f, far / std::max(0.1f, this->shell.edge_far));
            const float tilted = std::max(own, std::min(own + tilt * (0.55f + 0.45f * along), MostRaised));
            if (tilted > own) {
                own = tilted;
                at = (this->shell.top_radius + far * std::sin(own)) * aside - JPH::Vec3(0, far * std::cos(own), 0);
            }
        }
        if (!pushes.empty()) {
            float angle = own;
            constexpr float BesideM = 0.34f, BeforeM = 0.22f, BehindM = 0.60f;
            for (const Push &one : pushes) {
                if (!(own + one.turn > angle) || one.aside.Dot(aside) < 0.1f) continue;
                const float beside = std::acos(std::min(1.0f, one.aside.Dot(aside))) * std::max(0.25f, one.out) - one.width;
                const float along = far - one.far;
                const float share = smooth(1.0f - std::max(0.0f, beside) / BesideM) * smooth(1.0f - std::max(0.0f, std::abs(along) - 0.03f) / (along < 0.0f ? BeforeM : BehindM));
                angle = std::min(MostAngle, std::max(angle, own + share * one.turn));
            }
            if (angle > own + 1.0e-4f) {
                at = (this->shell.top_radius + far * std::sin(angle)) * aside - JPH::Vec3(0, far * std::cos(angle), 0);
                most = std::max(most, far * (angle - own));
            }
        }
        at += top;
        if (lifts) {
            const float down = std::clamp(far / std::max(0.1f, this->shell.edge_far), 0.0f, 1.0f);
            const float higher = std::max(at.GetY() + rise * down * std::sqrt(down), std::min(groundBelow(at) + AboveM, top.GetY()));
            at.SetY(std::lerp(at.GetY(), higher, this->shell.lifted));
        }
        const_cast<JPH::Vec3 &>(carried[int(k)]) = at;
        if (restart) cloth.GetVertex(k).mPosition = at;
    }
    constexpr float FullM = 0.30f, LetsGoS = 0.15f;
    const float strained = std::min(1.0f, most / FullM);
    this->shell.strain = restart ? strained : std::max(strained, was * std::exp(-step / LetsGoS));
}

bool Cloth::advance(double seconds, std::span<const Transform> joints, const Motion &motion) {
    Impl &own = *this->impl;
    const JPH::Vec3 velocity(float(motion.velocity.x), float(motion.velocity.y), float(motion.velocity.z));
    if (joints.size() != own.joint_count || !std::isfinite(seconds) || seconds < 0.0 || velocity.IsNaN()
        || !finite(motion.ground) || !finite(motion.upwards)
        || !std::isfinite(motion.turning)
        || !(motion.reach > 0.0 && motion.reach <= 20.0) || !(velocity.LengthSq() < 1.0e4f) || !(motion.crouch >= 0.0 && motion.crouch <= 1.0))
        return false;
    for (const Transform &joint : joints)
        if (!std::all_of(joint.begin(), joint.end(), [](float v) { return std::isfinite(v) && std::abs(v) < 100.0f; }))
            return false;
    for (const Obstacle &one : motion.obstacles)
        if (!finite(one.from) || !finite(one.to) || !finite(one.towards) || !(one.radius >= 0.0f && one.radius < 10.0f)) return false;
    for (const Hanging &other : motion.others)
        if (!finite(other.foot)) return false;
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
    constexpr float SqueezedRate = 300.0f;
    constexpr double RestsS = 2.0;
    float moved = 0.0f;
    for (const Impl::Limb &limb : own.limbs)
        for (const JPH::Vec3 *const end : {&limb.from, &limb.to})
            moved = std::max(moved, (matrix(joints[limb.joint]) * *end - matrix(own.last[limb.joint]) * *end).Length());
    const bool same = own.near_by.size() == motion.obstacles.size(); // and in the same order
    for (std::size_t i = 0; i < motion.obstacles.size() && same; ++i)
        for (std::size_t k = 0; k < 3; ++k)
            moved = std::max({moved, std::abs(motion.obstacles[i].from[k] - own.near_by[i].from[k]), std::abs(motion.obstacles[i].to[k] - own.near_by[i].to[k])});
    if (!same) moved = std::max(moved, 1.0f);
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
    const float turning = std::clamp(float(motion.turning), -12.0f, 12.0f);
    const float moving = velocity.Length() + TurningReachM * std::abs(turning);
    const float slow = 1.0f - std::clamp((moving - StillMps) / (StirringMps - StillMps), 0.0f, 1.0f);
    own.still = restart ? slow : slow < own.still ? slow : own.still + (slow - own.still) * float(1.0 - std::exp(-seconds / SwingOutS));
    const float rest = 1.0f - std::exp(-RestRate * std::clamp(float(own.calm_s) - 0.8f, 0.0f, 1.0f) * step);
    // Pressed together there is too much of it, which would buckle to and fro.
    const float squeezed = motion.around && !(motion.obstacles.empty() && motion.others.empty())
        ? std::exp(-SqueezedRate * own.still * step) : 1.0f;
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
            constexpr float StrainedReach = 1.0f;
            cloth.SetSkinnedMaxDistanceMultiplier(own.fibres ? 1.0f
                : std::max({1.0f + 3.0f * crouch, 1.0f + StrainedReach * own.shell.strain, 1.0f}) * float(motion.reach));
            cloth.SkinVertices(body.GetCenterOfMassTransform(), matrices.data(), JPH::uint(matrices.size()), i == 0, own.allocator);
            own.fitShell(cloth, matrices, motion, step, i == 0);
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
                // Not against the air but against the figure, or it would wind itself up in it.
                const JPH::Vec3 along(turning * vertex.mPosition.GetZ(), 0.0f, -turning * vertex.mPosition.GetX());
                vertex.mVelocity = along + squeezed * (vertex.mVelocity - along);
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
        if (!own.layered.empty()) {
            const JPH::BodyLockWrite lock(own.system.GetBodyLockInterface(), own.cloth);
            if (lock.Succeeded()) own.separate(*static_cast<JPH::SoftBodyMotionProperties *>(lock.GetBody().GetMotionProperties()));
        }
        if (!motion.obstacles.empty() || !motion.others.empty()) {
            std::vector<Obstacle> now(motion.obstacles.begin(), motion.obstacles.end());
            for (std::size_t j = 0; j < now.size() && same; ++j)
                for (std::size_t k = 0; k < 3; ++k) {
                    now[j].from[k] = std::lerp(own.near_by[j].from[k], now[j].from[k], share);
                    now[j].to[k] = std::lerp(own.near_by[j].to[k], now[j].to[k], share);
                }
            std::vector<Obstacle> body;
            for (const Impl::Limb &limb : own.limbs) {
                const JPH::Mat44 &joint = matrices[limb.joint];
                const JPH::Vec3 from = joint * limb.from, to = joint * limb.to;
                body.push_back({{from.GetX(), from.GetY(), from.GetZ()}, {to.GetX(), to.GetY(), to.GetZ()}, limb.radius});
            }
            const JPH::BodyLockWrite lock(own.system.GetBodyLockInterface(), own.cloth);
            if (lock.Succeeded()) own.giveWay(*static_cast<JPH::SoftBodyMotionProperties *>(lock.GetBody().GetMotionProperties()), now, body, motion, step);
        }
    }
    own.last.assign(joints.begin(), joints.end());
    own.near_by.assign(motion.obstacles.begin(), motion.obstacles.end());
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
