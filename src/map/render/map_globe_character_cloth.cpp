#include "map/render/map_globe_character_cloth.h"

#ifdef AOWIS_RENDER_HAS_PHYSICS
#include "physics/cloth.h"
#endif

#include <utility>
#include <QDebug>

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <numbers>

#ifdef AOWIS_RENDER_HAS_PHYSICS
namespace
{
using Cloth = aowis::physics::Cloth;

float smoothStep(float from, float to, float x)
{
    const float t = std::clamp((x - from) / (to - from), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

// Cloth for sitting: its lower part is gathered into a tube
// around the legs and carried by thighs and calves instead of the pelvis.
// Empty if the figure lacks the joints.
enum class Drape { Lying, Sitting, Astride };

std::vector<Cloth::Vertex> gathered(const MapGlobeVehicleAsset &asset, std::span<const Cloth::Vertex> standing, Drape kind)
{
    struct Leg { int thigh = -1, calf = -1, foot = -1; };
    std::array<Leg, 2> legs;
    std::array<QVector3D, 3> joint; // of the right leg, at rest
    for (std::size_t slot = 0; slot < std::size_t(asset.skin.nodes.size()); ++slot)
    {
        const MapGlobeVehicleNode &node = asset.nodes.at(asset.skin.nodes.at(qsizetype(slot)));
        for (std::size_t side = 0; side < 2; ++side)
        {
            const QString suffix = side == 0 ? QStringLiteral("_L") : QStringLiteral("_R");
            const std::array<std::pair<QString, int *>, 3> wanted{{{QStringLiteral("thigh") + suffix, &legs[side].thigh},
                {QStringLiteral("calf") + suffix, &legs[side].calf}, {QStringLiteral("foot") + suffix, &legs[side].foot}}};
            for (std::size_t k = 0; k < 3; ++k)
                if (node.name == wanted[k].first)
                {
                    *wanted[k].second = int(slot);
                    if (side == 1)
                        joint[k] = node.transform.map(QVector3D());
                }
        }
    }
    std::uint8_t pelvis = 0;
    for (std::size_t slot = 0; slot < std::size_t(asset.skin.nodes.size()); ++slot)
        if (asset.nodes.at(asset.skin.nodes.at(qsizetype(slot))).name == QStringLiteral("pelvis"))
            pelvis = std::uint8_t(slot);
    for (const Leg &leg : legs)
        if (leg.thigh < 0 || leg.calf < 0 || leg.foot < 0)
            return {};
    const float hip = joint[0].y(), knee = joint[1].y(), ankle = joint[2].y();
    // How wide it is at each height, standing.
    constexpr std::size_t Bands = 24;
    std::array<float, Bands> wide{}, deep{};
    const float band = std::max(0.01f, (hip + 0.10f) / float(Bands - 1));
    for (const Cloth::Vertex &v : standing)
    {
        const std::size_t k = std::size_t(std::clamp(v.position[1] / band + 0.5f, 0.0f, float(Bands - 1)));
        wide[k] = std::max(wide[k], std::abs(v.position[0]));
        deep[k] = std::max(deep[k], std::abs(v.position[2]));
    }
    for (std::size_t k = Bands - 1; k-- > 0;) // without holes
    {
        wide[k] = std::max(wide[k], 0.9f * wide[k + 1]);
        deep[k] = std::max(deep[k], 0.9f * deep[k + 1]);
    }
    std::vector<Cloth::Vertex> result(standing.begin(), standing.end());
    for (Cloth::Vertex &v : result)
    {
        const float y = v.position[1];
        // Changes gradually from its shape at rest to a tube around the legs; within a short
        // distance the cloth would pile up.
        const float below = smoothStep(hip + 0.06f, hip - 0.10f, y), narrow = smoothStep(hip + 0.02f, knee + 0.02f, y);
        if (!(v.freedom > 0.0f) || y > hip + 0.13f)
            continue;
        const float at = std::clamp(y / band, 0.0f, float(Bands) - 1.001f);
        const std::size_t k = std::size_t(at);
        const float across = std::max(0.05f, std::lerp(wide[k], wide[k + 1], at - float(k)));
        const float along = std::max(0.05f, std::lerp(deep[k], deep[k + 1], at - float(k)));
        // Down the leg: 0 at the hip, 1 at the knee, 2 at the ankle.
        const float down = y > knee ? (hip - y) / (hip - knee) : 1.0f + (knee - y) / (knee - ankle);
        const float t = std::clamp(down, 0.0f, 2.0f);
        const QVector3D leg = t < 1.0f ? joint[0] + (joint[1] - joint[0]) * t : joint[1] + (joint[2] - joint[1]) * (t - 1.0f);
        const float flare = 0.075f * std::max(0.0f, t - 1.0f);
        const float width = leg.x() + 0.105f + flare, depth = 0.115f + flare;
        const float gx = std::min(1.0f, width / across), gz = std::min(1.0f, depth / along);
        const float x = v.position[0] * std::lerp(1.0f, gx, narrow);
        const float z = std::lerp(v.position[2], leg.z() + v.position[2] * gz, narrow);
        // Who sits astride has the seat in the middle: there the cloth
        // is pushed up.
        const float up = kind == Drape::Astride ? std::lerp(0.45f, 1.0f, smoothStep(0.25f * leg.x(), 0.9f * leg.x(), std::abs(x))) : 1.0f;
        v.carried = {x, hip - (hip - y) * std::lerp(1.0f, 0.94f * up, narrow), z};
        const float right = smoothStep(-0.07f, 0.07f, x);
        const float calf = smoothStep(knee + 0.09f, knee - 0.09f, y);
        // Above the knees the hips still have a share.
        if (below < 1.0f)
        {
            // Two strongest of the old joints and both thighs.
            std::array<std::size_t, 4> order{0, 1, 2, 3};
            std::sort(order.begin(), order.end(), [&v](std::size_t a, std::size_t b) { return v.weights[a] > v.weights[b]; });
            const std::array<std::uint8_t, 4> old = v.joints;
            const std::array<float, 4> weight = v.weights;
            const float sum = std::max(1.0e-6f, weight[order[0]] + weight[order[1]]);
            v.joints = {old[order[0]], old[order[1]], std::uint8_t(legs[0].thigh), std::uint8_t(legs[1].thigh)};
            v.weights = {(1.0f - below) * weight[order[0]] / sum, (1.0f - below) * weight[order[1]] / sum, below * (1.0f - right), below * right};
        }
        else
        {
            v.joints = {std::uint8_t(legs[0].thigh), std::uint8_t(legs[1].thigh), std::uint8_t(legs[0].calf), std::uint8_t(legs[1].calf)};
            v.weights = {(1.0f - right) * (1.0f - calf), right * (1.0f - calf), (1.0f - right) * calf, right * calf};
        }
        // Lying or kneeling the hips lead it and the legs only push it about, or every
        // step of a crawl would fold it over the hips.
        constexpr float Led = 0.60f;
        if (kind == Drape::Lying)
        {
            std::map<std::uint8_t, float> shares;
            for (std::size_t k = 0; k < 4; ++k)
                shares[v.joints[k]] += v.weights[k] * (1.0f - Led * below);
            shares[pelvis] += Led * below;
            std::vector<std::pair<float, std::uint8_t>> strongest;
            for (const std::pair<const std::uint8_t, float> &share : shares)
                strongest.emplace_back(share.second, share.first);
            std::sort(strongest.begin(), strongest.end(), std::greater<>());
            float sum = 0.0f;
            for (std::size_t k = 0; k < 4; ++k)
                sum += k < strongest.size() ? strongest[k].first : 0.0f;
            for (std::size_t k = 0; k < 4; ++k)
            {
                v.joints[k] = k < strongest.size() ? strongest[k].second : std::uint8_t(0);
                v.weights[k] = k < strongest.size() ? strongest[k].first / sum : 0.0f;
            }
        }
        // As far as it stands out from the hips it can also sink down on them.
        const float gap = std::max({0.0f, across - 0.155f, along - 0.125f});
        v.freedom = std::max(0.006f + 1.35f * gap * (1.0f - narrow), 0.02f + 0.22f * smoothStep(0.0f, 0.8f, t) + 0.16f * std::max(0.0f, t - 0.8f));
        if (kind == Drape::Lying)
            v.freedom += 0.10f * smoothStep(0.1f, 1.2f, t);
        // Limp, and hardly any shape but that of what it lies on.
        v.softness = std::max(v.softness, 0.6f * smoothStep(hip + 0.12f, hip - 0.04f, y));
        v.hold = std::lerp(1.0f, 0.10f, smoothStep(hip + 0.13f, hip + 0.02f, y));
    }
    return result;
}

// From the model's axes into those of the simulation, which do not turn with the
// figure (right = east, upwards, forwards = north), and back.
struct Axes
{
    std::array<QVector3D, 3> rows;

    Axes(double heading_deg, const QVector3D &up)
    {
        const double radians = heading_deg * std::numbers::pi / 180.0;
        const float c = float(std::cos(radians)), s = float(std::sin(radians));
        const QQuaternion tilt = QQuaternion::rotationTo(QVector3D(0, 1, 0), up);
        this->rows = {tilt.rotatedVector(QVector3D(c, 0, s)), tilt.rotatedVector(QVector3D(0, 1, 0)), tilt.rotatedVector(QVector3D(-s, 0, c))};
    }
    Cloth::Point into(const QVector3D &p) const
    {
        return {QVector3D::dotProduct(this->rows[0], p), QVector3D::dotProduct(this->rows[1], p), QVector3D::dotProduct(this->rows[2], p)};
    }
    QVector3D back(const Cloth::Point &p) const
    {
        return this->rows[0] * p[0] + this->rows[1] * p[1] + this->rows[2] * p[2];
    }
};

// Rows of an affine transform.
using Rows = Cloth::Transform;

Rows carrying(const std::vector<Rows> &joints, const std::array<quint8, 4> &used, const std::array<float, 4> &weights)
{
    Rows sum{};
    for (std::size_t k = 0; k < 4; ++k)
        if (weights[k] > 0.0f)
            for (std::size_t c = 0; c < 12; ++c)
                sum[c] += weights[k] * joints[used[k]][c];
    return sum;
}

QVector3D mapped(const Rows &m, const QVector3D &p)
{
    return QVector3D(m[0] * p.x() + m[1] * p.y() + m[2] * p.z() + m[3], m[4] * p.x() + m[5] * p.y() + m[6] * p.z() + m[7],
                     m[8] * p.x() + m[9] * p.y() + m[10] * p.z() + m[11]);
}

Rows product(const Rows &a, const Rows &b)
{
    Rows result{};
    for (std::size_t row = 0; row < 3; ++row)
        for (std::size_t k = 0; k < 4; ++k)
            result[4 * row + k] = a[4 * row] * b[k] + a[4 * row + 1] * b[4 + k] + a[4 * row + 2] * b[8 + k] + (k == 3 ? a[4 * row + 3] : 0.0f);
    return result;
}
}
#endif

struct MapGlobeCharacterCloth::Impl
{
    std::vector<Vertex> shown;
#ifdef AOWIS_RENDER_HAS_PHYSICS
    std::vector<Cloth::Point> places;
    bool begin = true;

    // Cloth
    std::unique_ptr<Cloth> cloth;
    // The same fabric, but limp and carried by the legs: lying or sitting, and astride.
    struct Draped
    {
        std::unique_ptr<Cloth> cloth; // made when first needed
        std::function<std::unique_ptr<Cloth>()> make;
    };
    std::array<Draped, 3> draped; // as Drape
    bool seated = false, astride = false, lying = false, pressing = false;
    std::vector<Support> supports;
    std::vector<Neighbour> neighbours;
    // Forearms and hands of the figure, at rest; the lower part of the cloth gives way to them.
    struct Hand
    {
        std::size_t slot = 0;
        QVector3D from, to;
        float radius = 0.0f;
        bool hand = false; // or forearm
        int thigh = -1; // slot of the one on the same side
        QVector3D hip, knee; // its ends
    };
    std::vector<Hand> hands;
    float hip_height = 0.0f;
    float pressed = 0.0f; // 1 while somebody is close, gradually
    Cloth *last_worn = nullptr;
    double worn_s = 0.0; // since it went over from another one
    Cloth *leaving = nullptr; // still seen in part
    float left = 0.0f; // how much of it
    Cloth *worn();
    // Of the simulation, in the model's axes. Only somebody who tumbles has another than 0.
    QVector3D origin, next_origin;
    QVector3D up{0, 1, 0};
    std::optional<Axes> axes; // of the last call
    std::optional<double> heading_deg;
    bool tumbling = false, tumbled = false;
    std::optional<Ground> ground;
    QVector3D ground_normal{0, 1, 0};
    bool advanceCloth(double seconds, std::span<const Cloth::Transform> joints, Cloth::Motion motion);
    std::vector<quint32> target; // index into shown
    std::vector<quint32> triangles;
    std::vector<quint32> together; // first vertex at the same place, for smooth seams
    // What is drawn: those and the ones between two of them.
    struct Between
    {
        quint32 target = 0;
        std::array<quint32, 2> ends{}; // simulated ones
    };
    std::vector<Between> between;
    std::vector<quint32> drawn_target, drawn_triangles, drawn_together;

    // Fibres: the simulated middle lines bend the strands around them.
    std::unique_ptr<Cloth> fibres;
    std::vector<MapGlobeVehicleSkin::FibrePoint> points;
    std::vector<bool> tip;
    struct Strand
    {
        quint32 target = 0;
        QVector3D position, normal;
        std::array<quint8, 4> joints{};
        std::array<float, 4> weights{};
        float along = -1.0f;
    };
    std::vector<Strand> strands;
    std::vector<Bend> bends;
    bool others_bend = false;

    void showCloth(const Axes &axes);
    void showFibres(const Axes &axes, std::span<const QMatrix4x4> skin);
#endif
};

MapGlobeCharacterCloth::MapGlobeCharacterCloth() : impl(std::make_unique<Impl>()) {}
MapGlobeCharacterCloth::~MapGlobeCharacterCloth() = default;
// What has moved away is empty, not unusable.
MapGlobeCharacterCloth::MapGlobeCharacterCloth(MapGlobeCharacterCloth &&other) noexcept
    : impl(std::exchange(other.impl, std::make_unique<Impl>()))
{
}
MapGlobeCharacterCloth &MapGlobeCharacterCloth::operator=(MapGlobeCharacterCloth &&other) noexcept
{
    std::swap(this->impl, other.impl);
    return *this;
}

void MapGlobeCharacterCloth::clear()
{
    this->impl = std::make_unique<Impl>();
}

std::span<const MapGlobeCharacterCloth::Vertex> MapGlobeCharacterCloth::vertices() const
{
    return this->impl->shown;
}

#ifdef AOWIS_RENDER_HAS_PHYSICS
std::span<const MapGlobeCharacterCloth::Bend> MapGlobeCharacterCloth::fibreBends() const
{
    return this->impl->bends;
}

void MapGlobeCharacterCloth::leaveFibresToOthers(bool leave)
{
    this->impl->others_bend = leave;
}

void MapGlobeCharacterCloth::build(const MapGlobeVehicleAsset &asset)
{
    clear();
    Impl &own = *this->impl;
    std::vector<Cloth::Vertex> vertices;
    std::vector<QVector3D> drawn;
    quint32 count = 0;
    for (const MapGlobeVehicleNode &node : asset.nodes)
    {
        if (node.mesh < 0 || node.mesh >= asset.meshes.size())
            continue;
        for (const MapGlobeVehiclePrimitive &primitive : asset.meshes.at(node.mesh))
        {
            const quint32 first = quint32(vertices.size()), first_drawn = quint32(own.drawn_target.size());
            const std::size_t simulated = primitive.clothFreedom.size() - primitive.clothBetween.size();
            for (std::size_t i = 0; i < primitive.clothFreedom.size(); ++i)
            {
                own.drawn_target.push_back(count);
                drawn.push_back(primitive.vertices.at(qsizetype(i)).position);
                if (i >= simulated)
                {
                    const std::array<quint32, 2> &ends = primitive.clothBetween[i - simulated];
                    own.between.push_back({count++, {first + ends[0], first + ends[1]}});
                    continue;
                }
                const QVector3D p = primitive.vertices.at(qsizetype(i)).position;
                vertices.push_back({{p.x(), p.y(), p.z()}, primitive.joints[i], primitive.weights[i], primitive.clothFreedom[i],
                                    primitive.clothSoftness.empty() ? 0.0f : primitive.clothSoftness[i]});
                own.target.push_back(count++);
            }
            if (!primitive.clothFreedom.empty())
            {
                for (quint32 index : primitive.indices)
                    own.drawn_triangles.push_back(first_drawn + index);
                if (primitive.clothBetween.empty())
                    for (quint32 index : primitive.indices)
                        own.triangles.push_back(first + index);
                for (quint32 index : primitive.clothTriangles)
                    own.triangles.push_back(first + index);
            }
            for (std::size_t i = 0; i < primitive.fibrePoint.size(); ++i)
            {
                const MapGlobeVehicleVertex &vertex = primitive.vertices.at(qsizetype(i));
                own.strands.push_back({count++, vertex.position, vertex.normal, primitive.joints[i], primitive.weights[i], primitive.fibrePoint[i]});
            }
        }
    }
    if (count == 0)
        return;
    std::map<Cloth::Point, quint32> known;
    for (std::size_t i = 0; i < vertices.size(); ++i)
        own.together.push_back(known.emplace(vertices[i].position, quint32(i)).first->second);
    std::map<std::array<long, 3>, quint32> places;
    for (std::size_t i = 0; i < drawn.size(); ++i)
        own.drawn_together.push_back(places.emplace(std::array<long, 3>{std::lround(drawn[i].x() * 1.0e5f), std::lround(drawn[i].y() * 1.0e5f),
                                                                       std::lround(drawn[i].z() * 1.0e5f)}, quint32(i)).first->second);
    const std::function<int(const QString &)> slot_of = [&asset](const QString &name)
    {
        for (std::size_t slot = 0; slot < asset.skin.nodes.size(); ++slot)
            if (asset.nodes.at(asset.skin.nodes[slot]).name == name)
                return int(slot);
        return -1;
    };
    const std::function<QVector3D(int)> rest = [&asset](int slot) { return asset.nodes.at(asset.skin.nodes[std::size_t(slot)]).transform.map(QVector3D()); };
    if (const int pelvis = slot_of(QStringLiteral("pelvis")); pelvis >= 0)
        for (const QString &side : {QStringLiteral("_L"), QStringLiteral("_R")})
        {
            const int elbow = slot_of(QStringLiteral("forearm") + side), wrist = slot_of(QStringLiteral("hand") + side),
                      finger = slot_of(QStringLiteral("finger21") + side);
            if (elbow < 0 || wrist < 0 || finger < 0)
                continue;
            constexpr float HipsReachM = 0.12f;
            own.hip_height = rest(pelvis).y() + HipsReachM;
            const int thigh = slot_of(QStringLiteral("thigh") + side), calf = slot_of(QStringLiteral("calf") + side);
            const bool leg = thigh >= 0 && calf >= 0;
            const QVector3D hip = leg ? rest(thigh) : QVector3D(), knee = leg ? rest(calf) : QVector3D();
            own.hands.push_back({std::size_t(elbow), rest(elbow), rest(wrist), 0.038f, false, leg ? thigh : -1, hip, knee});
            own.hands.push_back({std::size_t(wrist), rest(wrist), rest(finger), 0.030f, true, leg ? thigh : -1, hip, knee});
        }
    std::vector<Cloth::Capsule> body, head;
    for (const MapGlobeVehicleSkin::Collider &collider : asset.skin.clothColliders)
        (collider.fibres ? head : body).push_back({std::uint8_t(collider.slot), {collider.from.x(), collider.from.y(), collider.from.z()},
            {collider.to.x(), collider.to.y(), collider.to.z()}, collider.radius});
    try
    {
        if (!vertices.empty())
        {
            const float stiff = asset.skin.clothStiffness;
            Cloth::Material fabric;
            fabric.bend_compliance = std::pow(10.0f, -3.0f - 3.0f * stiff);
            fabric.shape_rate = 2.0f + 26.0f * stiff;
            fabric.spread_rate = 30.0f + 40.0f * stiff;
            fabric.air_share = 0.75f - 0.30f * stiff;
            fabric.damping = 0.4f + 0.8f * stiff;
            fabric.still_shape_rate = 3.2f * fabric.shape_rate;
            fabric.still_air_rate = 10.0f;
            own.cloth = std::make_unique<Cloth>(vertices, own.triangles, body, asset.skin.nodes.size(), fabric);
            for (std::size_t kind = 0; kind < own.draped.size(); ++kind)
            {
                const std::vector<Cloth::Vertex> limp = gathered(asset, vertices, Drape(kind));
                if (limp.empty())
                    continue;
                fabric.air_share = 0.35f;
                const std::size_t joints = std::size_t(asset.skin.nodes.size());
                const std::vector<quint32> triangles = own.triangles;
                own.draped[kind].make = [limp, triangles, body, joints, fabric]() {
                    return std::make_unique<Cloth>(limp, triangles, body, joints, fabric);
                };
            }
        }
        if (!own.strands.empty() && !asset.skin.fibres.empty())
        {
            std::vector<Cloth::Vertex> points;
            for (const MapGlobeVehicleSkin::FibrePoint &point : asset.skin.fibres)
                points.push_back({{point.position.x(), point.position.y(), point.position.z()}, point.joints, point.weights, point.freedom});
            Cloth::Material fibres;
            fibres.mass_kg = 0.3;
            fibres.bend_compliance = 1.0e-5f;
            fibres.shape_rate = 45.0f;
            fibres.spread_rate = 0.0f;
            fibres.air_share = 0.45f;
            fibres.air_rate = 3.0f;
            fibres.damping = 1.0f;
            fibres.still_shape_rate = 120.0f;
            fibres.still_air_rate = 10.0f;
            fibres.thickness_m = 0.012f;
            own.fibres = Cloth::fibres(points, asset.skin.fibreLengths, head, asset.skin.nodes.size(), fibres);
            own.points = asset.skin.fibres;
            for (quint32 length : asset.skin.fibreLengths)
            {
                own.tip.insert(own.tip.end(), length - 1, false);
                own.tip.push_back(true);
            }
        }
    }
    catch (const std::exception &problem)
    {
        qWarning() << "Cloth and fibres without physics:" << problem.what();
        clear();
        return;
    }
    // Vertices are shown together or not at all.
    if ((!vertices.empty() && !own.cloth) || (!own.strands.empty() && !own.fibres))
        clear();
    else
        own.shown.reserve(count);
}

void MapGlobeCharacterCloth::sit(bool seated, bool astride, std::span<const Support> supports)
{
    Impl &own = *this->impl;
    own.supports.assign(supports.begin(), supports.end());
    if (seated)
        own.neighbours.clear();
    if (own.seated == seated && own.astride == astride)
        return;
    own.seated = seated;
    own.astride = astride;
    own.begin = true;
    if (seated)
        stopTumbling();
}

void MapGlobeCharacterCloth::lie(bool lying, bool pressing)
{
    this->impl->lying = lying;
    this->impl->pressing = lying && pressing;
}

Cloth *MapGlobeCharacterCloth::Impl::worn()
{
    if (!this->seated && !this->lying)
        return this->cloth.get();
    Draped &wanted = this->draped[std::size_t(!this->seated ? Drape::Lying : this->astride ? Drape::Astride : Drape::Sitting)];
    if (!wanted.cloth && wanted.make)
    {
        try
        {
            wanted.cloth = wanted.make();
        }
        catch (const std::exception &problem)
        {
            qWarning() << "Cloth keeps its standing shape:" << problem.what();
        }
        wanted.make = nullptr;
    }
    return wanted.cloth ? wanted.cloth.get() : this->cloth.get();
}

bool MapGlobeCharacterCloth::Impl::advanceCloth(double seconds, std::span<const Cloth::Transform> joints, Cloth::Motion motion)
{
    // Lying down, the cloth goes limp and gets its new bounds little by little.
    // Getting up, a fresh one takes over: folds the wrong way round would stay.
    constexpr double GoOverS = 0.7;
    Cloth *const now = worn();
    Cloth *const hanging = this->cloth.get();
    // Who falls from his feet begins with the cloth as it hung.
    if (motion.restart && this->tumbling && now != hanging && (!this->last_worn || this->last_worn == hanging) && hanging->advance(0.0, joints, motion))
    {
        this->last_worn = hanging;
        motion.restart = false;
    }
    const bool changes = !motion.restart && this->last_worn && this->last_worn != now;
    if (motion.restart || !this->last_worn)
        this->worn_s = GoOverS;
    else if (changes)
        this->worn_s = 0.0;
    if (motion.restart || now != hanging)
        this->leaving = nullptr;
    const std::function<bool(Cloth *, Cloth::Motion)> step = [&](Cloth *one, Cloth::Motion moving)
    {
        const double over = std::clamp(1.0 - this->worn_s / GoOverS, 0.0, 1.0);
        if (one != hanging)
        {
            moving.reach = (one == now ? 1.0 + 5.0 * over * over : 1.0) * (this->seated ? 0.75 : this->tumbling ? 1.5 : this->pressing ? 2.5 : 1.15);
            moving.crouch = 0.0;
        }
        moving.around = one == hanging && !this->tumbling;
        moving.shell_top = !this->tumbling && !this->seated && (one == hanging || this->pressing) ? this->hip_height : 0.0f;
        // Pushed aside it gets farther away from where it hangs.
        moving.reach *= 1.0 + (one == hanging ? 3.0 : 0.5) * double(this->pressed);
        return one->advance(seconds, joints, moving);
    };
    Cloth::Motion own_motion = motion;
    if (changes && now == hanging)
    {
        this->leaving = this->last_worn;
        own_motion.restart = true;
    }
    else if (changes)
        now->follow(*this->last_worn);
    this->worn_s += seconds;
    if (this->worn_s >= GoOverS)
        this->leaving = nullptr;
    this->last_worn = now;
    if (!step(now, own_motion) || (this->leaving && !step(this->leaving, motion)))
        return false;
    const double t = std::clamp(this->worn_s / GoOverS, 0.0, 1.0);
    this->left = this->leaving ? float(1.0 - t * t * (3.0 - 2.0 * t)) : 0.0f;
    // Where it begins it has come down a little already.
    if (motion.restart && now != hanging)
    {
        constexpr int Steps = 8;
        motion.restart = false;
        for (int i = 0; i < Steps; ++i)
            now->advance(1.0 / 60.0, joints, motion);
    }
    return true;
}

void MapGlobeCharacterCloth::tumble(const QVector3D &hips, const QVector3D &up, const std::optional<Ground> &ground)
{
    Impl &own = *this->impl;
    own.tumbling = true;
    own.next_origin = hips;
    own.up = up.normalized();
    own.ground = ground;
}

void MapGlobeCharacterCloth::setGround(const QVector3D &ground_normal)
{
    constexpr float Steepest = 0.5f;
    const QVector3D flat(ground_normal.x(), 0.0f, ground_normal.z());
    const float level = flat.length();
    if (!(ground_normal.lengthSquared() > 0.25f) || !std::isfinite(level))
        this->impl->ground_normal = {0, 1, 0};
    else if (const QVector3D up = ground_normal.normalized(); up.y() >= Steepest || !(level > 0.0f))
        this->impl->ground_normal = up;
    else
        this->impl->ground_normal = flat / level * std::sqrt(1.0f - Steepest * Steepest) + QVector3D(0, Steepest, 0);
}

void MapGlobeCharacterCloth::stopTumbling()
{
    Impl &own = *this->impl;
    own.tumbling = false;
    own.next_origin = {};
    own.up = {0, 1, 0};
    own.ground.reset();
}

void MapGlobeCharacterCloth::setNeighbours(std::vector<Neighbour> neighbours)
{
    this->impl->neighbours = std::move(neighbours);
}

std::vector<float> MapGlobeCharacterCloth::hangingWidths() const
{
    const Impl &own = *this->impl;
    return own.cloth && !own.seated && !own.lying && !own.tumbling ? own.cloth->widths() : std::vector<float>();
}

void MapGlobeCharacterCloth::restart()
{
    this->impl->begin = true;
}

void MapGlobeCharacterCloth::Impl::showCloth(const Axes &axes)
{
    this->last_worn->positions(this->places);
    if (this->leaving && this->left > 0.0f)
    {
        std::vector<Cloth::Point> before;
        this->leaving->positions(before);
        for (std::size_t i = 0; i < std::min(before.size(), this->places.size()); ++i)
            for (std::size_t k = 0; k < 3; ++k)
                this->places[i][k] = std::lerp(this->places[i][k], before[i][k], this->left);
    }
    const std::function<void(const std::vector<quint32> &, const std::vector<quint32> &, const std::vector<quint32> &)> smooth =
        [this](const std::vector<quint32> &corners, const std::vector<quint32> &targets, const std::vector<quint32> &same)
    {
        for (quint32 index : targets)
            this->shown[index].normal = {};
        for (std::size_t i = 0; i + 2 < corners.size(); i += 3)
        {
            const std::array<quint32, 3> corner{corners[i], corners[i + 1], corners[i + 2]};
            const QVector3D a = this->shown[targets[corner[0]]].position;
            const QVector3D normal = QVector3D::crossProduct(this->shown[targets[corner[1]]].position - a,
                                                             this->shown[targets[corner[2]]].position - a);
            for (quint32 k : corner)
                this->shown[targets[same[k]]].normal += normal;
        }
        for (std::size_t i = 0; i < targets.size(); ++i)
            if (same[i] == i)
                this->shown[targets[i]].normal.normalize();
            else
                this->shown[targets[i]].normal = this->shown[targets[same[i]]].normal;
    };
    for (std::size_t i = 0; i < this->places.size(); ++i)
        this->shown[this->target[i]].position = this->origin + axes.back(this->places[i]);
    smooth(this->triangles, this->target, this->together);
    if (this->between.empty())
        return;
    // Half-way, but bulged as the directions at both ends ask for.
    for (const Between &one : this->between)
    {
        const Vertex &a = this->shown[this->target[one.ends[0]]], &b = this->shown[this->target[one.ends[1]]];
        const QVector3D half = 0.5f * (a.position + b.position), along = 0.5f * (b.position - a.position);
        const QVector3D bulge = 0.5f * (QVector3D::dotProduct(along, b.normal) * b.normal - QVector3D::dotProduct(along, a.normal) * a.normal);
        this->shown[one.target].position = half + 0.6f * bulge;
    }
    smooth(this->drawn_triangles, this->drawn_target, this->drawn_together);
}

void MapGlobeCharacterCloth::Impl::showFibres(const Axes &axes, std::span<const QMatrix4x4> skin)
{
    std::vector<Rows> joints;
    joints.reserve(skin.size());
    for (const QMatrix4x4 &m : skin)
        joints.push_back({m(0, 0), m(0, 1), m(0, 2), m(0, 3), m(1, 0), m(1, 1), m(1, 2), m(1, 3), m(2, 0), m(2, 1), m(2, 2), m(2, 3)});
    this->fibres->positions(this->places);
    const std::size_t count = this->points.size();
    std::vector<QVector3D> from(count), to(count);
    for (std::size_t i = 0; i < count; ++i)
    {
        from[i] = mapped(carrying(joints, this->points[i].joints, this->points[i].weights), this->points[i].position);
        to[i] = this->origin + axes.back(this->places[i]);
    }
    // From the place where the skeleton carries a point's surroundings to
    // where they are: turned with the strand, about the point.
    std::vector<Bend> &bend = this->bends;
    bend.assign(count, {});
    for (std::size_t i = 0; i < count; ++i)
    {
        const std::size_t before = i == 0 || this->tip[i - 1] ? i : i - 1;
        const std::size_t after = this->tip[i] ? i : i + 1;
        const QMatrix3x3 turn = QQuaternion::rotationTo(from[after] - from[before], to[after] - to[before]).toRotationMatrix();
        for (int row = 0; row < 3; ++row)
        {
            for (int k = 0; k < 3; ++k)
                bend[i][std::size_t(4 * row + k)] = turn(row, k);
            bend[i][std::size_t(4 * row + 3)] = to[i][row] - turn(row, 0) * from[i].x() - turn(row, 1) * from[i].y() - turn(row, 2) * from[i].z();
        }
    }
    if (this->others_bend)
        return;
    // The vertices of a ring around a strand share their transform.
    const Strand *ring = nullptr;
    Rows transform{};
    for (const Strand &strand : this->strands)
    {
        if (ring == nullptr || ring->along != strand.along || ring->joints != strand.joints || ring->weights != strand.weights)
        {
            ring = &strand;
            transform = carrying(joints, strand.joints, strand.weights);
            if (strand.along >= 0.0f)
            {
                // Three neighbouring points share it (quadratic spline), so a
                // strand bends smoothly instead of at its points.
                const std::size_t middle = std::min(count - 1, std::size_t(std::lround(strand.along)));
                const float t = strand.along - float(middle);
                const std::array<std::size_t, 3> near{middle == 0 || this->tip[middle - 1] ? middle : middle - 1, middle,
                                                      this->tip[middle] ? middle : middle + 1};
                const std::array<float, 3> share{0.5f * (0.5f - t) * (0.5f - t), 0.75f - t * t, 0.5f * (0.5f + t) * (0.5f + t)};
                Rows sum{};
                for (std::size_t k = 0; k < 3; ++k)
                    for (std::size_t c = 0; c < 12; ++c)
                        sum[c] += share[k] * bend[near[k]][c];
                transform = product(sum, transform);
            }
        }
        const QVector3D n = strand.normal;
        this->shown[strand.target] = {mapped(transform, strand.position),
            QVector3D(transform[0] * n.x() + transform[1] * n.y() + transform[2] * n.z(),
                      transform[4] * n.x() + transform[5] * n.y() + transform[6] * n.z(),
                      transform[8] * n.x() + transform[9] * n.y() + transform[10] * n.z()).normalized()};
    }
}

void MapGlobeCharacterCloth::advance(double seconds, std::span<const QMatrix4x4> skin, double heading_deg,
                                     double east_mps, double north_mps, double up_mps, bool airborne, double crouch_share)
{
    Impl &own = *this->impl;
    if (!own.cloth && !own.fibres)
        return;
    // Turning swings them, because their axes do not turn along.
    const Axes axes(heading_deg, own.up);
    // While he tumbles the origin goes along with him, and up stays up when he begins
    // to rise along the slope. Afterwards the model's own axes count again.
    if (!own.begin && own.axes && own.tumbling != own.tumbled)
    {
        Cloth::Transform change{};
        for (int k = 0; k < 3; ++k)
        {
            Cloth::Point unit{};
            unit[std::size_t(k)] = 1.0f;
            const Cloth::Point turned = axes.into(own.axes->back(unit));
            for (std::size_t row = 0; row < 3; ++row)
                change[4 * row + std::size_t(k)] = turned[row];
        }
        const Cloth::Point by = axes.into(own.origin - own.next_origin);
        for (std::size_t row = 0; row < 3; ++row)
            change[4 * row + 3] = by[row];
        for (Cloth *const one : {own.cloth ? own.last_worn : nullptr, own.leaving, own.fibres.get()})
            if (one)
                one->changeAxes(change);
    }
    own.axes = axes;
    own.tumbled = own.tumbling;
    own.origin = own.next_origin;
    std::vector<Cloth::Transform> joints;
    joints.reserve(skin.size());
    for (const QMatrix4x4 &m : skin)
    {
        Cloth::Transform rows{};
        for (int k = 0; k < 4; ++k)
        {
            const Cloth::Point column = axes.into(QVector3D(m(0, k), m(1, k), m(2, k)) - (k == 3 ? own.origin : QVector3D()));
            for (std::size_t row = 0; row < 3; ++row)
                rows[4 * row + std::size_t(k)] = column[row];
        }
        joints.push_back(rows);
    }
    Cloth::Motion motion;
    motion.velocity = {east_mps, up_mps, north_mps};
    motion.grounded = !airborne && !own.seated && (!own.tumbling || own.ground);
    if (own.tumbling && own.ground)
    {
        // Never above the hips, or it would hold the cloth back there.
        constexpr float ClearM = 0.08f;
        const QVector3D upwards = own.ground->upwards.normalized(), place = own.ground->place - own.origin;
        motion.ground = axes.into(upwards * std::clamp(QVector3D::dotProduct(place, upwards), -50.0f, -ClearM));
        motion.upwards = axes.into(upwards);
    }
    if (!own.tumbling && !own.seated)
        motion.upwards = axes.into(own.ground_normal);
    motion.crouch = std::clamp(crouch_share, 0.0, 1.0);
    if (!own.begin && !own.tumbling && own.heading_deg && seconds > 0.0)
        motion.turning = std::remainder(heading_deg - *own.heading_deg, 360.0) * std::numbers::pi / 180.0 / seconds;
    own.heading_deg = heading_deg;
    motion.restart = own.begin;
    std::vector<Cloth::Support> supports;
    if (own.seated)
        for (const Support &one : own.supports)
        {
            Cloth::Support support;
            const Cloth::Point middle = axes.into(one.middle - own.origin);
            support.half = {one.half.x(), one.half.y(), one.half.z()};
            const std::array<Cloth::Point, 3> columns{axes.into({1, 0, 0}), axes.into({0, 1, 0}), axes.into({0, 0, 1})};
            for (std::size_t row = 0; row < 3; ++row)
            {
                for (std::size_t k = 0; k < 3; ++k)
                    support.place[4 * row + k] = columns[k][row];
                support.place[4 * row + 3] = middle[row];
            }
            supports.push_back(support);
        }
    std::vector<Cloth::Obstacle> obstacles;
    std::vector<Cloth::Hanging> others;
    for (const Neighbour &one : own.neighbours)
    {
        for (const Neighbour::Limb &limb : one.limbs)
            obstacles.push_back({axes.into(limb.from - own.origin), axes.into(limb.to - own.origin), limb.radius});
        if (!one.hanging.empty())
            others.push_back({axes.into(one.feet - own.origin), one.hanging});
    }
    motion.obstacles = obstacles;
    std::vector<Cloth::Obstacle> around = obstacles;
    if (!own.seated && !own.lying && !own.tumbling)
        for (const Impl::Hand &hand : own.hands)
            around.push_back({axes.into(skin[hand.slot].map(hand.from) - own.origin), axes.into(skin[hand.slot].map(hand.to) - own.origin),
                              hand.radius, own.hip_height});
    if (own.pressing && !own.seated && !own.tumbling)
    {
        struct Press { QVector3D from, to, towards; };
        std::vector<Press> presses;
        for (const Impl::Hand &hand : own.hands)
        {
            if (hand.thigh < 0)
                continue;
            const QVector3D from = skin[hand.slot].map(hand.from), to = skin[hand.slot].map(hand.to), lower = 0.3f * from + 0.7f * to;
            const QVector3D hip = skin[std::size_t(hand.thigh)].map(hand.hip), along = skin[std::size_t(hand.thigh)].map(hand.knee) - hip;
            const float share = std::clamp(QVector3D::dotProduct(lower - hip, along) / std::max(1.0e-6f, along.lengthSquared()), 0.0f, 1.0f);
            presses.push_back({from, to, (hip + share * along - lower).normalized()});
            constexpr float Beyond = 0.9f;
            around.push_back({axes.into(from - own.origin), axes.into(to + (hand.hand ? Beyond * (to - from) : QVector3D()) - own.origin),
                              hand.radius, own.hip_height, axes.into(presses.back().towards)});
        }
        constexpr float BetweenM = 0.020f;
        constexpr float TogetherAtLeast = 1.5f;
        const QVector3D both = presses.size() == 4 ? presses[1].towards + presses[3].towards : QVector3D();
        if (both.length() > TogetherAtLeast)
            for (const float share : {0.0f, 0.5f, 1.0f})
            {
                const QVector3D left = presses[1].from + share * (presses[1].to - presses[1].from), right = presses[3].from + share * (presses[3].to - presses[3].from);
                around.push_back({axes.into(left - own.origin), axes.into(right - own.origin), BetweenM, own.hip_height,
                                  axes.into(both.normalized())});
            }
    }
    const float press = own.neighbours.empty() ? 0.0f : 1.0f;
    own.pressed = own.begin ? press : own.pressed + (press - own.pressed) * float(1.0 - std::exp(-seconds / 0.25));
    Cloth::Motion hanging_motion = motion;
    hanging_motion.others = others;
    hanging_motion.obstacles = around;
    hanging_motion.supports = supports;
    if ((own.cloth && !own.advanceCloth(seconds, joints, hanging_motion)) || (own.fibres && !own.fibres->advance(seconds, joints, motion)))
        return;
    own.begin = false;
    own.shown.resize(own.drawn_target.size() + own.strands.size());
    if (own.cloth)
        own.showCloth(axes);
    if (own.fibres)
        own.showFibres(axes, skin);
}
#else
std::span<const MapGlobeCharacterCloth::Bend> MapGlobeCharacterCloth::fibreBends() const { return {}; }
void MapGlobeCharacterCloth::leaveFibresToOthers(bool) {}
void MapGlobeCharacterCloth::build(const MapGlobeVehicleAsset &) {}
void MapGlobeCharacterCloth::sit(bool, bool, std::span<const Support>) {}
void MapGlobeCharacterCloth::lie(bool, bool) {}
void MapGlobeCharacterCloth::tumble(const QVector3D &, const QVector3D &, const std::optional<Ground> &) {}
void MapGlobeCharacterCloth::setGround(const QVector3D &) {}
void MapGlobeCharacterCloth::stopTumbling() {}
void MapGlobeCharacterCloth::setNeighbours(std::vector<Neighbour>) {}
std::vector<float> MapGlobeCharacterCloth::hangingWidths() const { return {}; }
void MapGlobeCharacterCloth::restart() {}
void MapGlobeCharacterCloth::advance(double, std::span<const QMatrix4x4>, double, double, double, double, bool, double) {}
#endif

void mapGlobeRefineCloth(MapGlobeVehicleAsset &asset)
{
    for (QVector<MapGlobeVehiclePrimitive> &mesh : asset.meshes)
        for (MapGlobeVehiclePrimitive &primitive : mesh)
        {
            const std::size_t count = primitive.clothFreedom.size();
            if (count == 0 || !primitive.clothBetween.empty() || count != std::size_t(primitive.vertices.size())
                || primitive.joints.size() != count || primitive.weights.size() != count)
                continue;
            std::map<std::array<quint32, 2>, quint32> known;
            const std::function<quint32(quint32, quint32)> between = [&](quint32 a, quint32 b)
            {
                const std::array<quint32, 2> ends{std::min(a, b), std::max(a, b)};
                const std::pair<std::map<std::array<quint32, 2>, quint32>::iterator, bool> found =
                    known.emplace(ends, quint32(primitive.vertices.size()));
                if (!found.second)
                    return found.first->second;
                const MapGlobeVehicleVertex from = primitive.vertices.at(ends[0]), to = primitive.vertices.at(ends[1]);
                MapGlobeVehicleVertex half = from;
                half.position = 0.5f * (from.position + to.position);
                half.normal = (from.normal + to.normal).normalized();
                half.uv = 0.5f * (from.uv + to.uv);
                primitive.vertices.append(half);
                // The four strongest joints of both.
                std::map<quint8, float> shares;
                for (quint32 end : ends)
                    for (std::size_t k = 0; k < 4; ++k)
                        if (primitive.weights[end][k] > 0.0f)
                            shares[primitive.joints[end][k]] += 0.5f * primitive.weights[end][k];
                std::vector<std::pair<float, quint8>> strongest;
                for (const std::pair<const quint8, float> &share : shares)
                    strongest.emplace_back(share.second, share.first);
                std::sort(strongest.begin(), strongest.end(), std::greater<>());
                strongest.resize(std::min<std::size_t>(4, strongest.size()));
                float sum = 0.0f;
                for (const std::pair<float, quint8> &share : strongest)
                    sum += share.first;
                std::array<quint8, 4> joints{};
                std::array<float, 4> weights{};
                for (std::size_t k = 0; k < strongest.size(); ++k)
                {
                    joints[k] = strongest[k].second;
                    weights[k] = strongest[k].first / sum;
                }
                primitive.joints.push_back(joints);
                primitive.weights.push_back(weights);
                primitive.clothFreedom.push_back(0.5f * (primitive.clothFreedom[ends[0]] + primitive.clothFreedom[ends[1]]));
                if (!primitive.clothSoftness.empty())
                    primitive.clothSoftness.push_back(0.5f * (primitive.clothSoftness[ends[0]] + primitive.clothSoftness[ends[1]]));
                primitive.clothBetween.push_back(ends);
                return found.first->second;
            };
            primitive.clothTriangles.assign(primitive.indices.cbegin(), primitive.indices.cend());
            QVector<quint32> finer;
            finer.reserve(4 * primitive.indices.size());
            for (std::size_t i = 0; i + 2 < primitive.clothTriangles.size(); i += 3)
            {
                const quint32 a = primitive.clothTriangles[i], b = primitive.clothTriangles[i + 1], c = primitive.clothTriangles[i + 2];
                const quint32 ab = between(a, b), bc = between(b, c), ca = between(c, a);
                for (quint32 index : {a, ab, ca, ab, b, bc, ca, bc, c, ab, bc, ca})
                    finer.append(index);
            }
            primitive.indices = finer;
        }
}
