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

// Clothing for sitting: what hangs below the hips is gathered into a tube
// around the legs and carried by thighs and calves instead of the pelvis.
// Empty if the figure lacks the joints.
std::vector<Cloth::Vertex> gathered(const MapGlobeVehicleAsset &asset, std::span<const Cloth::Vertex> standing)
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
        const float below = smoothStep(hip + 0.06f, hip - 0.10f, y);
        if (!(v.freedom > 0.0f) || below <= 0.0f)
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
        const float x = v.position[0] * std::lerp(1.0f, gx, below);
        const float z = std::lerp(v.position[2], leg.z() + v.position[2] * gz, below);
        v.position = {x, hip - (hip - y) * std::lerp(1.0f, 0.94f, below), z};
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
        v.freedom = std::min(v.freedom, 0.012f + 0.05f * std::max(0.0f, t - 0.9f));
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
    std::unique_ptr<Cloth> seated_cloth; // made when first needed
    std::function<std::unique_ptr<Cloth>()> make_seated;
    bool seated = false;
    double lying = 0.0;
    bool standing_begin = true, gathered_begin = true; // not moved along until now
    Cloth *worn() const { return this->seated && this->seated_cloth ? this->seated_cloth.get() : this->cloth.get(); }
    // Of the simulation, in the model's axes. Only somebody who tumbles has another than 0.
    QVector3D origin, next_origin;
    QVector3D up{0, 1, 0};
    std::optional<Axes> axes; // of the last call
    bool tumbling = false, tumbled = false;
    std::optional<Ground> ground;
    bool makeSeated();
    bool advanceCloth(double seconds, std::span<const Cloth::Transform> joints, Cloth::Motion motion);
    std::vector<quint32> target; // index into shown
    std::vector<quint32> triangles;
    std::vector<quint32> together; // first vertex at the same place, for smooth seams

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
void MapGlobeCharacterCloth::build(const MapGlobeVehicleAsset &asset)
{
    clear();
    Impl &own = *this->impl;
    std::vector<Cloth::Vertex> vertices;
    quint32 count = 0;
    for (const MapGlobeVehicleNode &node : asset.nodes)
    {
        if (node.mesh < 0 || node.mesh >= asset.meshes.size())
            continue;
        for (const MapGlobeVehiclePrimitive &primitive : asset.meshes.at(node.mesh))
        {
            const quint32 first = quint32(vertices.size());
            for (std::size_t i = 0; i < primitive.clothFreedom.size(); ++i)
            {
                const QVector3D p = primitive.vertices.at(qsizetype(i)).position;
                vertices.push_back({{p.x(), p.y(), p.z()}, primitive.joints[i], primitive.weights[i], primitive.clothFreedom[i],
                                    primitive.clothSoftness.empty() ? 0.0f : primitive.clothSoftness[i]});
                own.target.push_back(count++);
            }
            if (!primitive.clothFreedom.empty())
                for (quint32 index : primitive.indices)
                    own.triangles.push_back(first + index);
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
            const std::vector<Cloth::Vertex> sitting = gathered(asset, vertices);
            if (!sitting.empty())
            {
                fabric.spread_rate = 0.0f;
                fabric.shape_rate = fabric.still_shape_rate = 60.0f;
                fabric.air_share = 0.25f;
                const std::size_t joints = std::size_t(asset.skin.nodes.size());
                const std::vector<quint32> triangles = own.triangles;
                own.make_seated = [sitting, triangles, body, joints, fabric]() {
                    return std::make_unique<Cloth>(sitting, triangles, body, joints, fabric);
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

void MapGlobeCharacterCloth::sit(bool seated)
{
    Impl &own = *this->impl;
    if (own.seated == seated)
        return;
    own.seated = seated;
    own.begin = true;
    if (seated)
        stopTumbling();
    if (seated)
        own.makeSeated();
}

bool MapGlobeCharacterCloth::Impl::makeSeated()
{
    if (this->seated_cloth || !this->make_seated)
        return this->seated_cloth != nullptr;
    try
    {
        this->seated_cloth = this->make_seated();
    }
    catch (const std::exception &problem)
    {
        qWarning() << "Clothes stay as they hang when standing:" << problem.what();
        this->make_seated = nullptr;
    }
    return this->seated_cloth != nullptr;
}

void MapGlobeCharacterCloth::lie(double share)
{
    Impl &own = *this->impl;
    own.lying = own.cloth && share > 0.0 && own.makeSeated() ? std::clamp(share, 0.0, 1.0) : 0.0;
}

bool MapGlobeCharacterCloth::Impl::advanceCloth(double seconds, std::span<const Cloth::Transform> joints, Cloth::Motion motion)
{
    if (this->seated)
        return worn()->advance(seconds, joints, motion);
    const bool begin_now = motion.restart;
    bool moved = true;
    if (this->lying < 1.0)
    {
        motion.restart = begin_now || this->standing_begin;
        moved = this->cloth->advance(seconds, joints, motion);
    }
    this->standing_begin = !(this->lying < 1.0);
    if (this->lying > 0.0)
    {
        motion.restart = begin_now || this->gathered_begin;
        // The ground pushes it far from the legs.
        motion.crouch = 1.0;
        moved = this->seated_cloth->advance(seconds, joints, motion) && moved;
    }
    this->gathered_begin = !(this->lying > 0.0);
    return moved;
}

void MapGlobeCharacterCloth::tumble(const QVector3D &hips, const QVector3D &up, const std::optional<Ground> &ground)
{
    Impl &own = *this->impl;
    own.tumbling = true;
    own.next_origin = hips;
    own.up = up.normalized();
    own.ground = ground;
}

void MapGlobeCharacterCloth::stopTumbling()
{
    Impl &own = *this->impl;
    own.tumbling = false;
    own.next_origin = {};
    own.up = {0, 1, 0};
    own.ground.reset();
}

void MapGlobeCharacterCloth::restart()
{
    this->impl->begin = true;
}

void MapGlobeCharacterCloth::Impl::showCloth(const Axes &axes)
{
    if (this->seated || this->lying <= 0.0)
        worn()->positions(this->places);
    else
        this->seated_cloth->positions(this->places);
    if (!this->seated && this->lying > 0.0 && this->lying < 1.0)
    {
        std::vector<Cloth::Point> hanging;
        this->cloth->positions(hanging);
        for (std::size_t i = 0; i < this->places.size(); ++i)
            for (std::size_t k = 0; k < 3; ++k)
                this->places[i][k] = std::lerp(hanging[i][k], this->places[i][k], float(this->lying));
    }
    for (std::size_t i = 0; i < this->places.size(); ++i)
        this->shown[this->target[i]] = {this->origin + axes.back(this->places[i]), QVector3D()};
    for (std::size_t i = 0; i + 2 < this->triangles.size(); i += 3)
    {
        const std::array<quint32, 3> corner{this->triangles[i], this->triangles[i + 1], this->triangles[i + 2]};
        const QVector3D a = this->shown[this->target[corner[0]]].position;
        const QVector3D normal = QVector3D::crossProduct(this->shown[this->target[corner[1]]].position - a,
                                                         this->shown[this->target[corner[2]]].position - a);
        for (quint32 k : corner)
            this->shown[this->target[this->together[k]]].normal += normal;
    }
    for (std::size_t i = 0; i < this->target.size(); ++i)
        if (this->together[i] == i)
            this->shown[this->target[i]].normal.normalize();
        else
            this->shown[this->target[i]].normal = this->shown[this->target[this->together[i]]].normal;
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
    std::vector<Rows> bend(count);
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
        for (Cloth *const one : {own.cloth.get(), own.seated_cloth.get(), own.fibres.get()})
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
    motion.crouch = std::clamp(crouch_share, 0.0, 1.0);
    motion.restart = own.begin;
    if ((own.cloth && !own.advanceCloth(seconds, joints, motion)) || (own.fibres && !own.fibres->advance(seconds, joints, motion)))
        return;
    own.begin = false;
    own.shown.resize(own.target.size() + own.strands.size());
    if (own.cloth)
        own.showCloth(axes);
    if (own.fibres)
        own.showFibres(axes, skin);
}
#else
void MapGlobeCharacterCloth::build(const MapGlobeVehicleAsset &) {}
void MapGlobeCharacterCloth::sit(bool) {}
void MapGlobeCharacterCloth::lie(double) {}
void MapGlobeCharacterCloth::tumble(const QVector3D &, const QVector3D &, const std::optional<Ground> &) {}
void MapGlobeCharacterCloth::stopTumbling() {}
void MapGlobeCharacterCloth::restart() {}
void MapGlobeCharacterCloth::advance(double, std::span<const QMatrix4x4>, double, double, double, double, bool, double) {}
#endif
