#include "map/render/map_globe_character_cloth.h"

#ifdef AOWIS_RENDER_HAS_PHYSICS
#include "physics/cloth.h"
#endif

#include <QDebug>

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>

#ifdef AOWIS_RENDER_HAS_PHYSICS
namespace
{
using Cloth = aowis::physics::Cloth;

// Turn about the vertical: into axes that do not turn with the figure
// (right = east, forwards = north), and back.
struct Heading
{
    float c = 1.0f;
    float s = 0.0f;
    QVector3D back(const Cloth::Point &p) const
    {
        return QVector3D(this->c * p[0] - this->s * p[2], p[1], this->c * p[2] + this->s * p[0]);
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

    // Garments
    std::unique_ptr<Cloth> cloth;
    std::vector<quint32> target; // index into shown
    std::vector<quint32> triangles;
    std::vector<quint32> together; // first vertex at the same place, for smooth seams

    // Hair: the simulated middle lines bend the locks around them.
    std::unique_ptr<Cloth> hair;
    std::vector<MapGlobeVehicleSkin::HairPoint> points;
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

    void showCloth(const Heading &heading);
    void showHair(const Heading &heading, std::span<const QMatrix4x4> skin);
#endif
};

MapGlobeCharacterCloth::MapGlobeCharacterCloth() : impl(std::make_unique<Impl>()) {}
MapGlobeCharacterCloth::~MapGlobeCharacterCloth() = default;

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
                vertices.push_back({{p.x(), p.y(), p.z()}, primitive.joints[i], primitive.weights[i], primitive.clothFreedom[i]});
                own.target.push_back(count++);
            }
            if (!primitive.clothFreedom.empty())
                for (quint32 index : primitive.indices)
                    own.triangles.push_back(first + index);
            for (std::size_t i = 0; i < primitive.hairPoint.size(); ++i)
            {
                const MapGlobeVehicleVertex &vertex = primitive.vertices.at(qsizetype(i));
                own.strands.push_back({count++, vertex.position, vertex.normal, primitive.joints[i], primitive.weights[i], primitive.hairPoint[i]});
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
        (collider.hair ? head : body).push_back({std::uint8_t(collider.slot), {collider.from.x(), collider.from.y(), collider.from.z()},
            {collider.to.x(), collider.to.y(), collider.to.z()}, collider.radius});
    try
    {
        if (!vertices.empty())
        {
            const float stiff = asset.skin.clothStiffness;
            Cloth::Material fabric;
            fabric.bend_compliance = std::pow(10.0f, -3.0f - 3.0f * stiff);
            fabric.shape_rate = 2.0f + 26.0f * stiff;
            fabric.petticoat_rate = 30.0f + 40.0f * stiff;
            fabric.air_share = 0.75f - 0.30f * stiff;
            fabric.damping = 0.4f + 0.8f * stiff;
            own.cloth = std::make_unique<Cloth>(vertices, own.triangles, body, asset.skin.nodes.size(), fabric);
        }
        if (!own.strands.empty() && !asset.skin.hair.empty())
        {
            std::vector<Cloth::Vertex> points;
            for (const MapGlobeVehicleSkin::HairPoint &point : asset.skin.hair)
                points.push_back({{point.position.x(), point.position.y(), point.position.z()}, point.joints, point.weights, point.freedom});
            Cloth::Material hair;
            hair.mass_kg = 0.3;
            hair.bend_compliance = 1.0e-5f;
            hair.shape_rate = 45.0f;
            hair.petticoat_rate = 0.0f;
            hair.air_share = 0.45f;
            hair.air_rate = 3.0f;
            hair.damping = 1.0f;
            hair.thickness_m = 0.012f;
            own.hair = Cloth::hair(points, asset.skin.hairLengths, head, asset.skin.nodes.size(), hair);
            own.points = asset.skin.hair;
            for (quint32 length : asset.skin.hairLengths)
            {
                own.tip.insert(own.tip.end(), length - 1, false);
                own.tip.push_back(true);
            }
        }
    }
    catch (const std::exception &problem)
    {
        qWarning() << "Clothes and hair without physics:" << problem.what();
        clear();
        return;
    }
    // Vertices are shown together or not at all.
    if ((!vertices.empty() && !own.cloth) || (!own.strands.empty() && !own.hair))
        clear();
    else
        own.shown.reserve(count);
}

void MapGlobeCharacterCloth::restart()
{
    this->impl->begin = true;
}

void MapGlobeCharacterCloth::Impl::showCloth(const Heading &heading)
{
    this->cloth->positions(this->places);
    for (std::size_t i = 0; i < this->places.size(); ++i)
        this->shown[this->target[i]] = {heading.back(this->places[i]), QVector3D()};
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

void MapGlobeCharacterCloth::Impl::showHair(const Heading &heading, std::span<const QMatrix4x4> skin)
{
    std::vector<Rows> joints;
    joints.reserve(skin.size());
    for (const QMatrix4x4 &m : skin)
        joints.push_back({m(0, 0), m(0, 1), m(0, 2), m(0, 3), m(1, 0), m(1, 1), m(1, 2), m(1, 3), m(2, 0), m(2, 1), m(2, 2), m(2, 3)});
    this->hair->positions(this->places);
    const std::size_t count = this->points.size();
    std::vector<QVector3D> from(count), to(count);
    for (std::size_t i = 0; i < count; ++i)
    {
        from[i] = mapped(carrying(joints, this->points[i].joints, this->points[i].weights), this->points[i].position);
        to[i] = heading.back(this->places[i]);
    }
    // From the place where the skeleton carries a point's surroundings to
    // where they are: turned with the lock, about the point.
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
    // The vertices of a ring around a lock share their transform.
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
                // lock bends smoothly instead of at its points.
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
                                     double east_mps, double north_mps, double up_mps, bool airborne)
{
    Impl &own = *this->impl;
    if (!own.cloth && !own.hair)
        return;
    // Turning swings them, because their axes do not turn along.
    const double radians = heading_deg * std::numbers::pi / 180.0;
    const Heading heading{float(std::cos(radians)), float(std::sin(radians))};
    std::vector<Cloth::Transform> joints;
    joints.reserve(skin.size());
    for (const QMatrix4x4 &m : skin)
    {
        Cloth::Transform rows{};
        for (int k = 0; k < 4; ++k)
        {
            rows[std::size_t(k)] = heading.c * m(0, k) + heading.s * m(2, k);
            rows[std::size_t(4 + k)] = m(1, k);
            rows[std::size_t(8 + k)] = heading.c * m(2, k) - heading.s * m(0, k);
        }
        joints.push_back(rows);
    }
    Cloth::Motion motion;
    motion.velocity = {east_mps, up_mps, north_mps};
    motion.grounded = !airborne;
    motion.restart = own.begin;
    if ((own.cloth && !own.cloth->advance(seconds, joints, motion)) || (own.hair && !own.hair->advance(seconds, joints, motion)))
        return;
    own.begin = false;
    own.shown.resize(own.target.size() + own.strands.size());
    if (own.cloth)
        own.showCloth(heading);
    if (own.hair)
        own.showHair(heading, skin);
}
#else
void MapGlobeCharacterCloth::build(const MapGlobeVehicleAsset &) {}
void MapGlobeCharacterCloth::restart() {}
void MapGlobeCharacterCloth::advance(double, std::span<const QMatrix4x4>, double, double, double, double, bool) {}
#endif
