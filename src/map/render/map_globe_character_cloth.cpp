#include "map/render/map_globe_character_cloth.h"

#ifdef AOWIS_RENDER_HAS_PHYSICS
#include "physics/cloth.h"
#endif

#include <QDebug>

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>

struct MapGlobeCharacterCloth::Impl
{
    std::vector<Vertex> shown;
#ifdef AOWIS_RENDER_HAS_PHYSICS
    std::unique_ptr<aowis::physics::Cloth> cloth;
    std::vector<quint32> triangles;
    std::vector<quint32> together; // first vertex at the same place, for smooth seams
    std::vector<aowis::physics::Cloth::Point> places;
    bool begin = true;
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
    using Cloth = aowis::physics::Cloth;
    std::vector<Cloth::Vertex> vertices;
    for (const MapGlobeVehicleNode &node : asset.nodes)
    {
        if (node.mesh < 0 || node.mesh >= asset.meshes.size())
            continue;
        for (const MapGlobeVehiclePrimitive &primitive : asset.meshes.at(node.mesh))
        {
            if (primitive.clothFreedom.empty())
                continue;
            const quint32 first = quint32(vertices.size());
            for (std::size_t i = 0; i < primitive.clothFreedom.size(); ++i)
            {
                const QVector3D p = primitive.vertices.at(qsizetype(i)).position;
                vertices.push_back({{p.x(), p.y(), p.z()}, primitive.joints[i], primitive.weights[i], primitive.clothFreedom[i]});
            }
            for (quint32 index : primitive.indices)
                this->impl->triangles.push_back(first + index);
        }
    }
    if (vertices.empty())
        return;
    std::map<Cloth::Point, quint32> known;
    for (std::size_t i = 0; i < vertices.size(); ++i)
        this->impl->together.push_back(known.emplace(vertices[i].position, quint32(i)).first->second);
    std::vector<Cloth::Capsule> capsules;
    for (const MapGlobeVehicleSkin::Collider &collider : asset.skin.clothColliders)
        capsules.push_back({std::uint8_t(collider.slot), {collider.from.x(), collider.from.y(), collider.from.z()},
                            {collider.to.x(), collider.to.y(), collider.to.z()}, collider.radius});
    try
    {
        this->impl->cloth = std::make_unique<Cloth>(vertices, this->impl->triangles, capsules, asset.skin.nodes.size());
    }
    catch (const std::exception &problem)
    {
        qWarning() << "Clothes without physics:" << problem.what();
    }
}

void MapGlobeCharacterCloth::restart()
{
    this->impl->begin = true;
}

void MapGlobeCharacterCloth::advance(double seconds, std::span<const QMatrix4x4> skin, double heading_deg,
                                     double east_mps, double north_mps, double up_mps, bool airborne)
{
    Impl &own = *this->impl;
    if (!own.cloth)
        return;
    // The cloth lives in axes that do not turn with the figure (right = east,
    // forwards = north), so that turning swings it.
    const double heading = heading_deg * std::numbers::pi / 180.0;
    const float c = float(std::cos(heading));
    const float s = float(std::sin(heading));
    std::vector<aowis::physics::Cloth::Transform> joints;
    joints.reserve(skin.size());
    for (const QMatrix4x4 &m : skin)
    {
        aowis::physics::Cloth::Transform rows{};
        for (int k = 0; k < 4; ++k)
        {
            rows[std::size_t(k)] = c * m(0, k) + s * m(2, k);
            rows[std::size_t(4 + k)] = m(1, k);
            rows[std::size_t(8 + k)] = c * m(2, k) - s * m(0, k);
        }
        joints.push_back(rows);
    }
    aowis::physics::Cloth::Motion motion;
    motion.velocity = {east_mps, up_mps, north_mps};
    motion.grounded = !airborne;
    motion.restart = own.begin;
    if (!own.cloth->advance(seconds, joints, motion))
        return;
    own.begin = false;
    own.cloth->positions(own.places);
    own.shown.assign(own.places.size(), {});
    for (std::size_t i = 0; i < own.places.size(); ++i)
    {
        const aowis::physics::Cloth::Point &p = own.places[i];
        own.shown[i].position = QVector3D(c * p[0] - s * p[2], p[1], c * p[2] + s * p[0]);
    }
    for (std::size_t i = 0; i + 2 < own.triangles.size(); i += 3)
    {
        const std::array<quint32, 3> corner{own.triangles[i], own.triangles[i + 1], own.triangles[i + 2]};
        const QVector3D a = own.shown[corner[0]].position;
        const QVector3D normal = QVector3D::crossProduct(own.shown[corner[1]].position - a, own.shown[corner[2]].position - a);
        for (quint32 k : corner)
            own.shown[own.together[k]].normal += normal;
    }
    for (std::size_t i = 0; i < own.shown.size(); ++i)
        if (own.together[i] == i)
            own.shown[i].normal.normalize();
        else
            own.shown[i].normal = own.shown[own.together[i]].normal;
}
#else
void MapGlobeCharacterCloth::build(const MapGlobeVehicleAsset &) {}
void MapGlobeCharacterCloth::restart() {}
void MapGlobeCharacterCloth::advance(double, std::span<const QMatrix4x4>, double, double, double, double, bool) {}
#endif
