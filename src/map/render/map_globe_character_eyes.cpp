#include "map/render/map_globe_character_eyes.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace
{
constexpr double Degrees = 180.0 / std::numbers::pi;

int findSlot(const MapGlobeVehicleAsset &asset, const QString &name)
{
    for (std::size_t slot = 0; slot < asset.skin.nodes.size(); ++slot)
        if (asset.nodes.at(asset.skin.nodes[slot]).name == name)
            return int(slot);
    return -1;
}

std::vector<int> carriedBy(const MapGlobeVehicleAsset &asset, int slot)
{
    std::vector<int> result;
    if (slot < 0)
        return result;
    const int joint = asset.skin.nodes[std::size_t(slot)];
    for (std::size_t other = 0; other < asset.skin.nodes.size(); ++other)
    {
        int node = asset.skin.nodes[other];
        while (node >= 0 && node != joint)
            node = asset.nodes.at(node).parent;
        if (node == joint)
            result.push_back(int(other));
    }
    return result;
}

// Yaw to the right and pitch down, in that order about the figure's axes.
QMatrix4x4 turned(double yaw_deg, double pitch_deg)
{
    QMatrix4x4 m;
    m.rotate(float(yaw_deg), 0, 1, 0);
    m.rotate(float(pitch_deg), 1, 0, 0);
    return m;
}

QMatrix4x4 about(const QVector3D &place, const QMatrix4x4 &motion)
{
    QMatrix4x4 there, back;
    there.translate(place);
    back.translate(-place);
    return there * motion * back;
}
}

void MapGlobeCharacterEyes::bind(const MapGlobeVehicleAsset &asset)
{
    clear();
    for (const std::pair<const char *, Joint *> &one : std::array<std::pair<const char *, Joint *>, 2>{
             {{"neck", &this->neck}, {"head", &this->head}}})
    {
        one.second->slot = findSlot(asset, QLatin1String(one.first));
        if (one.second->slot < 0)
        {
            clear();
            return;
        }
        one.second->place = asset.nodes.at(asset.skin.nodes[std::size_t(one.second->slot)]).transform.map(QVector3D());
        one.second->moved = carriedBy(asset, one.second->slot);
    }
    // The collar bones hang on the neck in this skeleton, but belong to the chest:
    // whoever turns his head does not move his arms.
    for (const QString &name : {QStringLiteral("clavicle_L"), QStringLiteral("clavicle_R")})
        for (int slot : carriedBy(asset, findSlot(asset, name)))
            std::erase(this->neck.moved, slot);
    const int left = findSlot(asset, QStringLiteral("eye_L"));
    const int right = findSlot(asset, QStringLiteral("eye_R"));
    this->between_eyes = this->head.place + QVector3D(0.0f, 0.075f, 0.085f);
    if (left >= 0 && right >= 0)
        this->between_eyes = 0.5f * (asset.nodes.at(asset.skin.nodes[std::size_t(left)]).transform.map(QVector3D())
                                     + asset.nodes.at(asset.skin.nodes[std::size_t(right)]).transform.map(QVector3D()));
}

std::optional<MapGlobeCharacterEyes::Turn> MapGlobeCharacterEyes::turn(const std::vector<QMatrix4x4> &skin,
                                                                         const QVector3D &direction, double most_yaw_deg) const
{
    if (!usable() || skin.size() <= std::size_t(std::max(this->neck.slot, this->head.slot)) || direction.lengthSquared() < 1e-8f)
        return std::nullopt;
    // From where the pose holds the head.
    const QVector3D held = skin[std::size_t(this->head.slot)].mapVector(QVector3D(0, 0, 1));
    const std::array<double, 2> yaws{std::atan2(double(held.x()), double(held.z())) * Degrees,
                                     std::atan2(double(direction.x()), double(direction.z())) * Degrees};
    const std::array<double, 2> pitches{-std::atan2(double(held.y()), std::hypot(double(held.x()), double(held.z()))) * Degrees,
                                        -std::atan2(double(direction.y()), std::hypot(double(direction.x()), double(direction.z()))) * Degrees};
    const double yaw = std::clamp(yaws[1], -most_yaw_deg, most_yaw_deg);
    const double pitch = std::clamp(pitches[1], -MostUpDeg, MostDownDeg);
    // Both as turns out of the untilted, forwards facing head.
    const QMatrix4x4 straighten = turned(yaws[0], pitches[0]).inverted();
    const QMatrix4x4 whole = turned(yaw, pitch) * straighten;
    const QMatrix4x4 part = turned(std::lerp(yaws[0], yaw, NeckShare), std::lerp(pitches[0], pitch, NeckShare)) * straighten;
    Turn result;
    result.neck = about(skin[std::size_t(this->neck.slot)].map(this->neck.place), part);
    const QVector3D top = result.neck.map(skin[std::size_t(this->head.slot)].map(this->head.place));
    result.head = about(top, whole * part.inverted()) * result.neck;
    return result;
}

void MapGlobeCharacterEyes::look(std::vector<QMatrix4x4> &skin, const QVector3D &direction) const
{
    const std::optional<Turn> turn = this->turn(skin, direction, MostYawDeg);
    if (!turn)
        return;
    // Each slot goes with the head if that carries it, else with the neck.
    std::vector<const QMatrix4x4 *> with(skin.size(), nullptr);
    for (const std::pair<const Joint *, const QMatrix4x4 *> &one : std::array<std::pair<const Joint *, const QMatrix4x4 *>, 2>{
             {{&this->neck, &turn->neck}, {&this->head, &turn->head}}})
        for (int slot : one.first->moved)
            if (std::size_t(slot) < with.size())
                with[std::size_t(slot)] = one.second;
    for (std::size_t slot = 0; slot < skin.size(); ++slot)
        if (with[slot] != nullptr)
            skin[slot] = *with[slot] * skin[slot];
}

std::optional<QVector3D> MapGlobeCharacterEyes::eye(const std::vector<QMatrix4x4> &skin, const QVector3D &direction, double upright) const
{
    const std::optional<Turn> turn = this->turn(skin, direction, 180.0);
    if (!turn)
        return std::nullopt;
    const double ahead = std::hypot(double(direction.x()), double(direction.z()));
    const double down = std::clamp((-std::atan2(double(direction.y()), ahead) * Degrees - 25.0) / 45.0, 0.0, 1.0);
    const float by = float(std::clamp(upright, 0.0, 1.0) * ForwardsM * down * down * (3.0 - 2.0 * down) / std::max(ahead, 1e-6));
    return (turn->head * skin[std::size_t(this->head.slot)]).map(this->between_eyes)
        + QVector3D(by * direction.x(), 0.0f, by * direction.z());
}

std::vector<quint32> mapGlobeIndicesWithoutHead(const MapGlobeVehicleAsset &asset, const MapGlobeVehiclePrimitive &primitive)
{
    // Loose from here on: metres it may get away from the head.
    constexpr float LooseClothM = 0.02f;
    constexpr float LooseFibreM = 0.03f;
    std::vector<bool> on_head(asset.skin.nodes.size(), false);
    for (int slot : carriedBy(asset, findSlot(asset, QStringLiteral("head"))))
        on_head[std::size_t(slot)] = true;
    std::vector<bool> hidden(std::size_t(primitive.vertices.size()), false);
    for (std::size_t i = 0; i < std::min(hidden.size(), primitive.joints.size()); ++i)
    {
        float share = 0.0f;
        for (std::size_t k = 0; k < 4; ++k)
            if (primitive.joints[i][k] < on_head.size() && on_head[primitive.joints[i][k]])
                share += primitive.weights[i][k];
        bool loose = i < primitive.clothFreedom.size() && primitive.clothFreedom[i] > LooseClothM;
        if (i < primitive.fibrePoint.size() && primitive.fibrePoint[i] >= 0.0f)
        {
            const std::size_t point = std::size_t(std::lround(primitive.fibrePoint[i]));
            loose = loose || (point < asset.skin.fibres.size() && asset.skin.fibres[point].freedom > LooseFibreM);
        }
        hidden[i] = share > 0.35f && !loose;
    }
    std::vector<quint32> result;
    for (qsizetype i = 0; i + 2 < primitive.indices.size(); i += 3)
    {
        const std::array<quint32, 3> corners{primitive.indices[i], primitive.indices[i + 1], primitive.indices[i + 2]};
        if (std::none_of(corners.begin(), corners.end(), [&hidden](quint32 v) { return v < hidden.size() && hidden[v]; }))
            result.insert(result.end(), corners.begin(), corners.end());
    }
    return result;
}
