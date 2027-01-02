#include "map/render/map_globe_character_hands.h"

#include <QQuaternion>
#include <QVector4D>

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <set>
#include <utility>

namespace
{
// Radius of the cloth about the vertical through the pelvis, by height and direction.
class Outline
{
public:
    static constexpr int Bands = 36, Sectors = 24;
    static constexpr float BandM = 0.035f;

    // Only from `lowest` on.
    Outline(const QVector3D &middle, float lowest) : middle(middle), lowest_band(std::clamp(int(lowest / BandM), 0, Bands)) {}

    // An edge of the cloth, where it crosses the heights of the bands: so the outline
    // changes gradually with the pose.
    void add(const QVector4D &from, const QVector4D &to)
    {
        const QVector4D &low = from.y() < to.y() ? from : to, &high = from.y() < to.y() ? to : from;
        const int first = std::max(this->lowest_band, int(std::ceil(low.y() / BandM - 0.5f))), last = std::min(Bands - 1, int(std::floor(high.y() / BandM - 0.5f)));
        for (int band = first; band <= last; ++band)
        {
            const float share = (float(band) + 0.5f) * BandM - low.y();
            const QVector4D at = low + (high - low) * std::clamp(share / std::max(1.0e-5f, high.y() - low.y()), 0.0f, 1.0f);
            const QVector3D flat = at.toVector3D() - this->middle;
            const float distance = std::hypot(flat.x(), flat.z()) - at.w(), place = around(flat);
            // Less and less for the sectors beside its own.
            constexpr float LessM = 0.05f;
            for (int off = -1; off <= 1; ++off)
            {
                const int sector = int(place) + off;
                const float beside = std::max(0.0f, std::abs(place - float(sector) - 0.5f) - 0.5f);
                float &cell = this->reach[std::size_t(band)][std::size_t((sector + Sectors) % Sectors)];
                cell = std::max(cell, distance - LessM * beside);
            }
        }
    }

    // Cells that no edge happened to hit get the radius of those around them.
    void close()
    {
        for (std::array<float, Sectors> &ring : this->reach)
        {
            if (std::none_of(ring.begin(), ring.end(), [](float r) { return r > 0.0f; }))
                continue;
            const std::array<float, Sectors> known = ring;
            for (int s = 0; s < Sectors; ++s)
                for (int off = 1; off < Sectors && !(ring[std::size_t(s)] > 0.0f); ++off)
                    ring[std::size_t(s)] = std::max(known[std::size_t((s + off) % Sectors)], known[std::size_t((s + Sectors - off % Sectors) % Sectors)]);
        }
        for (int s = 0; s < Sectors; ++s)
        {
            int below = -1;
            for (int b = 0; b < Bands; ++b)
            {
                if (!(cell(b, s) > 0.0f))
                    continue;
                for (int gap = below + 1; below >= 0 && gap < b; ++gap)
                    this->reach[std::size_t(gap)][std::size_t(s)] = std::lerp(cell(below, s), cell(b, s), float(gap - below) / float(b - below));
                below = b;
            }
        }
    }

    // How deep something round is inside, along the way out.
    struct Inside
    {
        float depth = -1.0f;
        QVector3D out;
    };
    Inside inside(const QVector3D &at, float radius) const
    {
        const float wide = width(at);
        if (!(wide > 0.0f))
            return {};
        const QVector3D flat(at.x() - this->middle.x(), 0.0f, at.z() - this->middle.z());
        const float distance = flat.length();
        const QVector3D aside = distance > 1.0e-4f ? flat / distance : QVector3D(1, 0, 0);
        constexpr float StepM = 0.025f, Steepest = 2.5f;
        const float over = width(at + QVector3D(0, StepM, 0)), under = width(at - QVector3D(0, StepM, 0));
        // The way out also leads up where the radius decreases upwards.
        const float slope = over > 0.0f && under > 0.0f ? std::clamp((under - over) / (2.0f * StepM), 0.0f, Steepest) : 1.0f;
        const float length = std::hypot(1.0f, slope);
        return {(wide - distance) / length + radius, (aside + QVector3D(0, slope, 0)) / length};
    }

private:
    float cell(int band, int sector) const { return this->reach[std::size_t(band)][std::size_t(sector)]; }
    static float around(const QVector3D &flat)
    {
        const float turn = float(std::atan2(flat.x(), flat.z()) / (2.0 * std::numbers::pi)) + 1.0f;
        return (turn - std::floor(turn)) * float(Sectors);
    }
    float width(const QVector3D &at) const
    {
        const float height = at.y() / BandM - 0.5f;
        const int low = int(std::floor(height));
        if (low < 0 || low + 1 >= Bands)
            return 0.0f;
        const float along = around(at - this->middle) + float(Sectors) - 0.5f;
        const int s = int(along) % Sectors, next = (s + 1) % Sectors;
        const float share = along - std::floor(along), up = height - float(low);
        // Fades out above the topmost ring.
        if (!(cell(low, s) > 0.0f) || !(cell(low, next) > 0.0f))
            return 0.0f;
        const float lower = std::lerp(cell(low, s), cell(low, next), share);
        const float upper = std::lerp(cell(low + 1, s), cell(low + 1, next), share);
        constexpr float GoneM = 0.15f;
        return std::max(0.0f, std::lerp(lower, upper > 0.0f ? upper : lower - GoneM, up));
    }

    QVector3D middle;
    int lowest_band = 0;
    std::array<std::array<float, Sectors>, Bands> reach{};
};

QMatrix4x4 turnedAbout(const QQuaternion &turn, const QVector3D &at)
{
    QMatrix4x4 m;
    m.translate(at);
    m.rotate(turn);
    m.translate(-at);
    return m;
}

// Cloth below this height above the pelvis counts.
constexpr float AbovePelvisM = 0.14f;

// Begins gently, so that nothing jerks at the first touch.
float gently(float depth)
{
    constexpr float SoftM = 0.012f;
    return depth <= -SoftM ? 0.0f : depth >= SoftM ? depth : (depth + SoftM) * (depth + SoftM) / (4.0f * SoftM);
}
}

void MapGlobeCharacterHands::bind(const MapGlobeVehicleAsset &asset)
{
    this->cloth.clear();
    this->edges.clear();
    this->arms.clear();
    const std::function<int(const QString &)> slotOf = [&asset](const QString &name)
    {
        for (std::size_t i = 0; i < asset.skin.nodes.size(); ++i)
            if (asset.nodes.at(asset.skin.nodes[i]).name == name)
                return int(i);
        return -1;
    };
    const std::function<QVector3D(int)> rest = [&asset](int slot)
    {
        return asset.nodes.at(asset.skin.nodes[std::size_t(slot)]).transform.map(QVector3D());
    };
    const int hips_slot = slotOf(QStringLiteral("pelvis"));
    if (hips_slot < 0)
        return;
    for (const QString &side : {QStringLiteral("_L"), QStringLiteral("_R")})
    {
        const int upper = slotOf(QStringLiteral("upper_arm") + side), lower = slotOf(QStringLiteral("forearm") + side),
                  hand = slotOf(QStringLiteral("hand") + side), first = slotOf(QStringLiteral("finger1") + side),
                  last = slotOf(QStringLiteral("finger4") + side), tip = slotOf(QStringLiteral("finger22") + side);
        if (std::min({upper, lower, hand, first, last}) < 0)
            return;
        Arm arm;
        arm.upper = std::size_t(upper);
        arm.lower = std::size_t(lower);
        arm.hand = std::size_t(hand);
        arm.shoulder = rest(upper);
        arm.elbow = rest(lower);
        arm.wrist = rest(hand);
        arm.knuckles = 0.5f * (rest(first) + rest(last));
        arm.tips = tip < 0 ? arm.knuckles + 0.8f * (arm.knuckles - arm.wrist) : rest(tip) + 0.25f * (arm.knuckles - arm.wrist);
        for (std::size_t i = 0; i < asset.skin.nodes.size(); ++i)
        {
            bool on_hand = false;
            int node = asset.skin.nodes[i];
            while (node >= 0 && node != asset.skin.nodes[arm.upper])
            {
                on_hand = on_hand || node == asset.skin.nodes[arm.hand];
                node = asset.nodes.at(node).parent;
            }
            if (node < 0)
                continue;
            arm.all.push_back(i);
            if (on_hand)
                arm.fingers.push_back(i);
        }
        this->arms.push_back(std::move(arm));
    }
    this->pelvis = std::size_t(hips_slot);
    this->hips = rest(hips_slot);
    std::set<std::array<std::uint32_t, 2>> edges;
    for (const MapGlobeVehicleNode &node : asset.nodes)
    {
        if (node.mesh < 0 || node.mesh >= asset.meshes.size())
            continue;
        for (const MapGlobeVehiclePrimitive &primitive : asset.meshes.at(node.mesh))
        {
            const std::size_t count = primitive.clothFreedom.size() - primitive.clothBetween.size();
            std::vector<int> place(count, -1);
            for (std::size_t i = 0; i < count; ++i)
            {
                const QVector3D at = primitive.vertices.at(qsizetype(i)).position;
                if (!(at.y() < this->hips.y() + AbovePelvisM))
                    continue;
                place[i] = int(this->cloth.size());
                this->cloth.push_back({at, primitive.joints[i], primitive.weights[i], primitive.clothFreedom[i]});
            }
            const std::size_t corners = primitive.clothBetween.empty() ? std::size_t(primitive.indices.size()) : primitive.clothTriangles.size();
            const std::function<std::size_t(std::size_t)> corner = [&primitive](std::size_t i)
            {
                return std::size_t(primitive.clothBetween.empty() ? primitive.indices.at(qsizetype(i)) : primitive.clothTriangles[i]);
            };
            for (std::size_t i = 0; count > 0 && i + 2 < corners; i += 3)
                for (std::size_t k = 0; k < 3; ++k)
                {
                    const int a = place.at(corner(i + k)), b = place.at(corner(i + (k + 1) % 3));
                    // Level edges cross no height.
                    constexpr float LevelM = 0.008f;
                    if (a >= 0 && b >= 0 && std::abs(this->cloth[std::size_t(a)].position.y() - this->cloth[std::size_t(b)].position.y()) > LevelM)
                        edges.insert({std::uint32_t(std::min(a, b)), std::uint32_t(std::max(a, b))});
                }
        }
    }
    this->edges.assign(edges.begin(), edges.end());
}

void MapGlobeCharacterHands::keepOut(std::vector<QMatrix4x4> &skin) const
{
    // Less and less while he bends down, or the arms would jerk.
    constexpr float Bent = 0.88f, Upright = 0.97f;
    if (this->cloth.empty() || this->pelvis >= skin.size())
        return;
    const float upright = std::clamp((skin[this->pelvis].mapVector(QVector3D(0, 1, 0)).y() - Bent) / (Upright - Bent), 0.0f, 1.0f);
    const float counts = upright * upright * (3.0f - 2.0f * upright);
    if (!(counts > 0.0f))
        return;
    // Arms are only ever turned upwards.
    constexpr float BelowM = 0.10f;
    float lowest = 1.0e9f;
    for (const Arm &arm : this->arms)
        if (!arm.all.empty() && arm.all.back() < skin.size())
            for (const QVector3D &end : {arm.wrist, arm.knuckles, arm.tips})
                lowest = std::min(lowest, skin[arm.hand].map(end).y() - BelowM);
    const QVector3D middle = skin[this->pelvis].map(this->hips);
    if (lowest > middle.y() + AbovePelvisM)
        return;
    Outline outline(middle, lowest);
    std::vector<QVector4D> places; // and how far it gives way there
    places.reserve(this->cloth.size());
    for (const Point &point : this->cloth)
    {
        QVector3D at;
        for (std::size_t k = 0; k < 4; ++k)
            if (point.weights[k] > 0.0f && point.joints[k] < skin.size())
                at += point.weights[k] * skin[point.joints[k]].map(point.position);
        places.emplace_back(at, point.freedom);
    }
    for (const std::array<std::uint32_t, 2> &edge : this->edges)
        outline.add(places[edge[0]], places[edge[1]]);
    outline.close();

    constexpr int Rounds = 6;
    constexpr float ForearmM = 0.046f, WristM = 0.040f, KnucklesM = 0.034f, TipsM = 0.020f;
    constexpr float MostTurned = 0.9f; // of the hand, sine
    for (const Arm &arm : this->arms)
    {
        if (arm.all.empty() || arm.all.back() >= skin.size())
            continue;
        const QVector3D shoulder = skin[arm.upper].map(arm.shoulder);
        QMatrix4x4 moved;
        for (int round = 0; round < Rounds; ++round)
        {
            const QVector3D elbow = moved.map(skin[arm.lower].map(arm.elbow)), wrist = moved.map(skin[arm.hand].map(arm.wrist));
            // The deepest of them leads; closer to the shoulder the same way needs a larger angle.
            QVector3D push;
            float most = 0.0f;
            const std::array<std::pair<QVector3D, float>, 3> parts{{{wrist, WristM}, {0.35f * elbow + 0.65f * wrist, ForearmM},
                {moved.map(skin[arm.hand].map(0.5f * (arm.wrist + arm.knuckles))), KnucklesM}}};
            for (const std::pair<QVector3D, float> &place : parts)
            {
                const Outline::Inside in = outline.inside(place.first, place.second);
                const float depth = gently(in.depth) * (wrist - shoulder).length() / std::max(0.1f, (place.first - shoulder).length());
                if (depth > most)
                {
                    most = depth;
                    push = depth * in.out;
                }
            }
            if (!(most > 2.0e-4f))
                break;
            moved = turnedAbout(QQuaternion::rotationTo(wrist - shoulder, wrist + push - shoulder), shoulder) * moved;
        }
        if (counts < 1.0f)
            moved = turnedAbout(QQuaternion::slerp(QQuaternion(), QQuaternion::fromRotationMatrix(moved.normalMatrix()), counts), shoulder);
        for (std::size_t slot : arm.all)
            skin[slot] = moved * skin[slot];
        // Then the hand is turned along the surface.
        for (int round = 0; round < 3; ++round)
        {
            const QVector3D wrist = skin[arm.hand].map(arm.wrist);
            QQuaternion turn;
            float most = 0.0f;
            const std::array<std::pair<QVector3D, float>, 2> parts{{{skin[arm.hand].map(arm.knuckles), KnucklesM}, {skin[arm.hand].map(arm.tips), TipsM}}};
            for (const std::pair<QVector3D, float> &place : parts)
            {
                const Outline::Inside in = outline.inside(place.first, place.second);
                const QVector3D along = place.first - wrist;
                const float sine = counts * std::min(MostTurned, gently(in.depth) / std::max(0.03f, along.length()));
                const QVector3D axis = QVector3D::crossProduct(along, in.out);
                if (sine > most && axis.lengthSquared() > 1.0e-8f)
                {
                    most = sine;
                    turn = QQuaternion::fromAxisAndAngle(axis.normalized(), float(std::asin(sine) * 180.0 / std::numbers::pi));
                }
            }
            if (!(most > 1.0e-3f))
                break;
            const QMatrix4x4 lifted = turnedAbout(turn, wrist);
            for (std::size_t slot : arm.fingers)
                skin[slot] = lifted * skin[slot];
        }
    }
}
