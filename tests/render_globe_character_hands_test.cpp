#include "map/render/map_globe_character_hands.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <numbers>

namespace
{
int failures = 0;
void check(bool ok, const char *what, double value = 0.0)
{
    if (ok)
        return;
    std::fprintf(stderr, "FAIL: %s (%.3f)\n", what, value);
    ++failures;
}

constexpr float TopM = 1.0f, Slope = 0.9f, TopRadiusM = 0.13f;
float radiusAt(float height) { return TopRadiusM + Slope * std::max(0.0f, TopM - height); }

// Arms straight down and a round cloth that gives way by `freedom`.
MapGlobeVehicleAsset person(float freedom)
{
    MapGlobeVehicleAsset asset;
    const std::function<int(const QString &, const QVector3D &, int)> add = [&asset](const QString &name, const QVector3D &at, int parent) {
        MapGlobeVehicleNode node;
        node.name = name;
        node.parent = parent;
        node.transform.translate(at);
        asset.nodes.append(node);
        asset.skin.nodes.push_back(int(asset.nodes.size()) - 1);
        QMatrix4x4 inverse;
        inverse.translate(-at);
        asset.skin.inverseBind.push_back(inverse);
        return int(asset.nodes.size()) - 1;
    };
    const int pelvis = add("pelvis", {0, 0.92f, 0}, -1);
    for (const QString &side : {QStringLiteral("_L"), QStringLiteral("_R")})
    {
        const float x = side == "_L" ? -0.19f : 0.19f;
        const int upper = add("upper_arm" + side, {x, 1.38f, 0}, pelvis), lower = add("forearm" + side, {x, 1.12f, 0}, upper);
        const int hand = add("hand" + side, {x, 0.88f, 0}, lower);
        add("finger1" + side, {x, 0.80f, 0.03f}, hand);
        add("finger4" + side, {x, 0.80f, -0.03f}, hand);
        add("finger22" + side, {x, 0.74f, 0}, hand);
    }
    MapGlobeVehiclePrimitive cloth;
    constexpr int Around = 48, Rows = 14;
    for (int row = 0; row < Rows; ++row)
        for (int k = 0; k < Around; ++k)
        {
            const double turn = 2.0 * std::numbers::pi * k / Around;
            const float y = TopM - 0.065f * float(row), r = radiusAt(y);
            MapGlobeVehicleVertex vertex;
            vertex.position = {r * float(std::sin(turn)), y, r * float(std::cos(turn))};
            cloth.vertices.append(vertex);
            cloth.joints.push_back({0, 0, 0, 0});
            cloth.weights.push_back({1, 0, 0, 0});
            cloth.clothFreedom.push_back(row == 0 ? 0.0f : freedom);
            if (row > 0)
            {
                const quint32 a = quint32(row * Around + k), b = quint32(row * Around + (k + 1) % Around);
                for (const quint32 index : {a, b, a - quint32(Around), b, b - quint32(Around), a - quint32(Around)})
                    cloth.indices.append(index);
            }
        }
    asset.meshes.append({cloth});
    asset.nodes[pelvis].mesh = 0;
    return asset;
}

std::size_t slot(const MapGlobeVehicleAsset &asset, const QString &name)
{
    for (std::size_t i = 0; i < asset.skin.nodes.size(); ++i)
        if (asset.nodes.at(asset.skin.nodes[i]).name == name)
            return i;
    return 0;
}

QVector3D placed(const MapGlobeVehicleAsset &asset, const std::vector<QMatrix4x4> &skin, const QString &name)
{
    const std::size_t at = slot(asset, name);
    return skin[at].map(asset.nodes.at(asset.skin.nodes[at]).transform.map(QVector3D()));
}

double outside(const QVector3D &p) { return std::hypot(double(p.x()), double(p.z())) - double(radiusAt(p.y())); }

// Both arms turned forwards about the shoulder.
std::vector<QMatrix4x4> turned(const MapGlobeVehicleAsset &asset, float degrees)
{
    std::vector<QMatrix4x4> skin(asset.skin.nodes.size());
    for (const QString &side : {QStringLiteral("_L"), QStringLiteral("_R")})
    {
        const QVector3D shoulder = placed(asset, skin, "upper_arm" + side);
        QMatrix4x4 m;
        m.translate(shoulder);
        m.rotate(-degrees, 1, 0, 0);
        m.translate(-shoulder);
        for (const char *name : {"upper_arm", "forearm", "hand", "finger1", "finger4", "finger22"})
            skin[slot(asset, QString::fromLatin1(name) + side)] = m;
    }
    return skin;
}
}

int main()
{
    const MapGlobeVehicleAsset firm = person(0.0f);
    MapGlobeCharacterHands hands;
    hands.bind(firm);
    check(hands.needed(), "finds the cloth");

    // Hands stay outside, arms keep their length, and the movement stays smooth.
    QVector3D last;
    for (int i = 0; i <= 240; ++i)
    {
        std::vector<QMatrix4x4> skin = turned(firm, 30.0f * float(std::sin(2.0 * std::numbers::pi * i / 120.0)));
        const QVector3D shoulder = placed(firm, skin, "upper_arm_R");
        hands.keepOut(skin);
        for (const QString &side : {QStringLiteral("_L"), QStringLiteral("_R")})
            for (const char *name : {"hand", "finger1", "finger4", "finger22"})
            {
                const double out = outside(placed(firm, skin, QString::fromLatin1(name) + side));
                check(out > 0.0, name, out);
            }
        const QVector3D wrist = placed(firm, skin, "hand_R"), elbow = placed(firm, skin, "forearm_R");
        check((placed(firm, skin, "upper_arm_R") - shoulder).length() < 1e-4f, "the shoulder stays");
        check(std::abs((wrist - elbow).length() - 0.24f) < 1e-3f && std::abs((elbow - shoulder).length() - 0.26f) < 1e-3f, "arms keep their length");
        check(std::abs(placed(firm, skin, "hand_L").x() + wrist.x()) < 0.012f, "left like right", double(placed(firm, skin, "hand_L").x() + wrist.x()));
        if (i > 0)
            check((wrist - last).length() < 0.03f, "no jerk", double((wrist - last).length()));
        last = wrist;
    }

    // Raised arms, yielding cloth and lying figures are left alone.
    const std::function<bool(const std::vector<QMatrix4x4> &, const std::vector<QMatrix4x4> &)> same = [](const std::vector<QMatrix4x4> &a, const std::vector<QMatrix4x4> &b)
    {
        for (std::size_t i = 0; i < a.size(); ++i)
            if (!qFuzzyCompare(a[i], b[i]))
                return false;
        return true;
    };
    std::vector<QMatrix4x4> skin = turned(firm, 100.0f), before = skin;
    hands.keepOut(skin);
    check(same(skin, before), "raised arms stay");
    const MapGlobeVehicleAsset soft = person(0.4f);
    MapGlobeCharacterHands yielding;
    yielding.bind(soft);
    skin = turned(soft, 5.0f);
    before = skin;
    yielding.keepOut(skin);
    check(same(skin, before), "yielding cloth changes nothing");
    skin = turned(firm, 0.0f);
    for (QMatrix4x4 &m : skin)
    {
        QMatrix4x4 lying;
        lying.rotate(80.0f, 1, 0, 0);
        m = lying * m;
    }
    before = skin;
    hands.keepOut(skin);
    check(same(skin, before), "nothing while lying");

    // Without cloth or joints nothing happens.
    MapGlobeVehicleAsset empty = firm;
    empty.meshes.clear();
    empty.nodes[0].mesh = -1;
    hands.bind(empty);
    check(!hands.needed(), "nothing without cloth");
    MapGlobeVehicleAsset strange = firm;
    for (MapGlobeVehicleNode &node : strange.nodes)
        node.name = "x";
    hands.bind(strange);
    check(!hands.needed(), "unknown joints");
    if (failures == 0)
        std::puts("hands: ok");
    return failures == 0 ? 0 : 1;
}
