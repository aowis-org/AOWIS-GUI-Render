#include "map/render/map_globe_character_face.h"

#include <cmath>
#include <cstdio>
#include <functional>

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

// A head with eyes, lids and the rest at plausible places; no turns at rest.
MapGlobeVehicleAsset person(bool with_face)
{
    MapGlobeVehicleAsset asset;
    const std::function<void(const QString &, const QVector3D &, int)> add = [&asset](const QString &name, const QVector3D &at, int parent) {
        MapGlobeVehicleNode node;
        node.name = name;
        node.parent = parent;
        node.transform.translate(at);
        asset.nodes.append(node);
        asset.skin.nodes.push_back(int(asset.nodes.size()) - 1);
        QMatrix4x4 inverse;
        inverse.translate(-at);
        asset.skin.inverseBind.push_back(inverse);
    };
    add("pelvis", {0, 0.9f, 0}, -1);
    add("head", {0, 1.52f, 0}, 0);
    if (!with_face)
        return asset;
    for (const QString &side : {QStringLiteral("_L"), QStringLiteral("_R")})
    {
        const float x = side == "_L" ? -0.03f : 0.03f;
        for (const char *name : {"eye", "lid_top", "lid_fold", "lid_bottom", "brow_inner", "brow_outer", "mouth_corner"})
            add(QString::fromLatin1(name) + side, {x, 1.61f, 0.03f}, 1);
    }
    add("jaw", {0, 1.55f, -0.04f}, 1);
    return asset;
}

std::vector<QMatrix4x4> still(const MapGlobeVehicleAsset &asset)
{
    return std::vector<QMatrix4x4>(std::size_t(asset.skin.nodes.size()));
}

int slot(const MapGlobeVehicleAsset &asset, const QString &name)
{
    for (std::size_t i = 0; i < std::size_t(asset.skin.nodes.size()); ++i)
        if (asset.nodes.at(asset.skin.nodes[i]).name == name)
            return int(i);
    return -1;
}
}

int main()
{
    constexpr double Step = 1.0 / 60;
    const MapGlobeVehicleAsset asset = person(true);
    MapGlobeCharacterFace face;
    face.bind(asset, 1);
    check(face.alive(), "finds the joints");

    // Blinks: often enough, short, and all the way.
    int blinks = 0, shut_frames = 0;
    bool was_shut = false;
    double widest = 0.0;
    for (int i = 0; i < 60 * 60; ++i)
    {
        std::vector<QMatrix4x4> skin = still(asset);
        face.advance(Step, skin, std::nullopt, 0.0);
        const bool shut = face.blink() > 0.5;
        blinks += shut && !was_shut ? 1 : 0;
        shut_frames += shut ? 1 : 0;
        was_shut = shut;
        widest = std::max(widest, std::abs(face.gazeYawDeg()));
        for (const QMatrix4x4 &m : skin)
            for (int k = 0; k < 16; ++k)
                check(std::isfinite(m.constData()[k]), "finite");
        check(skin[0].isIdentity(), "only the head moves");
    }
    check(blinks >= 9 && blinks <= 45, "blinks per minute", blinks);
    check(blinks > 0 && double(shut_frames) / blinks < 14.0, "a blink is short", double(shut_frames) / std::max(1, blinks));
    check(widest > 5.0 && widest < 30.0, "glances about", widest);

    // Somebody in front of him, to his right: looks there, with eyes and head.
    const QVector3D camera(1.2f, 1.61f, 2.0f);
    int looking = 0, right_on = 0;
    for (int i = 0; i < 60 * 60; ++i)
    {
        std::vector<QMatrix4x4> skin = still(asset);
        face.advance(Step, skin, camera, 0.0);
        if (!face.looksAtCamera())
            continue;
        ++looking;
        const QMatrix4x4 eye = skin[std::size_t(slot(asset, "eye_R"))];
        const QVector3D at = eye.map(QVector3D(0.03f, 1.61f, 0.03f));
        const QVector3D ahead = eye.mapVector(QVector3D(0, 0, 1)).normalized();
        right_on += QVector3D::dotProduct(ahead, (camera - at).normalized()) > 0.9985f ? 1 : 0; // 3 degrees
    }
    check(looking > 60 * 24 && looking < 60 * 57, "looks at the camera, but does not stare", looking / 60.0);
    check(right_on > looking * 8 / 10, "the eyes meet the camera", double(right_on) / std::max(1, looking));

    // Behind him or far away there is nobody to look at.
    for (const QVector3D &nobody : {QVector3D(0, 1.6f, -3.0f), QVector3D(0, 1.6f, 40.0f)})
        for (int i = 0; i < 600; ++i)
        {
            std::vector<QMatrix4x4> skin = still(asset);
            face.advance(Step, skin, nobody, 0.0);
            check(!face.looksAtCamera(), "nobody there");
        }

    // Two of them do not blink together; one without a face stays as it is.
    MapGlobeCharacterFace other;
    other.bind(asset, 2);
    int together = 0, either = 0;
    for (int i = 0; i < 60 * 60; ++i)
    {
        std::vector<QMatrix4x4> skin = still(asset);
        face.advance(Step, skin, std::nullopt, 0.0);
        skin = still(asset);
        other.advance(Step, skin, std::nullopt, 0.0);
        together += face.blink() > 0.5 && other.blink() > 0.5 ? 1 : 0;
        either += face.blink() > 0.5 || other.blink() > 0.5 ? 1 : 0;
    }
    check(together * 4 < either, "each in his own time", together);
    const MapGlobeVehicleAsset plain = person(false);
    MapGlobeCharacterFace none;
    none.bind(plain, 1);
    std::vector<QMatrix4x4> skin = still(plain);
    none.advance(Step, skin, camera, 0.0);
    check(!none.alive() && skin[1].isIdentity(), "a figure without a face");
    if (failures == 0)
        std::printf("Face: ok, %d blinks in a minute\n", blinks);
    return failures == 0 ? 0 : 1;
}
