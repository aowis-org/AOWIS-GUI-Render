#include "map/render/map_caps_lock.h"
#include "map/render/map_globe_character.h"
#include "map/render/map_globe_character_eyes.h"

#include <cmath>
#include <cstdio>
#include <map>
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

struct Place { const char *name; const char *parent; QVector3D at; };

MapGlobeVehicleAsset person()
{
    MapGlobeVehicleAsset asset;
    std::map<QString, int> known;
    for (const Place &place : std::vector<Place>{{"pelvis", nullptr, {0, .90f, 0}}, {"spine", "pelvis", {0, 1.02f, 0}},
                                                 {"neck", "spine", {0, 1.50f, -.03f}}, {"head", "neck", {0, 1.57f, 0}},
                                                 {"eye_L", "head", {-.03f, 1.65f, .08f}}, {"eye_R", "head", {.03f, 1.65f, .08f}}})
    {
        MapGlobeVehicleNode node;
        node.name = QLatin1String(place.name);
        node.parent = place.parent ? known.at(QLatin1String(place.parent)) : -1;
        node.transform.translate(place.at);
        QMatrix4x4 inverse;
        inverse.translate(-place.at);
        known[node.name] = int(asset.nodes.size());
        asset.skin.nodes.push_back(int(asset.nodes.size()));
        asset.skin.inverseBind.push_back(inverse);
        asset.nodes.append(node);
    }
    return asset;
}

QVector3D towards(double yaw_deg, double pitch_down_deg)
{
    const double yaw = yaw_deg * std::numbers::pi / 180.0, pitch = pitch_down_deg * std::numbers::pi / 180.0;
    return QVector3D(float(std::cos(pitch) * std::sin(yaw)), float(-std::sin(pitch)), float(std::cos(pitch) * std::cos(yaw)));
}

void eyes()
{
    const MapGlobeVehicleAsset asset = person();
    const std::vector<QMatrix4x4> rest(std::size_t(asset.skin.nodes.size()));
    MapGlobeCharacterEyes eyes;
    check(!eyes.usable() && !eyes.eye(rest, {0, 0, 1}, 1.0), "nothing without a figure");
    eyes.bind(asset);
    check(eyes.usable(), "finds neck and head");

    const QVector3D ahead = eyes.eye(rest, towards(0, 0), 1.0).value_or(QVector3D());
    check((ahead - QVector3D(0, 1.65f, .08f)).length() < 1e-4f, "between the eyes");
    // Looking down the eyes go forwards and down in a curve, steadily.
    QVector3D before = ahead;
    for (int pitch = 2; pitch <= 88; pitch += 2)
    {
        const QVector3D now = eyes.eye(rest, towards(0, pitch), 1.0).value_or(QVector3D());
        check(now.y() < before.y() + 1e-4f && (now - before).length() < 0.02f, "goes down in a curve", pitch);
        before = now;
    }
    check(before.z() > ahead.z() + 0.03f, "in front of the neck when looking down", before.z());
    const QVector3D crouched = eyes.eye(rest, towards(0, 60), 0.0).value_or(QVector3D());
    check(eyes.eye(rest, towards(0, 60), 1.0)->z() > crouched.z() + 0.01f, "leans further only when upright");
    // All the way round, without a jump and never through himself.
    before = eyes.eye(rest, towards(-180, 0), 1.0).value_or(QVector3D());
    for (int yaw = -176; yaw <= 180; yaw += 4)
    {
        const QVector3D now = eyes.eye(rest, towards(yaw, 0), 1.0).value_or(QVector3D());
        check((now - before).length() < 0.02f, "steady all the way round", yaw);
        check(QVector3D::dotProduct(now - QVector3D(0, now.y(), -.03f), towards(yaw, 0)) > 0.05f, "eyes ahead of the neck", yaw);
        before = now;
    }

    // The head follows the view as far as a neck can, the trunk stays.
    std::vector<QMatrix4x4> pose = rest;
    eyes.look(pose, towards(30, 40));
    check((pose[3].mapVector(QVector3D(0, 0, 1)) - towards(30, 40)).length() < 1e-3f, "the head looks there");
    check(pose[0] == rest[0] && pose[1] == rest[1], "the trunk stays");
    check((pose[2].map(QVector3D(0, 1.57f, 0)) - pose[3].map(QVector3D(0, 1.57f, 0))).length() < 1e-4f, "head on the neck");
    pose = rest;
    eyes.look(pose, towards(170, 0));
    const QVector3D aside = pose[3].mapVector(QVector3D(0, 0, 1));
    check(std::abs(std::atan2(aside.x(), aside.z()) * 180.0 / std::numbers::pi - MapGlobeCharacterEyes::MostYawDeg) < 0.1, "no owl");

    // Collar bones hang on the neck, but the arms do not turn with the view.
    MapGlobeVehicleAsset armed = asset;
    for (const QString &name : {QStringLiteral("clavicle_L"), QStringLiteral("hand_L")})
    {
        MapGlobeVehicleNode node = armed.nodes[2];
        node.name = name;
        node.parent = name == QStringLiteral("clavicle_L") ? 2 : int(armed.nodes.size()) - 1;
        armed.skin.nodes.push_back(int(armed.nodes.size()));
        armed.skin.inverseBind.push_back(QMatrix4x4());
        armed.nodes.append(node);
    }
    eyes.bind(armed);
    pose.assign(std::size_t(armed.skin.nodes.size()), QMatrix4x4());
    eyes.look(pose, towards(30, 40));
    check(pose[pose.size() - 1].isIdentity() && pose[pose.size() - 2].isIdentity() && !pose[2].isIdentity(), "the arms stay where they are");

    MapGlobeVehicleAsset bodiless = asset;
    bodiless.nodes[3].name = QStringLiteral("something");
    eyes.bind(bodiless);
    check(!eyes.usable(), "unusable without a head");
}

void withoutHead()
{
    MapGlobeVehicleAsset asset = person();
    asset.skin.fibres.resize(2);
    asset.skin.fibres[0].freedom = 0.0f;
    asset.skin.fibres[1].freedom = 0.2f;
    // Four triangles: trunk, face, fixed fibres, loose fibres.
    MapGlobeVehiclePrimitive primitive;
    for (quint32 triangle = 0; triangle < 4; ++triangle)
        for (quint32 corner = 0; corner < 3; ++corner)
        {
            primitive.vertices.append(MapGlobeVehicleVertex());
            primitive.indices.append(3 * triangle + corner);
            primitive.joints.push_back({quint8(triangle == 0 ? 1 : triangle == 1 ? 4 : 3), 0, 0, 0});
            primitive.weights.push_back({1.0f, 0.0f, 0.0f, 0.0f});
            primitive.fibrePoint.push_back(triangle < 2 ? -1.0f : float(triangle - 2));
        }
    check(mapGlobeIndicesWithoutHead(asset, primitive) == std::vector<quint32>({0, 1, 2, 9, 10, 11}), "trunk and loose fibres remain");
    primitive.fibrePoint.clear();
    primitive.clothFreedom.assign(12, 0.0f);
    std::fill(primitive.clothFreedom.begin() + 3, primitive.clothFreedom.begin() + 6, 0.1f);
    check(mapGlobeIndicesWithoutHead(asset, primitive) == std::vector<quint32>({0, 1, 2, 3, 4, 5}), "trunk and loose cloth remain");
}

void steps()
{
    MapGlobeCharacterAnimator animator;
    animator.reset(0.0);
    animator.setLook(0.0);
    for (int i = 0; i < 120; ++i)
        animator.advance(1.0 / 60, 0.0, -1.6 / 60, false);
    check(std::abs(std::remainder(animator.headingDeg(), 360.0)) < 1.0, "steps backwards, does not turn round", animator.headingDeg());
    for (int i = 0; i < 120; ++i)
        animator.advance(1.0 / 60, 1.6 / 60, 0.0, false);
    check(std::abs(std::remainder(animator.headingDeg(), 360.0)) <= MapGlobeCharacterAnimator::LookTwistDeg + 1.0, "stays under the view sideways",
          animator.headingDeg());
    animator.setLook(std::nullopt);
    for (int i = 0; i < 120; ++i)
        animator.advance(1.0 / 60, 1.6 / 60, 0.0, false);
    check(std::abs(animator.headingDeg() - 90.0) < 1.0, "turns to where it goes otherwise", animator.headingDeg());
}

QKeyEvent key(QEvent::Type type, int code, quint32 state, bool repeated = false)
{
    return QKeyEvent(type, code, Qt::NoModifier, 0, 0, state, QString(), repeated);
}

void capsLock()
{
    using Platform = MapCapsLockPlatform;
    const std::optional<bool> on(true), off(false);
    // Any key tells the state, whoever switched it.
    for (const std::pair<Platform, quint32> &one : {std::pair<Platform, quint32>{Platform::Xkb, 0x2}, {Platform::Windows, 0x100}, {Platform::Mac, 0x10000}})
    {
        check(mapCapsLock(key(QEvent::KeyPress, Qt::Key_W, one.second), false, one.first) == on, "on with any key", int(one.first));
        check(mapCapsLock(key(QEvent::KeyPress, Qt::Key_W, 0), true, one.first) == off, "off with any key", int(one.first));
    }
    // Under X11 and Wayland the event has the state from before the key.
    check(mapCapsLock(key(QEvent::KeyPress, Qt::Key_CapsLock, 0), false, Platform::Xkb) == on, "switches on");
    check(mapCapsLock(key(QEvent::KeyPress, Qt::Key_CapsLock, 0x2), true, Platform::Xkb) == off, "switches off");
    check(!mapCapsLock(key(QEvent::KeyRelease, Qt::Key_CapsLock, 0x2), true, Platform::Xkb), "the release says nothing");
    check(mapCapsLock(key(QEvent::KeyPress, Qt::Key_CapsLock, 0x100), false, Platform::Windows) == on, "switches on under Windows");
    // Elsewhere only the key itself is known.
    check(mapCapsLock(key(QEvent::KeyPress, Qt::Key_CapsLock, 0), false, Platform::Other) == on, "toggles");
    check(mapCapsLock(key(QEvent::KeyPress, Qt::Key_CapsLock, 0), true, Platform::Other) == off, "toggles back");
    check(!mapCapsLock(key(QEvent::KeyPress, Qt::Key_CapsLock, 0, true), true, Platform::Other), "no repeats");
    check(!mapCapsLock(key(QEvent::KeyPress, Qt::Key_W, 0), true, Platform::Other), "other keys say nothing");
}
}

int main()
{
    eyes();
    withoutHead();
    steps();
    capsLock();
    if (failures == 0)
        std::puts("character eyes: ok");
    return failures == 0 ? 0 : 1;
}
