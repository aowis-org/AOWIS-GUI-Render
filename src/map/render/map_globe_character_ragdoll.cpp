#include "map/render/map_globe_character_ragdoll.h"

#include <QQuaternion>

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>

using aowis::physics::BodyState;
using aowis::physics::RagdollPart;
using aowis::physics::Vector;

namespace
{
constexpr std::array<const char *, MapGlobeCharacterRagdoll::PartCount> JointNames{
    "pelvis", "spine", "spine2", "head", "upper_arm_L", "forearm_L", "hand_L", "upper_arm_R", "forearm_R", "hand_R",
    "thigh_L", "calf_L", "foot_L", "thigh_R", "calf_R", "foot_R"};

// The model has Z forwards, the physics backwards.
Vector flipped(const QVector3D &v)
{
    return {double(v.x()), double(v.y()), -double(v.z())};
}

QVector3D flipped(const Vector &v)
{
    return QVector3D(float(v.x), float(v.y), -float(v.z));
}

QVector3D column(const QMatrix4x4 &m, int k)
{
    return m.column(k).toVector3D();
}

QQuaternion turnOf(const QMatrix4x4 &m)
{
    return QQuaternion::fromAxes(column(m, 0).normalized(), column(m, 1).normalized(), column(m, 2).normalized()).normalized();
}

// A turn as the axes of a body. Mirrored twice, so it stays a turn.
BodyState poseOf(const QVector3D &joint, const QQuaternion &turn)
{
    BodyState pose;
    pose.center = flipped(joint);
    pose.axisX = flipped(turn.rotatedVector(QVector3D(1, 0, 0)));
    pose.axisY = flipped(turn.rotatedVector(QVector3D(0, 1, 0)));
    pose.axisZ = flipped(turn.rotatedVector(QVector3D(0, 0, -1)));
    return pose;
}

QQuaternion turnOf(const BodyState &pose)
{
    return QQuaternion::fromAxes(flipped(pose.axisX).normalized(), flipped(pose.axisY).normalized(),
                                 -flipped(pose.axisZ).normalized()).normalized();
}

QQuaternion between(const QQuaternion &a, const QQuaternion &b, float share)
{
    return QQuaternion::slerp(a, QQuaternion::dotProduct(a, b) < 0.0f ? -b : b, share).normalized();
}

QMatrix4x4 placed(const QVector3D &rest, const QVector3D &at, const QQuaternion &turn)
{
    QMatrix4x4 m;
    m.translate(at);
    m.rotate(turn);
    m.translate(-rest);
    return m;
}

using Joints = std::array<QVector3D, MapGlobeCharacterRagdoll::PartCount>;

// Masses, thickness and how far everything bends, from the joints at rest.
MapGlobeCharacterRagdoll::Parts build(const Joints &joints, const std::array<QVector3D, 2> &knuckles,
                                      const std::array<QVector3D, 2> &toes, const std::array<BodyState, MapGlobeCharacterRagdoll::PartCount> &poses)
{
    using Body = MapGlobeCharacterRagdoll;
    constexpr double Degree = std::numbers::pi / 180.0;
    const QVector3D forwards(0, 0, 1), sideways(1, 0, 0), up(0, 1, 0);
    Body::Parts parts(std::size_t(Body::PartCount));
    // Bone at rest, its direction in the middle of the range, and the axis that
    // it mostly bends about, in the model's axes.
    const std::function<void(int, int, QVector3D, QVector3D, double, double, const QVector3D &, const QVector3D &, const QVector3D &,
                             double, double, double, double)> set =
        [&](int which, int parent, const QVector3D &from, const QVector3D &to, double radius, double mass, const QVector3D &bone,
            const QVector3D &middle, const QVector3D &hinge, double bend, double aside, double twist, double stiffness)
    {
        RagdollPart &part = parts[std::size_t(which)];
        part.parent = parent;
        part.pose = poses[std::size_t(which)];
        part.from = flipped(from);
        part.to = flipped(to);
        part.radius = radius;
        part.massKg = mass;
        part.bone = flipped(bone.normalized());
        part.middle = flipped(middle.normalized());
        part.hinge = flipped(hinge.normalized());
        part.bend = bend * Degree;
        part.aside = aside * Degree;
        part.twist = twist * Degree;
        part.stiffness = stiffness;
    };
    const std::function<QVector3D(const QVector3D &, const QVector3D &, double)> tilted =
        [](const QVector3D &bone, const QVector3D &towards, double degrees)
    {
        const QVector3D axis = QVector3D::crossProduct(bone.normalized(), towards);
        return axis.lengthSquared() < 1.0e-6f ? bone : QQuaternion::fromAxisAndAngle(axis.normalized(), float(degrees)).rotatedVector(bone);
    };
    const std::function<QVector3D(int)> at = [&joints](int which) { return joints[std::size_t(which)]; };
    const float hips = 0.55f * std::abs(at(Body::ThighL).x() - at(Body::ThighR).x());
    const float shoulders = 0.28f * std::abs(at(Body::UpperArmL).x() - at(Body::UpperArmR).x());
    const float back = (at(Body::Chest) - at(Body::Belly)).length();

    set(Body::Pelvis, -1, {-hips, 0.0f, 0.0f}, {hips, 0.0f, 0.0f}, 0.105, 11.0, up, up, sideways, 30, 30, 30, 0);
    set(Body::Belly, Body::Pelvis, {-0.04f, 0.45f * back, 0.01f}, {0.04f, 0.45f * back, 0.01f}, 0.115, 9.0, up, tilted(up, forwards, 12), sideways, 34, 22, 22, 14);
    set(Body::Chest, Body::Belly, {-shoulders, 0.05f, 0.0f}, {shoulders, 0.05f, 0.0f}, 0.125, 17.0, up, tilted(up, forwards, 10), sideways, 32, 22, 24, 14);
    set(Body::Head, Body::Chest, {0.0f, 0.06f, 0.01f}, {0.0f, 0.11f, 0.02f}, 0.095, 5.5, up, tilted(up, forwards, 4), sideways, 48, 36, 58, 7);
    for (const bool right : {false, true})
    {
        const float outwards = right ? 1.0f : -1.0f;
        const std::size_t side = right ? 1 : 0;
        const int upper = right ? Body::UpperArmR : Body::UpperArmL, lower = upper + 1, hand = upper + 2;
        const int thigh = right ? Body::ThighR : Body::ThighL, calf = thigh + 1, foot = thigh + 2;
        const QVector3D arm = at(lower) - at(upper), forearm = at(hand) - at(lower);
        const QVector3D palm = knuckles[side] - at(hand);
        set(upper, Body::Chest, 0.08f * arm, arm, 0.048, 2.3, arm, {0.62f * outwards, -0.45f, 0.64f}, QVector3D::crossProduct(arm, forwards), 105, 100, 75, 6);
        // The elbow bends forwards only. Some of that is in the rest pose.
        const float bent = float(std::acos(std::clamp(QVector3D::dotProduct(arm.normalized(), forearm.normalized()), -1.0f, 1.0f)) / Degree);
        const QVector3D elbow = bent > 8.0f ? QVector3D::crossProduct(arm, forearm) : QVector3D::crossProduct(arm, forwards);
        set(lower, upper, 0.1f * forearm, forearm, 0.040, 1.5, forearm,
            QQuaternion::fromAxisAndAngle(elbow.normalized(), 72.0f - bent).rotatedVector(forearm), elbow, 76, 12, 85, 3);
        set(hand, lower, 0.2f * palm, 1.3f * palm, 0.034, 0.7, palm, palm, QVector3D::crossProduct(palm, forwards), 55, 35, 20, 1.5);

        const QVector3D leg = at(calf) - at(thigh), shin = at(foot) - at(calf);
        const QVector3D sole = toes[side] - at(foot);
        set(thigh, Body::Pelvis, 0.18f * leg, leg, 0.075, 8.8, leg, tilted(tilted(leg, forwards, 50), sideways * outwards, 8), sideways, 74, 40, 40, 7);
        set(calf, thigh, 0.08f * shin, shin, 0.052, 3.8, shin, tilted(shin, -forwards, 68), sideways, 72, 8, 14, 6);
        set(foot, calf, {0.0f, -0.05f, -0.02f}, QVector3D(0.9f * sole.x(), -0.05f, sole.z() + 0.05f), 0.042, 1.2, sole, sole, sideways, 38, 18, 18, 4);
    }
    return parts;
}
}

void MapGlobeCharacterRagdoll::bind(const MapGlobeVehicleAsset &asset)
{
    this->bound = false;
    this->bones.clear();
    this->order.clear();
    const std::vector<int> &nodes = asset.skin.nodes;
    const std::function<int(const QString &)> find = [&](const QString &name)
    {
        for (std::size_t i = 0; i < nodes.size(); ++i)
            if (asset.nodes.at(nodes[i]).name == name)
                return int(i);
        return -1;
    };
    const std::function<QVector3D(int)> rest = [&](int slot) { return asset.nodes.at(nodes[std::size_t(slot)]).transform.map(QVector3D()); };
    for (std::size_t part = 0; part < JointNames.size(); ++part)
    {
        this->slot_of[part] = find(QString::fromLatin1(JointNames[part]));
        if (this->slot_of[part] < 0)
            return;
    }
    const std::array<std::array<int, 2>, 2> fingers{{{find(QStringLiteral("finger1_L")), find(QStringLiteral("finger4_L"))},
                                                     {find(QStringLiteral("finger1_R")), find(QStringLiteral("finger4_R"))}}};
    const std::array<int, 2> tips{find(QStringLiteral("toe_L")), find(QStringLiteral("toe_R"))};
    for (std::size_t side = 0; side < 2; ++side)
    {
        if (fingers[side][0] < 0 || fingers[side][1] < 0 || tips[side] < 0)
            return;
        this->knuckles[side] = 0.5f * (rest(fingers[side][0]) + rest(fingers[side][1]));
        this->toes[side] = rest(tips[side]);
    }

    this->bones.resize(nodes.size());
    for (std::size_t i = 0; i < nodes.size(); ++i)
    {
        Bone &slot = this->bones[i];
        slot.rest = rest(int(i));
        for (int node = asset.nodes.at(nodes[i]).parent; node >= 0 && slot.carrier < 0; node = asset.nodes.at(node).parent)
        {
            const std::vector<int>::const_iterator above = std::find(nodes.begin(), nodes.end(), node);
            if (above != nodes.end())
                slot.carrier = int(above - nodes.begin());
        }
    }
    for (int part = 0; part < PartCount; ++part)
        this->bones[std::size_t(this->slot_of[std::size_t(part)])].part = part;
    const std::function<void(const char *, int, int)> amid = [&](const char *name, int one, int other)
    {
        if (const int slot = find(QString::fromLatin1(name)); slot >= 0)
        {
            this->bones[std::size_t(slot)].part = one;
            this->bones[std::size_t(slot)].between = other;
        }
    };
    amid("spine1", Belly, Chest);
    amid("neck", Chest, Head);
    // The collar bones hang on the neck in this skeleton, but move with the chest.
    for (const char *name : {"clavicle_L", "clavicle_R"})
        if (const int slot = find(QString::fromLatin1(name)); slot >= 0)
        {
            this->bones[std::size_t(slot)].carrier = this->slot_of[Chest];
            this->bones[std::size_t(slot)].part = Chest;
        }
    // Legs hang on the pelvis, whatever the skeleton says.
    for (const int part : {ThighL, ThighR})
        this->bones[std::size_t(this->slot_of[std::size_t(part)])].carrier = this->slot_of[Pelvis];
    this->bones[std::size_t(this->slot_of[Pelvis])].carrier = -1;
    std::vector<bool> done(nodes.size(), false);
    for (bool more = true; more;)
    {
        more = false;
        for (std::size_t i = 0; i < nodes.size(); ++i)
            if (!done[i] && (this->bones[i].carrier < 0 || done[std::size_t(this->bones[i].carrier)]))
            {
                done[i] = more = true;
                this->order.push_back(int(i));
            }
    }
    this->bound = this->order.size() == nodes.size();
}

MapGlobeCharacterRagdoll::Parts MapGlobeCharacterRagdoll::parts(std::span<const QMatrix4x4> skin) const
{
    if (!this->bound || skin.size() != this->bones.size())
        return {};
    Joints joints;
    std::array<BodyState, PartCount> poses;
    for (std::size_t part = 0; part < joints.size(); ++part)
    {
        const std::size_t slot = std::size_t(this->slot_of[part]);
        joints[part] = this->bones[slot].rest;
        poses[part] = poseOf(skin[slot].map(joints[part]), turnOf(skin[slot]));
    }
    return build(joints, this->knuckles, this->toes, poses);
}

std::array<QVector3D, 2> MapGlobeCharacterRagdoll::ends(const RagdollPart &part)
{
    const std::function<QVector3D(const Vector &)> placed = [&part](const Vector &v)
    {
        return flipped(part.pose.center) + flipped(part.pose.axisX) * float(v.x) + flipped(part.pose.axisY) * float(v.y)
            + flipped(part.pose.axisZ) * float(v.z);
    };
    return {placed(part.from), placed(part.to)};
}

MapGlobeCharacterRagdoll::Parts MapGlobeCharacterRagdoll::standing()
{
    const Joints joints{{{0.0f, 0.90f, 0.0f}, {0.0f, 1.02f, 0.0f}, {0.0f, 1.32f, -0.02f}, {0.0f, 1.59f, 0.01f},
        {-0.21f, 1.43f, -0.02f}, {-0.42f, 1.23f, -0.02f}, {-0.59f, 1.05f, 0.08f}, {0.21f, 1.43f, -0.02f}, {0.42f, 1.23f, -0.02f}, {0.59f, 1.05f, 0.08f},
        {-0.09f, 0.90f, 0.0f}, {-0.11f, 0.50f, 0.02f}, {-0.12f, 0.10f, -0.01f}, {0.09f, 0.90f, 0.0f}, {0.11f, 0.50f, 0.02f}, {0.12f, 0.10f, -0.01f}}};
    std::array<BodyState, PartCount> poses;
    for (std::size_t part = 0; part < joints.size(); ++part)
        poses[part] = poseOf(joints[part], QQuaternion());
    return build(joints, {{{-0.66f, 0.98f, 0.12f}, {0.66f, 0.98f, 0.12f}}}, {{{-0.15f, 0.0f, 0.12f}, {0.15f, 0.0f, 0.12f}}}, poses);
}

std::vector<QMatrix4x4> MapGlobeCharacterRagdoll::skin(Poses poses, std::span<const QMatrix4x4> start) const
{
    if (!this->bound || poses.size() != std::size_t(PartCount))
        return {};
    const bool began = start.size() == this->bones.size();
    std::array<QQuaternion, PartCount> turned;
    for (std::size_t part = 0; part < turned.size(); ++part)
        turned[part] = turnOf(poses[part]);
    std::vector<QMatrix4x4> result(this->bones.size());
    std::vector<QQuaternion> turns(this->bones.size());
    std::vector<QVector3D> places(this->bones.size());
    for (const int index : this->order)
    {
        const std::size_t i = std::size_t(index);
        const Bone &slot = this->bones[i];
        const std::size_t carrier = slot.carrier < 0 ? i : std::size_t(slot.carrier);
        if (slot.part >= 0)
            turns[i] = slot.between < 0 ? turned[std::size_t(slot.part)]
                : between(turned[std::size_t(slot.part)], turned[std::size_t(slot.between)], 0.5f);
        else
            turns[i] = turns[carrier] * (began ? turnOf(start[carrier]).conjugated() * turnOf(start[i]) : QQuaternion());
        // Hangs on its joint, so that a hard pull does not tear the skin.
        places[i] = slot.carrier < 0 ? flipped(poses[0].center)
            : places[carrier] + turns[carrier].rotatedVector(slot.rest - this->bones[carrier].rest);
        result[i] = placed(slot.rest, places[i], turns[i]);
    }
    return result;
}

std::vector<QMatrix4x4> MapGlobeCharacterRagdoll::blend(std::span<const QMatrix4x4> from, std::span<const QMatrix4x4> to, double share) const
{
    if (!this->bound || from.size() != this->bones.size() || to.size() != this->bones.size())
        return {to.begin(), to.end()};
    const float s = float(std::clamp(share, 0.0, 1.0));
    std::vector<QMatrix4x4> result(this->bones.size());
    std::vector<QQuaternion> turns(this->bones.size());
    std::vector<QVector3D> places(this->bones.size());
    for (const int index : this->order)
    {
        const std::size_t i = std::size_t(index);
        const Bone &slot = this->bones[i];
        const QQuaternion first = turnOf(from[i]), last = turnOf(to[i]);
        const QVector3D start = from[i].map(slot.rest), end = to[i].map(slot.rest);
        if (slot.carrier < 0)
        {
            turns[i] = between(first, last, s);
            places[i] = start + (end - start) * s;
        }
        else
        {
            const std::size_t carrier = std::size_t(slot.carrier);
            const QVector3D joint = this->bones[carrier].rest;
            const QQuaternion first_back = turnOf(from[carrier]).conjugated(), last_back = turnOf(to[carrier]).conjugated();
            const QVector3D offset_first = first_back.rotatedVector(start - from[carrier].map(joint));
            const QVector3D offset_last = last_back.rotatedVector(end - to[carrier].map(joint));
            turns[i] = (turns[carrier] * between(first_back * first, last_back * last, s)).normalized();
            places[i] = places[carrier] + turns[carrier].rotatedVector(offset_first + (offset_last - offset_first) * s);
        }
        result[i] = placed(slot.rest, places[i], turns[i]);
    }
    return result;
}

float MapGlobeCharacterRagdoll::lowest(std::span<const QMatrix4x4> skin) const
{
    float result = this->bound && skin.size() == this->bones.size() ? 9.0f : 0.0f;
    for (std::size_t i = 0; result != 0.0f && i < skin.size(); ++i)
        result = std::min(result, skin[i].map(this->bones[i].rest).y());
    return result;
}

QVector3D MapGlobeCharacterRagdoll::pelvis(std::span<const QMatrix4x4> skin) const
{
    if (!this->bound || skin.size() != this->bones.size())
        return QVector3D(0.0f, 0.9f, 0.0f);
    const std::size_t slot = std::size_t(this->slot_of[Pelvis]);
    return skin[slot].map(this->bones[slot].rest);
}
