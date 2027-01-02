#include "map/render/map_globe_character_breath.h"
#include "map/render/map_globe_character_limbs.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <numbers>

namespace
{
int nodeOf(const MapGlobeVehicleAsset &asset, const char *name)
{
    for (int node : asset.skin.nodes)
        if (asset.nodes.at(node).name == QLatin1String(name))
            return node;
    return -1;
}

QMatrix4x4 turnedAbout(const QVector3D &axis, float degrees, const QVector3D &at)
{
    QMatrix4x4 m;
    m.translate(at);
    m.rotate(degrees, axis);
    m.translate(-at);
    return m;
}

QMatrix4x4 moving(const QQuaternion &turn, const QVector3D &from, const QVector3D &to)
{
    QMatrix4x4 m;
    m.translate(to);
    m.rotate(turn);
    m.translate(-from);
    return m;
}
}

void mapGlobeBreathe(const MapGlobeVehicleAsset &asset, std::vector<QMatrix4x4> &skin, const MapGlobeExertion &exertion, double held)
{
    const int spine = nodeOf(asset, "spine"), middle = nodeOf(asset, "spine1"), chest = nodeOf(asset, "spine2"),
              neck = nodeOf(asset, "neck"), head = nodeOf(asset, "head");
    const std::array<int, 2> collars{nodeOf(asset, "clavicle_L"), nodeOf(asset, "clavicle_R")};
    if (std::min({spine, middle, chest, neck, head, collars[0], collars[1]}) < 0 || skin.size() != std::size_t(asset.skin.nodes.size()))
        return;
    // Around the middle of a breath, so that the pose stays what it is.
    const float air = float(exertion.breath() - 0.4 * exertion.depth());
    const float upright = float(std::clamp(1.0 - held, 0.0, 1.0));
    const float worn = float(std::clamp((exertion.exhaustion() - 0.35) / 0.65, 0.0, 1.0) * (1.0 - std::max(exertion.onKnees(), exertion.onHips()))) * upright;
    const float BackDeg = 3.4f * upright;
    constexpr float RiseM = 0.016f, HangDeg = 11.0f, DropM = 0.010f;
    std::vector<int> slot_of(std::size_t(asset.nodes.size()), -1);
    for (std::size_t i = 0; i < skin.size(); ++i)
        slot_of[std::size_t(asset.skin.nodes[i])] = int(i);
    const std::function<QVector3D(int)> at = [&](int node)
    {
        return skin[std::size_t(slot_of[std::size_t(node)])].map(asset.nodes.at(node).transform.map(QVector3D()));
    };
    const QMatrix4x4 &trunk = skin[std::size_t(slot_of[std::size_t(chest)])];
    const QVector3D aside = trunk.mapVector(QVector3D(1, 0, 0)).normalized(), up = trunk.mapVector(QVector3D(0, 1, 0)).normalized();
    // Forwards positive, each against the one below it.
    const std::array<std::pair<int, float>, 4> turns{{{middle, -0.4f * BackDeg * air + 0.35f * HangDeg * worn},
        {chest, -0.6f * BackDeg * air + 0.35f * HangDeg * worn}, {neck, 0.45f * BackDeg * air + 0.15f * HangDeg * worn},
        {head, 0.45f * BackDeg * air + 0.35f * HangDeg * worn}}};
    std::vector<QMatrix4x4> moved(std::size_t(asset.nodes.size()));
    for (int i = 0; i < int(asset.nodes.size()); ++i)
    {
        const bool collar = i == collars[0] || i == collars[1];
        // The collar bones go with the chest although they hang on the neck.
        const int below = collar ? chest : asset.nodes.at(i).parent;
        QMatrix4x4 &now = moved[std::size_t(i)];
        if (below >= 0)
            now = moved[std::size_t(below)];
        for (const std::pair<int, float> &turn : turns)
            if (turn.first == i)
                now = turnedAbout(aside, turn.second, now.map(at(i))) * now;
        if (collar)
        {
            QMatrix4x4 lift;
            lift.translate(up * upright * (RiseM * air - DropM * worn));
            now = lift * now;
        }
    }
    // Ribs and belly get wider, mostly forwards, without what hangs on them.
    const std::array<std::array<float, 3>, 3> wider{{{float(spine), 0.010f, 0.045f}, {float(middle), 0.030f, 0.075f}, {float(chest), 0.025f, 0.075f}}};
    for (std::size_t i = 0; i < skin.size(); ++i)
    {
        const int node = asset.skin.nodes[i];
        skin[i] = moved[std::size_t(node)] * skin[i];
        for (const std::array<float, 3> &part : wider)
            if (int(part[0]) == node)
            {
                const QVector3D joint = asset.nodes.at(node).transform.map(QVector3D());
                QMatrix4x4 wide;
                wide.translate(joint);
                wide.scale(1.0f + part[1] * air, 1.0f, 1.0f + part[2] * air);
                wide.translate(-joint);
                skin[i] = skin[i] * wide;
            }
    }
}

void mapGlobeCatchBreath(const MapGlobeVehicleAsset &asset, std::vector<QMatrix4x4> &world, double on_knees, double on_hips)
{
    using namespace MapGlobeCharacterLimbs;
    const float knees = float(std::clamp(on_knees, 0.0, 1.0)), hips = float(std::clamp(on_hips, 0.0, 1.0));
    if (knees <= 0.001f && hips <= 0.001f)
        return;
    struct Limb { int collar, upper, lower, hand, thumb_side, little_side, thigh, calf, foot; };
    const std::function<Limb(const char *)> limb = [&asset](const char *side)
    {
        const std::function<int(const char *)> find = [&](const char *name) { return nodeOf(asset, (QByteArray(name) + side).constData()); };
        return Limb{find("clavicle"), find("upper_arm"), find("forearm"), find("hand"), find("finger1"), find("finger4"),
                    find("thigh"), find("calf"), find("foot")};
    };
    const std::array<Limb, 2> limbs{limb("_L"), limb("_R")};
    const std::array<int, 6> back{nodeOf(asset, "pelvis"), nodeOf(asset, "spine"), nodeOf(asset, "spine1"), nodeOf(asset, "spine2"),
                                  nodeOf(asset, "neck"), nodeOf(asset, "head")};
    for (const Limb &one : limbs)
        if (std::min({one.collar, one.upper, one.lower, one.hand, one.thumb_side, one.little_side, one.thigh, one.calf, one.foot}) < 0)
            return;
    if (*std::min_element(back.begin(), back.end()) < 0 || world.size() != std::size_t(asset.nodes.size()))
        return;
    const std::vector<QMatrix4x4> upright = world;
    const std::function<QVector3D(int)> at = [&](int node) { return upright[std::size_t(node)].map(QVector3D()); };
    const float thigh_length = (at(limbs[0].calf) - at(limbs[0].thigh)).length();
    const float leg_length = thigh_length + (at(limbs[0].foot) - at(limbs[0].calf)).length();
    std::vector<QMatrix4x4> moved(world.size());

    // Back and legs for a given bend; short arms need more of it.
    const std::function<void(float, float)> bow = [&](float down, float more)
    {
        const std::array<float, 6> forwards{down * 30.0f * more, down * 12.0f * more, down * 10.0f * more, down * 8.0f * more,
                                            -down * 10.0f, -down * 20.0f - hips * 6.0f};
        const std::array<float, 6> straight{0.0f, -hips * 2.0f, -hips * 2.5f, -hips * 2.5f, hips * 1.0f, 0.0f};
        QMatrix4x4 lowered;
        lowered.translate(0.0f, -0.075f * leg_length * down, -0.19f * leg_length * down);
        for (int i = 0; i < int(world.size()); ++i)
        {
            int below = asset.nodes.at(i).parent;
            if (i == limbs[0].collar || i == limbs[1].collar)
                below = back[3];
            if (i == limbs[0].thigh || i == limbs[1].thigh)
                below = back[0];
            moved[std::size_t(i)] = i == back[0] ? lowered : below >= 0 ? moved[std::size_t(below)] : QMatrix4x4();
            for (std::size_t k = 0; k < back.size(); ++k)
                if (back[k] == i)
                    moved[std::size_t(i)] = turnedAbout({1, 0, 0}, forwards[k] + straight[k], moved[std::size_t(i)].map(at(i))) * moved[std::size_t(i)];
            for (std::size_t s = 0; s < limbs.size(); ++s)
            {
                const Limb &one = limbs[s];
                if (i == one.thigh)
                {
                    const QVector3D hip = at(one.thigh), knee = at(one.calf), ankle = at(one.foot);
                    const QVector3D new_hip = moved[std::size_t(i)].map(hip);
                    QVector3D new_ankle = ankle;
                    const QVector3D outwards(s == 0 ? -0.22f : 0.22f, 0.0f, 1.0f);
                    const QVector3D new_knee = bend(new_hip, new_ankle, (knee - hip).length(), (ankle - knee).length(), outwards);
                    moved[std::size_t(one.thigh)] = moving(aligning(knee - hip, {0, 0, 1}, new_knee - new_hip, outwards), hip, new_hip);
                    world[std::size_t(one.calf)] = moving(aligning(ankle - knee, {0, 0, 1}, new_ankle - new_knee, outwards), knee, new_knee);
                    world[std::size_t(one.foot)] = moving(QQuaternion(), ankle, new_ankle);
                }
                if (i == one.calf || i == one.foot)
                    moved[std::size_t(i)] = world[std::size_t(i)];
            }
        }
    };
    // Loose cloth over the legs lies between hand and knee.
    float above_leg = 0.215f * thigh_length;
    const std::function<bool(const MapGlobeVehiclePrimitive &)> loose = [](const MapGlobeVehiclePrimitive &one) { return !one.clothFreedom.empty(); };
    if (std::any_of(asset.meshes.begin(), asset.meshes.end(),
                    [&loose](const QVector<MapGlobeVehiclePrimitive> &mesh) { return std::any_of(mesh.begin(), mesh.end(), loose); }))
        for (const MapGlobeVehicleSkin::Collider &collider : asset.skin.clothColliders)
            if (!collider.fibres && asset.skin.nodes.at(std::size_t(collider.slot)) == limbs[0].thigh)
            {
                constexpr float HandAndClothM = 0.050f;
                above_leg = std::max(above_leg, collider.radius + HandAndClothM);
            }
    struct Hold { QVector3D wrist, reach, thumb, elbow; };
    const std::function<Hold(std::size_t, bool)> hold = [&](std::size_t s, bool knee)
    {
        const Limb &one = limbs[s];
        const float out = s == 0 ? -1.0f : 1.0f;
        if (knee)
        {
            // The heel of the hand above the knee, the fingers over it and a little inwards.
            const QVector3D hip = moved[std::size_t(one.thigh)].map(at(one.thigh)), cap = moved[std::size_t(one.thigh)].map(at(one.calf));
            const QVector3D along = (cap - hip).normalized(), above = across({0, 1, 0.9f}, along);
            return Hold{cap - along * 0.30f * thigh_length + above * above_leg + QVector3D(0.012f * out, 0, 0),
                        along - QVector3D(0.18f * out, 0.10f, 0), QVector3D(-out, 0, 0.1f), QVector3D(0.75f * out, 0.1f, -0.65f)};
        }
        // On the crest of the hip, fingers forwards and down, the thumb behind.
        const QMatrix4x4 &pelvis = moved[std::size_t(back[0])];
        const float wide = std::abs(at(one.thigh).x() - at(back[0]).x());
        return Hold{pelvis.map(at(back[0])) + QVector3D(out * (wide + 0.27f * thigh_length), 0.19f * thigh_length, -0.10f * thigh_length),
                    QVector3D(-0.45f * out, -0.42f, 0.80f), QVector3D(-0.35f * out, 0.55f, -0.55f), QVector3D(0.9f * out, -0.1f, -0.45f)};
    };
    const std::function<float(std::size_t)> armLength = [&](std::size_t s)
    {
        return (at(limbs[s].lower) - at(limbs[s].upper)).length() + (at(limbs[s].hand) - at(limbs[s].lower)).length();
    };
    float more = 1.0f;
    if (knees > 0.001f)
    {
        // As far down as the arms need it, found for the whole way, so that he does not
        // change his mind halfway.
        const std::function<bool(float)> reaches = [&](float bend_more)
        {
            bow(1.0f, bend_more);
            const QVector3D shoulder = moved[std::size_t(limbs[1].upper)].map(at(limbs[1].upper));
            return (hold(1, true).wrist - shoulder).length() < 0.97f * armLength(1);
        };
        if (!reaches(1.0f))
        {
            float too_little = 1.0f, enough = 1.5f;
            for (int step = 0; step < 10; ++step)
            {
                const float half = 0.5f * (too_little + enough);
                (reaches(half) ? enough : too_little) = half;
            }
            more = enough;
        }
    }
    bow(knees, more);
    for (int i = 0; i < int(world.size()); ++i)
        world[std::size_t(i)] = moved[std::size_t(i)] * upright[std::size_t(i)];

    // Arms: from where they hang to what they hold.
    for (std::size_t s = 0; s < limbs.size(); ++s)
    {
        const Limb &one = limbs[s];
        const float most = std::max(knees, hips);
        const Hold wanted = hold(s, knees >= hips);
        const QVector3D shoulder = world[std::size_t(one.upper)].map(QVector3D()), elbow = world[std::size_t(one.lower)].map(QVector3D()),
                        wrist = world[std::size_t(one.hand)].map(QVector3D());
        const QVector3D knuckles = 0.5f * (world[std::size_t(one.thumb_side)].map(QVector3D()) + world[std::size_t(one.little_side)].map(QVector3D()));
        const QVector3D palm = knuckles - wrist, thumb = world[std::size_t(one.thumb_side)].map(QVector3D()) - world[std::size_t(one.little_side)].map(QVector3D());
        const QQuaternion grip = QQuaternion::slerp(QQuaternion(), aligning(palm, thumb, across(wanted.reach, wanted.thumb), wanted.thumb), most);
        QVector3D new_wrist = wrist + (wanted.wrist - wrist) * most;
        const QVector3D hanging = across(elbow - 0.5f * (shoulder + wrist), wrist - shoulder);
        const QVector3D pole = (hanging * (1.0f - most) + wanted.elbow * most).normalized();
        const QVector3D new_elbow = bend(shoulder, new_wrist, (elbow - shoulder).length(), (wrist - elbow).length(), pole);
        const QVector3D side = across(new_elbow - 0.5f * (shoulder + new_wrist), new_wrist - shoulder);
        const QQuaternion upper_turn = aligning(elbow - shoulder, hanging, new_elbow - shoulder, side);
        QQuaternion lower_turn = aligning(wrist - elbow, hanging, new_wrist - new_elbow, side);
        // The forearm takes over half of the hand's twist.
        const QVector3D axis = (new_wrist - new_elbow).normalized();
        const QQuaternion apart = grip * lower_turn.conjugated();
        const double twist = std::remainder(2.0 * std::atan2(double(QVector3D::dotProduct(apart.vector(), axis)), double(apart.scalar())), 2.0 * std::numbers::pi);
        lower_turn = QQuaternion::fromAxisAndAngle(axis, float(0.5 * twist * 180.0 / std::numbers::pi)) * lower_turn;
        const QMatrix4x4 upper_motion = moving(upper_turn, shoulder, shoulder), lower_motion = moving(lower_turn, elbow, new_elbow),
                         hand_motion = moving(grip, wrist, new_wrist);
        for (int i = 0; i < int(world.size()); ++i)
        {
            int node = i;
            while (node >= 0 && node != one.hand && node != one.lower && node != one.upper)
                node = asset.nodes.at(node).parent;
            if (node >= 0)
                world[std::size_t(i)] = (node == one.hand ? hand_motion : node == one.lower ? lower_motion : upper_motion) * world[std::size_t(i)];
        }
    }
}
