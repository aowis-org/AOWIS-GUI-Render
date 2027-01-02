#include "map/render/map_globe_character.h"
#include "map/render/map_globe_character_seat.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <map>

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

constexpr float Height = 1.80f;

// The joints of a standing person, arms spread by 45 degrees.
MapGlobeVehicleAsset person(float size, float arms = 1.0f)
{
    MapGlobeVehicleAsset asset;
    std::map<QString, int> known;
    const std::function<void(const QString &, const QString &, QVector3D)> joint = [&](const QString &name, const QString &parent, QVector3D place) {
        MapGlobeVehicleNode node;
        node.name = name;
        node.parent = parent.isEmpty() ? -1 : known.at(parent);
        node.transform.translate(place * size);
        known[name] = int(asset.nodes.size());
        asset.skin.nodes.push_back(int(asset.nodes.size()));
        QMatrix4x4 inverse;
        inverse.translate(-place * size);
        asset.skin.inverseBind.push_back(inverse);
        asset.nodes.append(node);
    };
    joint("pelvis", {}, {0, .90f, 0});
    joint("spine", "pelvis", {0, 1.02f, 0});
    joint("spine1", "spine", {0, 1.16f, 0});
    joint("spine2", "spine1", {0, 1.30f, -.02f});
    joint("neck", "spine2", {0, 1.50f, -.03f});
    joint("head", "neck", {0, 1.57f, 0});
    for (const float s : {-1.0f, 1.0f})
    {
        const QString side = s < 0 ? "_L" : "_R";
        const QVector3D shoulder(s * .20f, 1.41f, -.03f);
        const std::function<QVector3D(QVector3D)> arm = [&](QVector3D place) { return shoulder + (place - shoulder) * arms; };
        joint("clavicle" + side, "neck", {s * .07f, 1.44f, -.03f});
        joint("upper_arm" + side, "clavicle" + side, {s * .20f, 1.41f, -.03f});
        joint("forearm" + side, "upper_arm" + side, arm({s * .40f, 1.22f, -.03f}));
        joint("hand" + side, "forearm" + side, arm({s * .57f, 1.04f, .06f}));
        joint("finger1" + side, "hand" + side, arm({s * .61f, .97f, .13f}));
        joint("finger4" + side, "hand" + side, arm({s * .64f, .97f, .06f}));
        joint("thigh" + side, "spine", {s * .09f, .90f, 0});
        joint("calf" + side, "thigh" + side, {s * .10f, .50f, 0});
        joint("foot" + side, "calf" + side, {s * .11f, .10f, -.03f});
        joint("toe" + side, "foot" + side, {s * .14f, .01f, .10f});
    }
    return asset;
}

struct Sitting
{
    const MapGlobeVehicleAsset &asset;
    std::vector<QMatrix4x4> matrices;
    QVector3D rest(const QString &name) const
    {
        for (const MapGlobeVehicleNode &node : this->asset.nodes)
            if (node.name == name)
                return node.transform.map(QVector3D());
        return {};
    }
    QVector3D at(const QString &name) const { return carried(name, rest(name)); }
    QVector3D carried(const QString &name, const QVector3D &point) const
    {
        for (std::size_t i = 0; i < this->matrices.size(); ++i)
            if (this->asset.nodes.at(this->asset.skin.nodes.at(qsizetype(i))).name == name)
                return this->matrices[i].map(point);
        return {};
    }
};
}

int main()
{
    for (const MapGlobeVehicleKind kind : {MapGlobeVehicleKind::Sherp, MapGlobeVehicleKind::Motorbike,
                                           MapGlobeVehicleKind::Buggy, MapGlobeVehicleKind::DesertBuggy})
        for (const std::pair<float, float> build : {std::pair<float, float>{0.94f, 1.0f}, {0.96f, 0.93f}, {1.0f, 1.0f}, {1.03f, 1.0f}})
        {
            const float size = build.first;
            const MapGlobeVehicleAsset asset = person(size, build.second);
            const MapGlobeSeat seat = mapGlobeSeat(kind);
            const Sitting sitting{asset, mapGlobeSeatedPose(asset, seat, Height * size)};
            check(sitting.matrices.size() == std::size_t(asset.skin.nodes.size()), "one matrix per joint", int(kind));
            if (sitting.matrices.empty())
                continue;
            const QVector3D slid = sitting.at("pelvis") - seat.hip;
            check(std::abs(slid.x()) + std::abs(slid.y()) < 1e-4f && slid.z() > -1e-4f
                && slid.z() < (kind == MapGlobeVehicleKind::Motorbike ? 0.09f : 1e-4f), "hips on the seat", slid.z());
            check(sitting.at("head").y() + (Height - 1.57f) * size < seat.headroom_y + 0.02f, "head under the roof", sitting.at("head").y());
            check(sitting.at("head").y() - seat.hip.y() > 0.5f, "sits upright", sitting.at("head").y());
            for (std::size_t s = 0; s < 2; ++s)
            {
                const QString side = s == 0 ? "_L" : "_R";
                const float outwards = s == 0 ? -1.0f : 1.0f;
                for (const std::pair<QString, QString> &bone : {std::pair<QString, QString>{"upper_arm", "forearm"}, {"forearm", "hand"},
                                                                {"thigh", "calf"}, {"calf", "foot"}})
                {
                    const float before = (sitting.rest(bone.first + side) - sitting.rest(bone.second + side)).length();
                    const float after = (sitting.at(bone.first + side) - sitting.at(bone.second + side)).length();
                    check(std::abs(before - after) < 1e-3f, "bones keep their length", after - before);
                }
                // The middle of the palm is up to 5 cm from the axis it holds.
                const QVector3D knuckles = 0.5f * (sitting.at("finger1" + side) + sitting.at("finger4" + side));
                check((knuckles - seat.hands[s].grip).length() < 0.065f, "hand at the grip", (knuckles - seat.hands[s].grip).length());
                check(QVector3D::dotProduct(sitting.at("finger1" + side) - sitting.at("finger4" + side), seat.hands[s].thumb) > 0.0f, "thumb on its side");
                const QVector3D toe = sitting.rest("toe" + side);
                const float off = (sitting.carried("foot" + side, {toe.x(), 0.0f, toe.z()}) - seat.feet[s].ball).length();
                check(off < 0.05f, "foot on the pedal", off);
                const QVector3D knee = sitting.at("calf" + side);
                check(knee.z() > sitting.at("thigh" + side).z() + 0.2f, "knee in front of the hip", knee.z());
                check(outwards * (knee.x() - seat.hip.x()) > 0.0f, "legs not crossed", knee.x());
            }
        }

    // Passengers next to the driver.
    for (const MapGlobeVehicleKind kind : {MapGlobeVehicleKind::Sherp, MapGlobeVehicleKind::Buggy, MapGlobeVehicleKind::DesertBuggy})
    {
        const MapGlobeSeat first = mapGlobePassengerSeats(kind).at(0), *const seat = &first;
        const MapGlobeVehicleAsset asset = person(1.0f);
        const Sitting sitting{asset, mapGlobeSeatedPose(asset, *seat, Height)};
        check(!sitting.matrices.empty() && seat->hip.x() > 0.25f && mapGlobeSeat(kind).hip.x() < -0.25f, "passenger on the right", int(kind));
        if (sitting.matrices.empty())
            continue;
        for (std::size_t s = 0; s < 2; ++s)
        {
            const QString side = s == 0 ? "_L" : "_R";
            const QVector3D palm = 0.5f * (sitting.at("finger1" + side) + sitting.at("finger4" + side));
            const QVector3D hip = sitting.at("thigh" + side), knee = sitting.at("calf" + side);
            const QVector3D along = (knee - hip).normalized();
            const float off = (palm - hip - along * QVector3D::dotProduct(palm - hip, along)).length();
            check(off > 0.03f && off < 0.17f && palm.y() > hip.y(), "hands on the thighs", off);
        }
    }
    // On the benches of the SHERP: under the roof, feet on the floor, everybody in a place of his own.
    {
        const std::vector<MapGlobeSeat> seats = mapGlobePassengerSeats(MapGlobeVehicleKind::Sherp);
        check(seats.size() == 7, "seven passengers", double(seats.size()));
        std::vector<QVector3D> chests;
        for (std::size_t i = 0; i < seats.size(); ++i)
        {
            const MapGlobeVehicleAsset asset = person(1.0f);
            const Sitting sitting{asset, mapGlobeSeatedPose(asset, seats[i], Height)};
            QMatrix4x4 basis;
            basis.setColumn(1, {0, 0, 1, 0});
            basis.setColumn(2, {0, 1, 0, 0});
            const QVector3D by = mapGlobeTurnToSeat(seats[i], basis);
            const std::function<QVector3D(const QVector3D &)> placed = [&](const QVector3D &v)
            {
                return by + basis.mapVector(QVector3D(v.x(), v.z(), v.y()));
            };
            check((placed(seats[i].hip) - seats[i].hip).length() < 1e-5f, "turns about his hips", int(i));
            check(sitting.at("head").y() + (Height - 1.57f) < seats[i].headroom_y + 0.02f, "head under the roof", sitting.at("head").y());
            chests.push_back(placed(sitting.at("spine2")));
            for (const QString side : {"_L", "_R"})
            {
                const QVector3D toe = sitting.rest("toe" + side);
                check((sitting.carried("foot" + side, {toe.x(), 0.0f, toe.z()}) - seats[i].feet[side == "_L" ? 0 : 1].ball).length() < 0.05f, "feet on the floor", int(i));
                if (i > 0)
                {
                    const QVector3D knee = placed(sitting.at("calf" + side)), foot = placed(sitting.at("foot" + side));
                    check(std::abs(knee.x()) < std::abs(seats[i].hip.x()) && knee.x() * seats[i].hip.x() > 0.0f, "knees towards the aisle", knee.x());
                    check(foot.x() * seats[i].hip.x() > 0.0f && (foot.z() < -0.46f || std::abs(foot.x()) > 0.33f), "feet beside those opposite and clear of the engine", std::abs(foot.x()));
                }
            }
        }
        for (std::size_t i = 0; i < chests.size(); ++i)
            for (std::size_t k = 0; k < i; ++k)
                check((chests[i] - chests[k]).length() > 0.42f, "room between them", (chests[i] - chests[k]).length());
    }
    // And behind him.
    {
        const MapGlobeVehicleAsset asset = person(1.0f);
        const std::vector<MapGlobeSeat> seats = mapGlobePassengerSeats(MapGlobeVehicleKind::Motorbike);
        check(seats.size() == 1, "a second seat on the motorbike");
        const MapGlobeSeat *const seat = seats.data();
        const Sitting driver{asset, mapGlobeSeatedPose(asset, mapGlobeSeat(MapGlobeVehicleKind::Motorbike), Height)};
        const Sitting behind{asset, mapGlobeSeatedPose(asset, *seat, Height)};
        check(behind.at("spine2").z() < driver.at("spine2").z() - 0.3f && behind.at("head").z() < driver.at("head").z() - 0.3f, "room between them",
              driver.at("spine2").z() - behind.at("spine2").z());
        for (const QString side : {"_L", "_R"})
        {
            const float outwards = side == "_L" ? -1.0f : 1.0f;
            const QVector3D palm = 0.5f * (behind.at("finger1" + side) + behind.at("finger4" + side));
            check((palm - driver.at("spine")).length() < 0.24f && outwards * palm.x() > 0.10f, "hands at his waist", (palm - driver.at("spine")).length());
            check(outwards * behind.at("calf" + side).x() > 0.16f && behind.at("calf" + side).z() > behind.at("thigh" + side).z() + 0.2f, "knees beside him",
                  behind.at("calf" + side).x());
            check(behind.at("foot" + side).y() > driver.at("foot" + side).y() + 0.05f, "on pegs of his own");
        }
    }

    // Both hands stay on the grips as far as the handlebar turns, for short arms too, and
    // the rider goes along without a jerk.
    for (const float size : {0.94f, 1.0f})
    {
        const MapGlobeVehicleAsset asset = person(size, size < 1.0f ? 0.95f : 1.0f);
        std::optional<QVector3D> before;
        float farthest = 0.0f, most = 0.0f;
        for (int step = -55; step <= 55; ++step)
        {
            MapGlobeSeat seat = mapGlobeSeat(MapGlobeVehicleKind::Motorbike);
            mapGlobeTurnHandlebar(seat, {0, 1.145f, .418f}, {0, .902f, -.431f}, step * 0.01);
            const Sitting sitting{asset, mapGlobeSeatedPose(asset, seat, Height * size)};
            for (std::size_t s = 0; s < 2; ++s)
            {
                const QString side = s == 0 ? "_L" : "_R";
                farthest = std::max(farthest, (0.5f * (sitting.at("finger1" + side) + sitting.at("finger4" + side)) - seat.hands[s].grip).length());
            }
            if (before)
                most = std::max(most, (sitting.at("head") - *before).length());
            before = sitting.at("head");
        }
        check(farthest < 0.05f, "both hands on a turned handlebar", farthest);
        check(most < 0.02f, "without a jerk", most);
        std::printf("handlebar: palm %.3f m from the grip at most, head %.3f m per hundredth\n", double(farthest), double(most));
    }

    // The hands go with the handlebar: to the right, the right one comes back.
    MapGlobeSeat turned = mapGlobeSeat(MapGlobeVehicleKind::Motorbike);
    const MapGlobeSeat straight = turned;
    mapGlobeTurnHandlebar(turned, {0, 1.145f, .418f}, {0, .902f, -.431f}, -0.4);
    const float left = turned.hands[0].grip.z() - straight.hands[0].grip.z(), right = turned.hands[1].grip.z() - straight.hands[1].grip.z();
    check(left * right < 0.0f && std::abs(left) > 0.05f, "grips turn about the steering head", left);
    check(std::abs((turned.hands[0].grip - turned.hands[1].grip).length() - (straight.hands[0].grip - straight.hands[1].grip).length()) < 1e-4f,
          "the handlebar stays rigid");

    // Crouching keeps the feet where the clips put them.
    MapGlobeVehicleAsset clips = person(1.0f);
    for (const char *name : {"idle", "walk", "run", "air"})
    {
        MapGlobeVehicleClip clip;
        clip.name = QString::fromLatin1(name);
        clip.duration = 1.0f;
        clips.clips.push_back(clip);
    }
    // Clips pose the nodes by their local transforms.
    for (MapGlobeVehicleNode &node : clips.nodes)
        node.translation = node.transform.map(QVector3D())
            - (node.parent >= 0 ? clips.nodes.at(node.parent).transform.map(QVector3D()) : QVector3D());
    MapGlobeCharacterAnimator animator;
    animator.setCrouch(1.0);
    const Sitting low{clips, animator.skinMatrices(clips)};
    check(low.matrices.size() == std::size_t(clips.skin.nodes.size()), "crouch pose");
    if (!low.matrices.empty())
    {
        check(low.at("head").y() < low.rest("head").y() - 0.35f, "head goes down", low.at("head").y());
        for (const QString side : {"_L", "_R"})
        {
            check((low.at("foot" + side) - low.rest("foot" + side)).length() < 0.03f, "feet stay");
            check(low.at("calf" + side).z() > low.rest("calf" + side).z() + 0.2f, "knees forwards");
            const float before = (low.rest("thigh" + side) - low.rest("calf" + side)).length();
            check(std::abs((low.at("thigh" + side) - low.at("calf" + side)).length() - before) < 1e-3f, "legs keep their length");
        }
    }

    MapGlobeVehicleAsset other = person(1.0f);
    other.nodes[0].name = "hips";
    check(mapGlobeSeatedPose(other, straight, Height).empty(), "no pose for an unknown skeleton");
    if (failures == 0)
        std::puts("Seated figure: ok");
    return failures == 0 ? 0 : 1;
}
