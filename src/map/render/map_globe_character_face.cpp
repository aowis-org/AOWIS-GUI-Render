#include "map/render/map_globe_character_face.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace
{
constexpr double Degrees = 180.0 / std::numbers::pi;
// How far eyes and head turn.
constexpr double EyeYawDeg = 30.0, EyeUpDeg = 16.0, EyeDownDeg = 22.0;
constexpr double HeadYawDeg = 30.0, HeadPitchDeg = 14.0;
// A blink: down fast, up slower.
constexpr double CloseS = 0.075, ShutS = 0.03, OpenS = 0.17;

double settle(double seconds, double time_constant)
{
    return 1.0 - std::exp(-seconds / time_constant);
}

double smooth(double t)
{
    t = std::clamp(t, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

QMatrix4x4 turned(double yaw_deg, double pitch_deg)
{
    QMatrix4x4 m;
    m.rotate(float(yaw_deg), 0, 1, 0);
    m.rotate(float(pitch_deg), 1, 0, 0);
    return m;
}

QMatrix4x4 shifted(double x_mm, double y_mm, double z_mm)
{
    QMatrix4x4 m;
    m.translate(float(0.001 * x_mm), float(0.001 * y_mm), float(0.001 * z_mm));
    return m;
}
}

void MapGlobeCharacterFace::bind(const MapGlobeVehicleAsset &asset, unsigned number)
{
    clear();
    this->dice.seed(7919u * number + 17u);
    const std::size_t count = std::size_t(asset.skin.nodes.size());
    this->places.resize(count);
    const std::array<const char *, 2> suffix{"_L", "_R"};
    for (std::size_t slot = 0; slot < count; ++slot)
    {
        const int index = asset.skin.nodes[slot];
        const MapGlobeVehicleNode &node = asset.nodes.at(index);
        this->places[slot] = node.transform.map(QVector3D());
        if (node.name == QLatin1String("jaw"))
            this->jaw = int(slot);
        if (node.name == QLatin1String("head"))
            this->head = int(slot);
        for (std::size_t s = 0; s < 2; ++s)
        {
            Side &side = this->sides[s];
            const std::array<std::pair<const char *, int *>, 7> wanted{{{"eye", &side.eye}, {"lid_top", &side.lid_top},
                {"lid_fold", &side.lid_fold}, {"lid_bottom", &side.lid_bottom}, {"brow_inner", &side.brow_inner},
                {"brow_outer", &side.brow_outer}, {"mouth_corner", &side.mouth_corner}}};
            for (const std::pair<const char *, int *> &one : wanted)
                if (node.name == QLatin1String(one.first) + QLatin1String(suffix[s]))
                    *one.second = int(slot);
        }
    }
    this->bound = this->head >= 0 && this->sides[0].eye >= 0 && this->sides[1].eye >= 0;
    if (!this->bound)
        return;
    const int head_node = asset.skin.nodes[std::size_t(this->head)];
    for (std::size_t slot = 0; slot < count; ++slot)
    {
        int node = asset.skin.nodes[slot];
        while (node >= 0 && node != head_node)
            node = asset.nodes.at(node).parent;
        if (node == head_node)
            this->head_slots.push_back(int(slot));
    }
    this->until_blink_s = random(0.5, 4.0);
    this->clock_s = random(0.0, 60.0);
}

double MapGlobeCharacterFace::random(double from, double to)
{
    return from + (to - from) * double(this->dice()) / double(std::mt19937::max());
}

void MapGlobeCharacterFace::startBlink()
{
    if (this->blink_s < 0.0)
        this->blink_s = 0.0;
}

void MapGlobeCharacterFace::advanceBlink(double seconds)
{
    this->until_blink_s -= seconds;
    if (this->until_blink_s <= 0.0)
    {
        startBlink();
        // Now and then twice.
        this->blink_again = !this->blink_again && random(0.0, 1.0) < 0.13;
        this->until_blink_s = this->blink_again ? CloseS + ShutS + OpenS + 0.06 : random(1.8, 6.0);
    }
    if (this->blink_s < 0.0)
    {
        this->shut = 0.0;
        return;
    }
    this->blink_s += seconds;
    this->shut = this->blink_s < CloseS ? smooth(this->blink_s / CloseS)
        : this->blink_s < CloseS + ShutS ? 1.0 : 1.0 - smooth((this->blink_s - CloseS - ShutS) / OpenS);
    if (this->blink_s >= CloseS + ShutS + OpenS)
        this->blink_s = -1.0;
}

void MapGlobeCharacterFace::chooseGaze(bool camera_seen, double effort)
{
    // Who is looked at looks back, but nobody stares.
    const bool away = this->at_camera && random(0.0, 1.0) < 0.6;
    this->at_camera = camera_seen && !away;
    if (this->at_camera)
    {
        this->glance = {random(-0.7, 0.7), random(-0.5, 0.5)};
        this->until_glance_s = random(1.4, 4.2);
        return;
    }
    // Runners look where they are going.
    const double wide = 1.0 - 0.6 * effort;
    this->glance = {wide * (random(-13.0, 13.0) + random(-13.0, 13.0)), wide * (random(-5.0, 6.0) + random(-2.0, 4.0))};
    this->until_glance_s = camera_seen ? random(0.35, 1.3) : random(0.5, 2.8);
}

void MapGlobeCharacterFace::move(std::vector<QMatrix4x4> &skin, int slot, const QMatrix4x4 &motion) const
{
    if (slot < 0)
        return;
    const QVector3D at = this->places[std::size_t(slot)];
    QMatrix4x4 there, back;
    there.translate(at);
    back.translate(-at);
    skin[std::size_t(slot)] = skin[std::size_t(slot)] * there * motion * back;
}

void MapGlobeCharacterFace::advance(double seconds, std::vector<QMatrix4x4> &skin,
                                    const std::optional<QVector3D> &camera, double effort, double breath)
{
    if (!this->bound || skin.size() != this->places.size() || !std::isfinite(seconds) || seconds < 0.0)
        return;
    seconds = std::min(seconds, 0.25);
    effort = std::clamp(effort, 0.0, 1.0);
    this->clock_s = std::fmod(this->clock_s + seconds, 3600.0);

    // The camera as seen from the head as the pose holds it.
    const QMatrix4x4 pose = skin[std::size_t(this->head)];
    const QVector3D between = 0.5f * (this->places[std::size_t(this->sides[0].eye)] + this->places[std::size_t(this->sides[1].eye)]);
    Angles to_camera{};
    double distance = 100.0;
    bool camera_seen = false;
    if (camera)
    {
        const QVector3D from = pose.inverted().map(*camera) - between;
        distance = double(from.length());
        to_camera = {std::atan2(double(from.x()), double(from.z())) * Degrees,
                     -std::atan2(double(from.y()), std::hypot(double(from.x()), double(from.z()))) * Degrees};
        camera_seen = distance > 0.15 && distance < FarthestLookM && std::abs(to_camera[0]) < WidestLookDeg && std::abs(to_camera[1]) < 40.0;
    }

    this->until_glance_s -= seconds;
    if (this->until_glance_s <= 0.0 || (this->at_camera && !camera_seen))
    {
        const Angles before = this->gaze;
        chooseGaze(camera_seen, effort);
        const Angles next = this->at_camera ? to_camera : this->glance;
        // Big movements of the eyes often come with a blink.
        if (std::hypot(next[0] - before[0], next[1] - before[1]) > 14.0 && random(0.0, 1.0) < 0.55)
            startBlink();
    }
    advanceBlink(seconds);

    Angles wanted = this->glance;
    if (this->at_camera)
        wanted = {to_camera[0] + this->glance[0], to_camera[1] + this->glance[1]};
    // The eyes jump, the head comes after them, the eyes go back by as much.
    const double follow = this->at_camera ? 0.55 : 0.35;
    const double held = 1.0 - 0.7 * effort;
    const Angles head_wanted{std::clamp(follow * held * wanted[0], -HeadYawDeg, HeadYawDeg),
                             std::clamp(follow * held * wanted[1], -HeadPitchDeg, HeadPitchDeg)};
    for (std::size_t k = 0; k < 2; ++k)
    {
        this->head_turn[k] += (head_wanted[k] - this->head_turn[k]) * settle(seconds, 0.28);
        this->gaze[k] += (wanted[k] - this->gaze[k]) * settle(seconds, 0.022);
    }
    const double tremble_yaw = 0.12 * std::sin(9.1 * this->clock_s) + 0.10 * std::sin(5.3 * this->clock_s);
    const Angles eyes{std::clamp(this->gaze[0] - this->head_turn[0] + tremble_yaw, -EyeYawDeg, EyeYawDeg),
                      std::clamp(this->gaze[1] - this->head_turn[1], -EyeUpDeg, EyeDownDeg)};

    const bool friendly = this->at_camera && distance < 7.0 && effort < 0.3;
    this->smile += ((friendly ? 0.85 : 0.10) - this->smile) * settle(seconds, 0.7);
    const double brow_wanted = 0.6 * std::sin(0.37 * this->clock_s) + 0.4 * std::sin(0.91 * this->clock_s) + 0.10 * std::max(0.0, -eyes[1])
        + (friendly ? 0.5 : 0.0) - 0.6 * effort;
    this->brow += (brow_wanted - this->brow) * settle(seconds, 0.25);
    // He breathes through the mouth when it gets heavy, and gasps the air in.
    const double jaw_deg = effort * (2.2 + 4.6 * std::clamp(std::isfinite(breath) ? breath : 0.0, 0.0, 1.0))
        + 0.12 * (1.0 + std::sin(2.0 * std::numbers::pi * 0.24 * this->clock_s));

    // First the head with all it carries, then the parts of the face in it.
    const QVector3D neck = this->places[std::size_t(this->head)];
    QMatrix4x4 there, back;
    there.translate(neck);
    back.translate(-neck);
    const QMatrix4x4 nod = pose * there * turned(this->head_turn[0], this->head_turn[1]) * back * pose.inverted();
    for (int slot : this->head_slots)
        skin[std::size_t(slot)] = nod * skin[std::size_t(slot)];
    move(skin, this->jaw, turned(0.0, jaw_deg));
    for (std::size_t s = 0; s < 2; ++s)
    {
        const Side &side = this->sides[s];
        const double outwards = s == 0 ? -1.0 : 1.0;
        // Both on the same point, not parallel, when it is near.
        const double apart = std::abs(double(this->places[std::size_t(side.eye)].x()));
        const double squint = this->at_camera ? std::atan(apart / std::max(0.35, distance)) * Degrees : 0.4;
        move(skin, side.eye, turned(eyes[0] - outwards * squint, eyes[1]));
        // The lids go along with the eye when it looks up or down.
        const double cheerful = 0.05 * this->smile;
        const double top = std::max(this->shut, cheerful) * 40.0 + (1.0 - this->shut) * 0.55 * eyes[1];
        move(skin, side.lid_top, shifted(0, 0, 0.5 * this->shut) * turned(0.0, top));
        move(skin, side.lid_fold, shifted(0, 0, 0.3 * this->shut) * turned(0.0, 0.5 * top));
        move(skin, side.lid_bottom, turned(0.0, -10.0 * std::max(this->shut, 3.0 * cheerful) + (1.0 - this->shut) * 0.25 * eyes[1]));
        move(skin, side.brow_inner, shifted(0, 0.9 * this->brow, 0));
        move(skin, side.brow_outer, shifted(0, 1.1 * this->brow, 0));
        move(skin, side.mouth_corner, shifted(1.2 * this->smile * outwards, 1.9 * this->smile, -0.8 * this->smile));
    }
}
