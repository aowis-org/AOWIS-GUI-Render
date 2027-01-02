#include "map/render/map_globe_character.h"
#include "map/render/map_globe_character_breath.h"
#include "map/render/map_globe_character_limbs.h"
#include "map/render/map_globe_walking_motion.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <numbers>
#include <utility>

namespace
{
struct JointPose
{
    QVector3D translation;
    QQuaternion rotation;
    QVector3D scale{1,1,1};
};
using Pose = std::vector<JointPose>;

const MapGlobeVehicleClip *findClip(const MapGlobeVehicleAsset &asset, const QString &name)
{
    for (const MapGlobeVehicleClip &clip : asset.clips)
        if (clip.name == name)
            return &clip;
    return nullptr;
}

QQuaternion quaternion(const QVector4D &v)
{
    return QQuaternion(v.w(), v.x(), v.y(), v.z());
}

// Share 0 is a, 1 is b, the short way round.
QQuaternion mix(const QQuaternion &a, const QQuaternion &b, float share)
{
    const float same = QQuaternion::dotProduct(a, b), sign = same < 0.0f ? -1.0f : 1.0f;
    // A long way round would be fast in the middle.
    if (std::abs(same) < 0.8f)
        return QQuaternion::slerp(a, b * sign, share).normalized();
    return (a * (1.0f - share) + b * (share * sign)).normalized();
}

Pose sampleClipAt(const MapGlobeVehicleAsset &asset, const MapGlobeVehicleClip &clip, float time)
{
    Pose pose(std::size_t(asset.nodes.size()));
    for (std::size_t i = 0; i < pose.size(); ++i)
    {
        const MapGlobeVehicleNode &node = asset.nodes.at(qsizetype(i));
        pose[i] = {node.translation, node.rotation, node.scale};
    }
    for (const MapGlobeVehicleClipChannel &channel : clip.channels)
    {
        const std::size_t after = std::size_t(std::upper_bound(channel.times.begin(), channel.times.end(), time)
                                              - channel.times.begin());
        const std::size_t to = std::min(after, channel.times.size() - 1);
        const std::size_t from = after == 0 ? 0 : after - 1;
        const float span = channel.times[to] - channel.times[from];
        const float share = channel.step || span <= 0.0f ? 0.0f : (time - channel.times[from]) / span;
        JointPose &joint = pose[std::size_t(channel.node)];
        const QVector4D &a = channel.values[from];
        const QVector4D &b = channel.values[to];
        if (channel.path == MapGlobeVehicleClipChannel::Path::Rotation)
            joint.rotation = mix(quaternion(a), quaternion(b), share);
        else if (channel.path == MapGlobeVehicleClipChannel::Path::Translation)
            joint.translation = (a + (b - a) * share).toVector3D();
        else
            joint.scale = (a + (b - a) * share).toVector3D();
    }
    return pose;
}

Pose sampleClip(const MapGlobeVehicleAsset &asset, const MapGlobeVehicleClip &clip, double phase)
{
    return sampleClipAt(asset, clip, float(phase - std::floor(phase)) * clip.duration);
}

// Progress as in MapGlobeCharacterAnimator::jumpProgress().
Pose sampleJump(const MapGlobeVehicleAsset &asset, const MapGlobeVehicleClip &clip, double progress)
{
    const double within = std::clamp(progress, -1.0, 2.0);
    const double time = within < 0.0 ? (1.0 + within) * double(clip.takeoff)
        : within < 1.0 ? std::lerp(double(clip.takeoff), double(clip.landing), within)
                       : std::lerp(double(clip.landing), double(clip.duration), within - 1.0);
    return sampleClipAt(asset, clip, float(time));
}

double smooth(double from, double to, double value)
{
    const double share = std::clamp((value - from) / (to - from), 0.0, 1.0);
    return share * share * (3.0 - 2.0 * share);
}

void blend(Pose &pose, const Pose &other, double share)
{
    const float s = float(std::clamp(share, 0.0, 1.0));
    for (std::size_t i = 0; i < pose.size(); ++i)
    {
        pose[i].translation += (other[i].translation - pose[i].translation) * s;
        pose[i].rotation = mix(pose[i].rotation, other[i].rotation, s);
        pose[i].scale += (other[i].scale - pose[i].scale) * s;
    }
}

// Upwards at the start of a jump, as in physics.
constexpr double TakeoffMps = 4.5;
constexpr double GravityMps2 = 9.81;
// Until he stands again after landing, and until he runs on [s].
constexpr double RecoverS = 0.60;
constexpr double RunOnS = 0.25;

// Steps are shorter by this share while crouching.
constexpr double CrouchedStep = 0.35;

int findJoint(const MapGlobeVehicleAsset &asset, const char *name)
{
    for (int node : asset.skin.nodes)
        if (asset.nodes.at(node).name == QLatin1String(name))
            return node;
    return -1;
}

// Hips down, back bent forwards, eyes level, arms hanging; the feet stay on
// their tracks, a little closer together, and the knees bend.
void crouch(const MapGlobeVehicleAsset &asset, std::vector<QMatrix4x4> &world, float share)
{
    using namespace MapGlobeCharacterLimbs;
    struct Leg { int thigh, calf, foot; };
    const std::array<Leg, 2> legs{{{findJoint(asset, "thigh_L"), findJoint(asset, "calf_L"), findJoint(asset, "foot_L")},
                                   {findJoint(asset, "thigh_R"), findJoint(asset, "calf_R"), findJoint(asset, "foot_R")}}};
    // Turn of each of these against the one below it, forwards positive.
    struct Bent { int node; float degrees; };
    const std::array<Bent, 8> upper{{{findJoint(asset, "pelvis"), 6.0f}, {findJoint(asset, "spine"), 8.0f},
        {findJoint(asset, "spine1"), 9.0f}, {findJoint(asset, "spine2"), 9.0f}, {findJoint(asset, "neck"), -14.0f},
        {findJoint(asset, "head"), -14.0f}, {findJoint(asset, "upper_arm_L"), -44.0f}, {findJoint(asset, "upper_arm_R"), -44.0f}}};
    const std::array<int, 2> collar{findJoint(asset, "clavicle_L"), findJoint(asset, "clavicle_R")};
    if (std::any_of(upper.begin(), upper.end(), [](const Bent &bent) { return bent.node < 0; })
        || std::any_of(legs.begin(), legs.end(), [](const Leg &leg) { return leg.thigh < 0 || leg.calf < 0 || leg.foot < 0; })
        || collar[0] < 0 || collar[1] < 0)
        return;
    const std::vector<QMatrix4x4> upright = world;
    const std::function<QVector3D(int)> at = [&](int node) { return upright[std::size_t(node)].map(QVector3D()); };
    const std::function<QMatrix4x4(const QQuaternion &, const QVector3D &, const QVector3D &)> turning =
        [](const QQuaternion &turn, const QVector3D &from, const QVector3D &to) {
        QMatrix4x4 m;
        m.translate(to);
        m.rotate(turn);
        m.translate(-from);
        return m;
    };
    // How each joint's upright pose moves; what is not bent goes along with the
    // one below it, the collar bones with the chest although they hang on the neck.
    std::vector<QMatrix4x4> moved(world.size());
    const float leg_length = (at(legs[0].thigh) - at(legs[0].calf)).length() + (at(legs[0].calf) - at(legs[0].foot)).length();
    QMatrix4x4 down;
    down.translate(0.0f, -0.40f * leg_length * share, -0.07f * share);
    std::array<Leg, 2>::const_iterator leg;
    for (int i = 0; i < int(world.size()); ++i)
    {
        int below = asset.nodes.at(i).parent;
        if (i == collar[0] || i == collar[1])
            below = upper[3].node;
        const QMatrix4x4 base = i == upper[0].node ? down : below >= 0 ? moved[std::size_t(below)] : QMatrix4x4();
        moved[std::size_t(i)] = base;
        for (const Bent &bent : upper)
            if (bent.node == i)
            {
                const QVector3D joint = base.map(at(i));
                moved[std::size_t(i)] = turning(QQuaternion::fromAxisAndAngle(1, 0, 0, bent.degrees * share), joint, joint) * base;
            }
        leg = std::find_if(legs.begin(), legs.end(), [i](const Leg &one) { return one.thigh == i; });
        if (leg != legs.end())
        {
            const QVector3D hip = at(leg->thigh), knee = at(leg->calf), ankle = at(leg->foot);
            const QVector3D new_hip = moved[std::size_t(upper[0].node)].map(hip);
            // Short steps, feet kept low.
            const float standing = asset.nodes.at(leg->foot).transform.map(QVector3D()).y();
            QVector3D new_ankle(ankle.x(), ankle.y() - 0.55f * share * std::max(0.0f, ankle.y() - standing),
                                ankle.z() * float(1.0 - CrouchedStep * double(share)));
            const QVector3D outwards(leg == legs.begin() ? -0.30f : 0.30f, 0.0f, 1.0f);
            const QVector3D new_knee = bend(new_hip, new_ankle, (knee - hip).length(), (ankle - knee).length(), outwards);
            moved[std::size_t(i)] = turning(aligning(knee - hip, {0, 0, 1}, new_knee - new_hip, outwards), hip, new_hip);
            const std::size_t calf = std::size_t(leg->calf), foot = std::size_t(leg->foot);
            world[calf] = turning(aligning(ankle - knee, {0, 0, 1}, new_ankle - new_knee, outwards), knee, new_knee);
            world[foot] = turning(QQuaternion(), ankle, new_ankle);
        }
        // Set above together with the thigh.
        for (const Leg &one : legs)
            if (i == one.calf || i == one.foot)
                moved[std::size_t(i)] = world[std::size_t(i)];
    }
    for (std::size_t i = 0; i < world.size(); ++i)
        world[i] = moved[i] * upright[i];
}

// Between two poses hands, knees and feet may get below the ground: lifts all.
void keepAboveGround(const MapGlobeVehicleAsset &asset, std::vector<QMatrix4x4> &world)
{
    struct Part { const char *name; float height; };
    constexpr std::array<Part, 10> parts{{{"toe_L", 0.0f}, {"toe_R", 0.0f}, {"foot_L", 0.05f}, {"foot_R", 0.05f}, {"calf_L", 0.045f},
        {"calf_R", 0.045f}, {"hand_L", 0.035f}, {"hand_R", 0.035f}, {"forearm_L", 0.03f}, {"forearm_R", 0.03f}}};
    float missing = 0.0f;
    for (const Part &part : parts)
    {
        const int node = findJoint(asset, part.name);
        if (node >= 0)
            missing = std::max(missing, part.height - world[std::size_t(node)].map(QVector3D()).y());
    }
    if (missing <= 0.0f)
        return;
    QMatrix4x4 up;
    up.translate(0.0f, missing, 0.0f);
    for (QMatrix4x4 &m : world)
        m = up * m;
}

// Somebody who keeps still on the ground looks around.
void lookAround(const MapGlobeVehicleAsset &asset, std::vector<QMatrix4x4> &world, double clock_s, float share)
{
    const int head = findJoint(asset, "head");
    if (head < 0)
        return;
    const QVector3D at = world[std::size_t(head)].map(QVector3D());
    QMatrix4x4 turn;
    turn.translate(at);
    turn.rotate(share * float(14.0 * std::sin(0.55 * clock_s) + 7.0 * std::sin(1.27 * clock_s)), 0, 1, 0);
    turn.rotate(share * float(3.0 * std::sin(0.8 * clock_s)), 1, 0, 0);
    turn.translate(-at);
    for (std::size_t i = std::size_t(head); i < world.size(); ++i)
    {
        int node = int(i);
        while (node >= 0 && node != head)
            node = asset.nodes.at(node).parent;
        if (node == head)
            world[i] = turn * world[i];
    }
}
}

void MapGlobeCharacterAnimator::face(double heading, double seconds)
{
    if (!std::isfinite(heading) || !std::isfinite(seconds) || seconds <= 0.0 || speedMps() > 0.25 || this->current_posture.low() > 0.5)
        return;
    const double off = std::abs(std::remainder(heading - this->heading_deg, 360.0));
    this->facing = off > (this->facing ? 1.5 : 18.0);
    if (this->facing)
        turn(heading, 115.0, 320.0, seconds);
}

void MapGlobeCharacterAnimator::hold(double heading)
{
    if (!std::isfinite(heading))
        return;
    this->heading_deg = std::remainder(heading, 360.0);
    this->turn_dps = this->east_mps = this->north_mps = 0.0;
    this->facing = false;
    this->held = true;
}

void MapGlobeCharacterAnimator::turn(double wanted_deg, double most_dps, double dps2, double seconds)
{
    double off = std::remainder(wanted_deg - this->heading_deg, 360.0);
    // Right behind: on in the direction already begun.
    if (std::abs(off) > 150.0 && std::abs(this->turn_dps) > 10.0 && off * this->turn_dps < 0.0)
        off += off < 0.0 ? 360.0 : -360.0;
    const double rate = std::copysign(std::min({most_dps, std::sqrt(1.4 * dps2 * std::abs(off)), 9.0 * std::abs(off)}), off);
    this->turn_dps += std::clamp(rate - this->turn_dps, -dps2 * seconds, dps2 * seconds);
    double by = this->turn_dps * seconds;
    if (by * off > 0.0 && std::abs(by) > std::abs(off))
        by = off;
    this->heading_deg = std::remainder(this->heading_deg + by, 360.0);
    this->turned = true;
}

void MapGlobeCharacterAnimator::useStridesOf(const MapGlobeVehicleAsset &asset)
{
    const MapGlobeVehicleClip *const walk = findClip(asset, QStringLiteral("walk"));
    const MapGlobeVehicleClip *const run = findClip(asset, QStringLiteral("run"));
    this->walk_stride_m = walk && walk->stride > 0.1f ? double(walk->stride) : WalkStrideM;
    this->run_stride_m = run && run->stride > 0.1f ? double(run->stride) : RunStrideM;
    const MapGlobeVehicleClip *const crawl = findClip(asset, QStringLiteral("crawl"));
    const MapGlobeVehicleClip *const prone = findClip(asset, QStringLiteral("prone"));
    this->crawl_stride_m = crawl && crawl->stride > 0.1f ? double(crawl->stride) : CrawlStrideM;
    this->prone_stride_m = prone && prone->stride > 0.1f ? double(prone->stride) : ProneStrideM;
    const MapGlobeVehicleClip *const jump_clip = findClip(asset, QStringLiteral("jump"));
    this->jumps = jump_clip && jump_clip->takeoff > 0.0f;
    std::vector<double> durations;
    for (const MapGlobeVehicleClip &clip : asset.clips)
        durations.push_back(double(clip.duration));
    this->idling.use(asset.config, std::move(durations));
    this->player_idles_after_s = asset.config.player_after_s;
}

void MapGlobeCharacterAnimator::reset(double heading)
{
    const std::array<double, 4> strides{this->walk_stride_m, this->run_stride_m, this->crawl_stride_m, this->prone_stride_m};
    MapGlobeCharacterAnimator before;
    std::swap(before, *this);
    this->jumps = before.jumps;
    this->steered = before.steered;
    this->player_idles_after_s = before.player_idles_after_s;
    this->idling = std::move(before.idling);
    this->idling.begin(1);
    this->walk_stride_m = strides[0];
    this->run_stride_m = strides[1];
    this->crawl_stride_m = strides[2];
    this->prone_stride_m = strides[3];
    this->heading_deg = std::isfinite(heading) ? std::remainder(heading, 360.0) : 0.0;
}

double MapGlobeCharacterAnimator::speedMps() const
{
    return std::hypot(this->east_mps, this->north_mps);
}

double MapGlobeCharacterAnimator::steppingMps() const
{
    return speedMps() > 0.25 ? 0.0 : 0.45 * std::min(1.0, std::abs(this->turn_dps) / 100.0);
}

double MapGlobeCharacterAnimator::runShare() const
{
    using namespace MapGlobeWalkingMotion;
    return std::clamp((speedMps() - WalkSpeedMps) / (RunSpeedMps - WalkSpeedMps), 0.0, 1.0);
}

void MapGlobeCharacterAnimator::beginJump(Jump::Stage stage, double progress)
{
    if (this->jump.share > this->jump_before.share)
        this->jump_before = this->jump;
    this->jump = {};
    this->jump.stage = stage;
    this->jump.progress = progress;
}

void MapGlobeCharacterAnimator::advanceJump(double seconds, bool airborne, double up_mps)
{
    using Stage = Jump::Stage;
    constexpr double SettleS = 0.03;
    const double rose = this->rise_mps;
    this->rise_mps += (std::clamp(up_mps, -60.0, 12.0) - this->rise_mps) * (1.0 - std::exp(-seconds / SettleS));
    Jump &now = this->jump;
    const double speed = speedMps();
    const bool grounded = now.stage != Stage::Flying;
    if (grounded && airborne && up_mps > 3.2)
    {
        // Prepared or not, he pushes himself off in the first moment of the flight.
        if (now.stage != Stage::Preparing)
            beginJump(Stage::Flying, -0.35);
        now.stage = Stage::Flying;
        now.behind = now.progress;
        now.leap = this->backwards ? 0.0 : smooth(0.8, 3.2, speed);
        // The right foot is on the ground in the first half of the step.
        now.mirrored = this->step_phase < 0.5;
        this->rise_mps = TakeoffMps;
    }
    else if (grounded && !airborne && this->jump_preparation > 0.0)
    {
        if (now.stage != Stage::Preparing)
            beginJump(Stage::Preparing, -1.0);
    }
    else if (now.stage == Stage::Preparing)
    {
        now.waiting += seconds;
        if (now.waiting > 0.12)
            now.stage = Stage::Ending;
    }
    else if (now.stage == Stage::Flying && !airborne)
    {
        now.stage = Stage::Landing;
        now.behind = now.progress - 1.0;
        now.landed = 0.0;
        // Runs on with the foot he lands on.
        if (now.leap > 0.3)
            this->step_phase = now.mirrored ? 0.5 : 0.0;
    }
    else if (grounded && !airborne && this->air_seconds > 0.0 && rose < -3.0)
        beginJump(Stage::Landing, 1.0);
    now.behind *= std::exp(-seconds / 0.05);
    now.seconds += seconds;
    const double begun = std::max(now.share, smooth(0.0, 0.14, now.seconds));
    if (now.stage == Stage::Preparing)
    {
        const double ready = now.waiting > 0.0 ? 1.0 : this->jump_preparation;
        now.progress = std::lerp(-0.95, -0.25, ready);
        now.share = smooth(0.0, 1.0, ready);
    }
    else if (now.stage == Stage::Flying)
    {
        const double rise = this->rise_mps - GravityMps2 * SettleS;
        // Further down than where he took off he waits for the ground.
        now.progress = std::clamp((TakeoffMps - rise) / (2.0 * TakeoffMps), 0.0, 0.95) + now.behind;
        now.share = begun;
    }
    else if (now.stage == Stage::Landing)
    {
        const double moving = std::clamp(speed / 1.5, 0.0, 1.0);
        now.landed += seconds * std::lerp(1.0 + 1.5 * moving, 1.0, now.leap) / std::lerp(RecoverS, RunOnS, now.leap);
        now.progress = 1.0 + now.landed + now.behind;
        now.share = std::min(begun, 1.0 - smooth(std::lerp(0.35, 0.0, std::max(now.leap, moving)), 1.0, now.landed));
        if (now.landed >= 1.0)
            now.stage = Stage::Ending;
    }
    else
        now.share *= std::exp(-seconds / 0.08);
    if (now.stage == Stage::Ending && now.share < 0.002)
        now = {};
    if (now.share > 0.99)
        this->jump_before = {};
    else
        this->jump_before.share *= std::exp(-seconds / 0.2);
}

void MapGlobeCharacterAnimator::advance(double seconds, double east_m, double north_m, bool airborne, double up_mps)
{
    if (!std::isfinite(seconds) || seconds <= 0.0 || !std::isfinite(east_m) || !std::isfinite(north_m))
        return;
    double east = east_m / seconds;
    double north = north_m / seconds;
    // Moved to another place, not on foot.
    if (std::hypot(east, north) > 20.0)
        east = north = 0.0;
    // Physics advances in fixed steps, so the distance per frame is uneven.
    const double settle = 1.0 - std::exp(-seconds / 0.09);
    this->east_mps += (east - this->east_mps) * settle;
    this->north_mps += (north - this->north_mps) * settle;
    const double speed = speedMps();
    if (!this->turned)
        this->turn_dps = 0.0;
    this->turned = false;
    if (speed > 0.25)
    {
        double wanted = std::atan2(this->east_mps, this->north_mps) * 180.0 / std::numbers::pi;
        this->backwards = false;
        if (this->look_deg)
        {
            double off = std::remainder(wanted - *this->look_deg, 360.0);
            this->backwards = std::abs(off) > 100.0;
            if (this->backwards)
                off = std::remainder(off + 180.0, 360.0);
            wanted = *this->look_deg + std::clamp(off, -40.0, 40.0);
        }
        const double upright = std::lerp(210.0, 330.0, runShare());
        turn(wanted, std::lerp(upright, 90.0, this->current_posture.low()), std::lerp(1100.0, 400.0, this->current_posture.low()), seconds);
    }
    else if (this->look_deg)
    {
        const double off = std::abs(std::remainder(*this->look_deg - this->heading_deg, 360.0));
        this->facing = off > (this->facing ? 4.0 : 38.0);
        if (this->facing)
            turn(*this->look_deg, std::lerp(260.0, 90.0, this->current_posture.low()), 900.0, seconds);
    }
    if (this->look_deg)
    {
        const double off = std::remainder(this->heading_deg - *this->look_deg, 360.0);
        if (std::abs(off) > LookTwistDeg)
            this->heading_deg = std::remainder(*this->look_deg + std::copysign(LookTwistDeg, off), 360.0);
    }
    const double stride = std::lerp(
        std::lerp(this->walk_stride_m, this->run_stride_m, runShare()) * (1.0 - CrouchedStep * this->crouch_share),
        std::lerp(this->crawl_stride_m, this->prone_stride_m, this->current_posture.flatness()), this->current_posture.low());
    if (this->jumps && std::isfinite(up_mps))
        advanceJump(seconds, airborne, up_mps);
    const bool flying = this->jump.stage == Jump::Stage::Flying;
    // Barely any steps in the air.
    this->step_phase += (this->backwards && speed > 0.25 ? -1.0 : 1.0) * std::max(speed, steppingMps()) * seconds / stride
        * (1.0 - 0.8 * std::max(this->air_share, flying ? this->jump.share : 0.0));
    this->step_phase -= std::floor(this->step_phase);
    this->clock_s = std::fmod(this->clock_s + seconds, 3600.0);
    const bool still = !this->held && speed < 0.05 && std::abs(this->turn_dps) < 5.0 && !airborne && !this->look_deg && this->crouch_share < 0.01
        && this->current_posture.low() < 0.01 && this->jump_preparation <= 0.0 && this->jump.stage == Jump::Stage::None
        && this->exertion.onKnees() + this->exertion.onHips() < 0.01;
    this->held = false;
    this->still_s = still ? this->still_s + seconds : 0.0;
    this->idling.advance(seconds, still && (!this->steered || this->idling.playing()
        || (this->player_idles_after_s > 0.0 && this->still_s >= this->player_idles_after_s)));
    // Small bumps lift the feet for a moment without being a jump.
    this->air_seconds = airborne ? this->air_seconds + seconds : 0.0;
    // A jump only turns into a fall where it goes down a long way.
    const double air = flying ? smooth(5.5, 8.5, -this->rise_mps) : this->air_seconds > 0.08 ? 1.0 : 0.0;
    this->air_share += (air - this->air_share) * (1.0 - std::exp(-seconds / 0.07));
}

std::vector<QMatrix4x4> MapGlobeCharacterAnimator::skinMatrices(const MapGlobeVehicleAsset &asset) const
{
    const MapGlobeVehicleClip *const idle = findClip(asset, QStringLiteral("idle"));
    const MapGlobeVehicleClip *const walk = findClip(asset, QStringLiteral("walk"));
    const MapGlobeVehicleClip *const run = findClip(asset, QStringLiteral("run"));
    const MapGlobeVehicleClip *const air = findClip(asset, QStringLiteral("air"));
    if (!idle || !walk || !run || !air || asset.skin.nodes.empty() || !(idle->duration > 0.0f) || !(air->duration > 0.0f))
        return {};
    Pose pose = sampleClip(asset, *idle, this->clock_s / idle->duration);
    for (const MapGlobeIdling::Layer &layer : this->idling.layers())
        if (layer.share > 0.001 && std::size_t(layer.clip) < asset.clips.size())
            blend(pose, sampleClipAt(asset, asset.clips[std::size_t(layer.clip)], float(layer.seconds)), layer.share);
    const double moving = std::clamp(std::max(speedMps(), steppingMps()) / 0.8, 0.0, 1.0);
    if (moving > 0.001)
    {
        Pose gait = sampleClip(asset, *walk, this->step_phase);
        if (runShare() > 0.001)
            blend(gait, sampleClip(asset, *run, this->step_phase), runShare());
        blend(pose, gait, moving);
    }
    const MapGlobeVehicleClip *const jumping = findClip(asset, QStringLiteral("jump"));
    for (const Jump &one : {this->jump_before, this->jump})
    {
        if (one.share <= 0.001 || !jumping || !(jumping->takeoff > 0.0f))
            continue;
        Pose jumped = sampleJump(asset, *jumping, one.progress);
        const MapGlobeVehicleClip *const leap = findClip(asset, one.mirrored ? QStringLiteral("leap_mirrored") : QStringLiteral("leap"));
        if (one.leap > 0.001 && leap && leap->takeoff > 0.0f)
            blend(jumped, sampleJump(asset, *leap, one.progress), one.leap);
        blend(pose, jumped, one.share);
    }
    if (this->air_share > 0.001)
        blend(pose, sampleClip(asset, *air, this->clock_s / air->duration), this->air_share);
    // On the ground the pose stays where it is when the movement stops.
    const MapGlobeVehicleClip *const crawl = findClip(asset, QStringLiteral("crawl"));
    const MapGlobeVehicleClip *const prone = findClip(asset, QStringLiteral("prone"));
    const double down = this->current_posture.low(), flat = this->current_posture.flatness();
    const bool crawling = crawl && prone && down > 0.001;
    if (crawling)
    {
        Pose ground = sampleClip(asset, flat < 0.999 ? *crawl : *prone, this->step_phase);
        if (flat > 0.001 && flat < 0.999)
            blend(ground, sampleClip(asset, *prone, this->step_phase), flat);
        blend(pose, ground, down);
    }

    std::vector<QMatrix4x4> world(pose.size());
    for (std::size_t i = 0; i < pose.size(); ++i)
    {
        QMatrix4x4 local;
        local.translate(pose[i].translation);
        local.rotate(pose[i].rotation);
        local.scale(pose[i].scale);
        const int parent = asset.nodes.at(qsizetype(i)).parent;
        world[i] = parent < 0 ? local : world[std::size_t(parent)] * local;
    }
    const double crouched = crawling ? this->crouch_share * (1.0 - down) : std::max(this->crouch_share, down);
    if (crouched > 0.001)
        crouch(asset, world, float(std::min(1.0, crouched)));
    if (!this->look_deg)
        mapGlobeCatchBreath(asset, world, this->exertion.onKnees() * (1.0 - down), this->exertion.onHips() * (1.0 - down));
    if (crawling)
    {
        if (down < 0.999 || (flat > 0.001 && flat < 0.999))
            keepAboveGround(asset, world);
        if (!this->look_deg)
            lookAround(asset, world, this->clock_s, float(down * (1.0 - moving)));
    }
    if (this->jump.share > 0.001 && this->jump.stage != Jump::Stage::Flying)
        keepAboveGround(asset, world);
    std::vector<QMatrix4x4> result;
    result.reserve(asset.skin.nodes.size());
    for (std::size_t i = 0; i < asset.skin.nodes.size(); ++i)
        result.push_back(world[std::size_t(asset.skin.nodes[i])] * asset.skin.inverseBind[i]);
    return result;
}
