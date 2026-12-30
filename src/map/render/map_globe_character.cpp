#include "map/render/map_globe_character.h"
#include "map/render/map_globe_walking_motion.h"

#include <algorithm>
#include <cmath>
#include <numbers>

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
    const float sign = QQuaternion::dotProduct(a, b) < 0.0f ? -1.0f : 1.0f;
    return (a * (1.0f - share) + b * (share * sign)).normalized();
}

Pose sampleClip(const MapGlobeVehicleAsset &asset, const MapGlobeVehicleClip &clip, double phase)
{
    Pose pose(std::size_t(asset.nodes.size()));
    for (std::size_t i = 0; i < pose.size(); ++i)
    {
        const MapGlobeVehicleNode &node = asset.nodes.at(qsizetype(i));
        pose[i] = {node.translation, node.rotation, node.scale};
    }
    const float time = float(phase - std::floor(phase)) * clip.duration;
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
}

void MapGlobeCharacterAnimator::useStridesOf(const MapGlobeVehicleAsset &asset)
{
    const MapGlobeVehicleClip *const walk = findClip(asset, QStringLiteral("walk"));
    const MapGlobeVehicleClip *const run = findClip(asset, QStringLiteral("run"));
    this->walk_stride_m = walk && walk->stride > 0.1f ? double(walk->stride) : WalkStrideM;
    this->run_stride_m = run && run->stride > 0.1f ? double(run->stride) : RunStrideM;
}

void MapGlobeCharacterAnimator::reset(double heading)
{
    const double walk_stride = this->walk_stride_m;
    const double run_stride = this->run_stride_m;
    *this = {};
    this->walk_stride_m = walk_stride;
    this->run_stride_m = run_stride;
    this->heading_deg = std::isfinite(heading) ? std::remainder(heading, 360.0) : 0.0;
}

double MapGlobeCharacterAnimator::speedMps() const
{
    return std::hypot(this->east_mps, this->north_mps);
}

double MapGlobeCharacterAnimator::runShare() const
{
    using namespace MapGlobeWalkingMotion;
    return std::clamp((speedMps() - WalkSpeedMps) / (RunSpeedMps - WalkSpeedMps), 0.0, 1.0);
}

void MapGlobeCharacterAnimator::advance(double seconds, double east_m, double north_m, bool airborne)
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
    if (speed > 0.25)
    {
        const double wanted = std::atan2(this->east_mps, this->north_mps) * 180.0 / std::numbers::pi;
        this->heading_deg = std::remainder(this->heading_deg + std::remainder(wanted - this->heading_deg, 360.0)
            * (1.0 - std::exp(-10.0 * seconds)), 360.0);
    }
    const double stride = std::lerp(this->walk_stride_m, this->run_stride_m, runShare());
    // Barely any steps in the air.
    this->step_phase += speed * seconds / stride * (1.0 - 0.8 * this->air_share);
    this->step_phase -= std::floor(this->step_phase);
    this->clock_s = std::fmod(this->clock_s + seconds, 3600.0);
    // Small bumps lift the feet for a moment without being a jump.
    this->air_seconds = airborne ? this->air_seconds + seconds : 0.0;
    const double air = this->air_seconds > 0.08 ? 1.0 : 0.0;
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
    const double moving = std::clamp(speedMps() / 0.8, 0.0, 1.0);
    if (moving > 0.001)
    {
        Pose gait = sampleClip(asset, *walk, this->step_phase);
        if (runShare() > 0.001)
            blend(gait, sampleClip(asset, *run, this->step_phase), runShare());
        blend(pose, gait, moving);
    }
    if (this->air_share > 0.001)
        blend(pose, sampleClip(asset, *air, this->clock_s / air->duration), this->air_share);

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
    std::vector<QMatrix4x4> result;
    result.reserve(asset.skin.nodes.size());
    for (std::size_t i = 0; i < asset.skin.nodes.size(); ++i)
        result.push_back(world[std::size_t(asset.skin.nodes[i])] * asset.skin.inverseBind[i]);
    return result;
}
