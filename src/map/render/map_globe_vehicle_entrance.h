#ifndef MAP_GLOBE_VEHICLE_ENTRANCE_H
#define MAP_GLOBE_VEHICLE_ENTRANCE_H

#include "physics/physics_world.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>

// The SHERP asset has four signed local-X hinge angles. Keep the 215-degree
// ladder sweep (not its shorter quaternion equivalent) to unfold outside
// the hatch. Angles below are in glTF coordinates, before ENU conversion.
enum class MapGlobeEntrancePart : std::size_t
{
    Upper, Lower, Ladder, Extension, LeftBody, LeftRod, RightBody, RightRod, Rear, Count
};
inline constexpr std::size_t MapGlobeEntrancePartCount =
    static_cast<std::size_t>(MapGlobeEntrancePart::Count);
inline constexpr std::size_t mapGlobeEntranceIndex(MapGlobeEntrancePart part)
{
    return static_cast<std::size_t>(part);
}

struct MapGlobeEntrancePose
{
    double upper_deg = 0, lower_deg = 0, ladder_deg = 0, extension_deg = 0, rear_deg = 0;
    bool closed() const
    {
        return this->upper_deg == 0 && this->lower_deg == 0 &&
            this->ladder_deg == 0 && this->extension_deg == 0 && this->rear_deg == 0;
    }
};

inline constexpr std::array<double, 5> MapGlobeEntranceTimes{0.0, 0.75, 1.55, 2.45, 3.05};

inline constexpr double MapGlobeRearEntranceSeconds = 1.65;
inline constexpr double MapGlobeRearOpenDegrees = 105.0;
enum class MapGlobeEntranceSide { Front, Rear };

inline MapGlobeEntrancePose mapGlobeRearEntrancePose(double elapsed)
{
    if (!std::isfinite(elapsed)) return {};
    const double t = std::clamp(elapsed/MapGlobeRearEntranceSeconds,0.0,1.0);
    MapGlobeEntrancePose pose;
    pose.rear_deg = MapGlobeRearOpenDegrees*t*t*(3.0-2.0*t);
    return pose;
}

inline MapGlobeEntrancePose mapGlobeEntrancePose(double elapsed)
{
    if (!std::isfinite(elapsed)) return {};
    const auto phase = [elapsed](std::size_t i) {
        const double t = std::clamp((elapsed - MapGlobeEntranceTimes[i]) /
            (MapGlobeEntranceTimes[i+1] - MapGlobeEntranceTimes[i]), 0.0, 1.0);
        // Zero velocity at the ends of each phase.
        return t*t*(3.0-2.0*t);
    };
    return {-88.0*phase(0), 145.0*phase(1), 215.0*phase(2), 180.0*phase(3)};
}

// A reversible, per-vehicle mechanical timeline, using the existing
// renderer's monotonic clock. Reversal keeps the current pose; there is
// no separate timer, keyframe resource, or physics body mutation.
class MapGlobeEntranceMotion
{
public:
    explicit MapGlobeEntranceMotion(MapGlobeEntranceSide side = MapGlobeEntranceSide::Front)
        : side(side) {}
    double duration() const
    {
        return this->side == MapGlobeEntranceSide::Rear ? MapGlobeRearEntranceSeconds : MapGlobeEntranceTimes.back();
    }
    bool targetOpen() const { return this->target_open; }
    bool moving() const
    {
        return this->target_open ? this->elapsed < duration()
                                 : this->elapsed > 0.0;
    }
    MapGlobeEntrancePose pose() const
    {
        return this->side == MapGlobeEntranceSide::Rear
            ? mapGlobeRearEntrancePose(this->elapsed) : mapGlobeEntrancePose(this->elapsed);
    }
    double positionSeconds() const { return this->elapsed; }
    // Scripted boarding owns the timeline. On cancellation the normal
    // preview clock can close from exactly the last published pose.
    void synchronizeBoarding(double elapsedSeconds, double clockSeconds)
    {
        if (!std::isfinite(elapsedSeconds) || !std::isfinite(clockSeconds)) return;
        this->elapsed = std::clamp(elapsedSeconds,0.0,duration());
        this->last_time = clockSeconds;
        this->target_open = false;
        this->playback_rate = 1.0;
    }
    void advanceTo(double seconds)
    {
        if (!std::isfinite(seconds) || seconds < 0.0) return;
        if (this->last_time >= 0.0 && seconds < this->last_time) return;
        if (this->last_time >= 0.0)
        {
            const double dt = (seconds-this->last_time)*this->playback_rate;
            this->elapsed = std::clamp(this->elapsed + (this->target_open ? dt : -dt),
                0.0, duration());
        }
        this->last_time = seconds;
    }
    // Manual preview and reversals default to their original rate.
    // The automatic exit close can retain the faster scripted rate.
    void setOpen(bool open, double seconds, double playbackRate = 1.0)
    {
        if (!std::isfinite(playbackRate) || playbackRate <= 0.0) return;
        advanceTo(seconds);
        this->target_open = open;
        this->playback_rate = playbackRate;
    }
    void reset()
    {
        this->elapsed = 0.0;
        this->last_time = -1.0;
        this->target_open = false;
        this->playback_rate = 1.0;
    }
private:
    MapGlobeEntranceSide side;
    double elapsed = 0.0;
    double last_time = -1.0;
    bool target_open = false;
    double playback_rate = 1.0;
};

// Geometry is baked into ENU coordinates (right, forward, up) during
// GPU upload. Rigid transforms below operate on those REST vertices.
// Swapping glTF Y/Z reverses the signed X rotation; translations and
// composition must therefore also use ENU. All rig parts are
// independent rigid pieces, including the two unscaled strut segments.
using MapGlobeEntrancePivots = std::array<aowis::physics::Vector, MapGlobeEntrancePartCount>;

struct MapGlobeEntranceTransform
{
    double c = 1.0, s = 0.0;
    aowis::physics::Vector translation{};
    bool vertical = false;
    aowis::physics::Vector rotate(aowis::physics::Vector p) const
    {
        if (this->vertical)
            return {this->c*p.x-this->s*p.y,this->s*p.x+this->c*p.y,p.z};
        return {p.x,this->c*p.y-this->s*p.z,this->s*p.y+this->c*p.z};
    }
    aowis::physics::Vector map(aowis::physics::Vector p) const
    {
        const aowis::physics::Vector r = rotate(p);
        return {r.x+this->translation.x,r.y+this->translation.y,r.z+this->translation.z};
    }
};

inline MapGlobeEntranceTransform mapGlobeEntranceDelta(
    aowis::physics::Vector rest, aowis::physics::Vector current, double radians, bool vertical = false)
{
    MapGlobeEntranceTransform result{std::cos(radians),std::sin(radians),{},vertical};
    const aowis::physics::Vector rotated = result.rotate(rest);
    result.translation = {current.x-rotated.x,current.y-rotated.y,current.z-rotated.z};
    return result;
}

inline MapGlobeEntranceTransform mapGlobeEntranceCompose(
    const MapGlobeEntranceTransform &parent, const MapGlobeEntranceTransform &child)
{
    return {parent.c*child.c-parent.s*child.s,parent.s*child.c+parent.c*child.s,
        parent.map(child.translation)};
}

using MapGlobeEntranceTransforms = std::array<MapGlobeEntranceTransform, MapGlobeEntrancePartCount>;

inline MapGlobeEntranceTransforms mapGlobeEntranceTransforms(
    const MapGlobeEntrancePivots &pivots, const MapGlobeEntrancePose &pose)
{
    using Part = MapGlobeEntrancePart;
    using aowis::physics::Vector;
    const auto idx = mapGlobeEntranceIndex;
    MapGlobeEntranceTransforms result{};
    if (pose.closed()) return result;
    const auto hinge = [&](Part part, double degrees) {
        const Vector p = pivots[idx(part)];
        return mapGlobeEntranceDelta(p,p,-degrees*std::numbers::pi/180.0);
    };
    result[idx(Part::Upper)] = hinge(Part::Upper,pose.upper_deg);
    result[idx(Part::Lower)] = hinge(Part::Lower,pose.lower_deg);
    result[idx(Part::Ladder)] = mapGlobeEntranceCompose(result[idx(Part::Lower)],
        hinge(Part::Ladder,pose.ladder_deg));
    result[idx(Part::Extension)] = mapGlobeEntranceCompose(result[idx(Part::Ladder)],
        hinge(Part::Extension,pose.extension_deg));
    // Both endpoints lie in the same local X plane. Orient barrel and
    // piston in that plane by the change in anchor-to-anchor direction.
    // The barrel stays at its fixed mounting ball; the rod follows glass.
    for (Part body : {Part::LeftBody, Part::RightBody})
    {
        const std::size_t i = idx(body), j = i+1;
        const Vector a = pivots[i], b = pivots[j];
        const Vector end = result[idx(Part::Upper)].map(b);
        const double oldY = b.y-a.y, oldZ = b.z-a.z;
        const double newY = end.y-a.y, newZ = end.z-a.z;
        const double angle = std::atan2(oldY*newZ-oldZ*newY,oldY*newY+oldZ*newZ);
        result[i] = mapGlobeEntranceDelta(a,a,angle);
        result[j] = mapGlobeEntranceDelta(b,end,angle);
    }
    const Vector rear = pivots[idx(Part::Rear)];
    // Blender +Z / glTF +Y becomes ENU +Z; swapping forward/up
    // reverses the signed angle. The leaf swings behind the vehicle.
    result[idx(Part::Rear)] = mapGlobeEntranceDelta(rear,rear,
        -pose.rear_deg*std::numbers::pi/180.0,true);
    return result;
}

#endif
