#ifndef MAP_GLOBE_VEHICLE_ENTRANCE_H
#define MAP_GLOBE_VEHICLE_ENTRANCE_H

#include "physics/physics_world.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <numbers>

// The SHERP asset has four signed local-X hinge angles. Keep the 215-degree
// ladder sweep (not its shorter quaternion equivalent) to unfold outside
// the hatch. Angles below are in glTF coordinates, before ENU conversion.
enum class MapGlobeEntrancePart : std::size_t
{
    Upper, Lower, Ladder, Extension, LeftBody, LeftRod, RightBody, RightRod,
    RearUpper, RearLower, RearLadder, RearExtension,
    RearLeftBody, RearLeftRod, RearRightBody, RearRightRod,
    RearLeftCableFixed, RearLeftCableMoving, RearRightCableFixed, RearRightCableMoving, Count
};
inline constexpr std::size_t MapGlobeEntrancePartCount =
    static_cast<std::size_t>(MapGlobeEntrancePart::Count);
inline constexpr std::size_t mapGlobeEntranceIndex(MapGlobeEntrancePart part)
{
    return static_cast<std::size_t>(part);
}

struct MapGlobeEntrancePose
{
    double upper_deg = 0, lower_deg = 0, ladder_deg = 0, extension_deg = 0;
    double rear_upper_deg = 0, rear_lower_deg = 0, rear_ladder_deg = 0, rear_extension_deg = 0;
    bool closed() const
    {
        return this->upper_deg == 0 && this->lower_deg == 0 &&
            this->ladder_deg == 0 && this->extension_deg == 0 && rearClosed();
    }
    bool rearClosed() const
    {
        return this->rear_upper_deg == 0 && this->rear_lower_deg == 0 &&
            this->rear_ladder_deg == 0 && this->rear_extension_deg == 0;
    }
};

inline constexpr std::array<double, 5> MapGlobeEntranceTimes{0.0, 0.75, 1.55, 2.45, 3.05};

inline constexpr std::array<double,5> MapGlobeRearEntranceTimes{0.0,.65,1.45,2.10,2.65};
inline constexpr double MapGlobeRearEntranceSeconds = MapGlobeRearEntranceTimes.back();
inline constexpr double MapGlobeRearUpperDegrees = 88.0;
inline constexpr double MapGlobeRearLowerDegrees = -90.0;
inline constexpr double MapGlobeRearLadderDegrees = 100.0;
inline constexpr double MapGlobeRearExtensionDegrees = -180.0;
enum class MapGlobeEntranceSide { Front, Rear };

inline MapGlobeEntrancePose mapGlobeRearEntrancePose(double elapsed)
{
    if (!std::isfinite(elapsed)) return {};
    const std::function<double(std::size_t)> phase = [elapsed](std::size_t i) {
        const double t = std::clamp((elapsed-MapGlobeRearEntranceTimes[i])/
            (MapGlobeRearEntranceTimes[i+1]-MapGlobeRearEntranceTimes[i]),0.0,1.0);
        return t*t*(3.0-2.0*t);
    };
    MapGlobeEntrancePose pose;
    pose.rear_upper_deg = MapGlobeRearUpperDegrees*phase(0);
    pose.rear_lower_deg = MapGlobeRearLowerDegrees*phase(1);
    pose.rear_ladder_deg = MapGlobeRearLadderDegrees*phase(2);
    pose.rear_extension_deg = MapGlobeRearExtensionDegrees*phase(3);
    return pose;
}

inline MapGlobeEntrancePose mapGlobeEntrancePose(double elapsed)
{
    if (!std::isfinite(elapsed)) return {};
    const std::function<double(std::size_t)> phase = [elapsed](std::size_t i) {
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
    aowis::physics::Vector rotate(aowis::physics::Vector p) const
    {
        return {p.x,this->c*p.y-this->s*p.z,this->s*p.y+this->c*p.z};
    }
    aowis::physics::Vector map(aowis::physics::Vector p) const
    {
        const aowis::physics::Vector r = rotate(p);
        return {r.x+this->translation.x,r.y+this->translation.y,r.z+this->translation.z};
    }
};

inline MapGlobeEntranceTransform mapGlobeEntranceDelta(
    aowis::physics::Vector rest, aowis::physics::Vector current, double radians)
{
    MapGlobeEntranceTransform result{std::cos(radians),std::sin(radians),{}};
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

// Supports lie in the hinge's Y/Z plane. Return the change of
// direction between the rest and moving anchor-to-joint vectors.
inline double mapGlobeEntranceLinkAngle(aowis::physics::Vector a,aowis::physics::Vector b,
    aowis::physics::Vector currentA,aowis::physics::Vector currentB)
{
    const double oldY=b.y-a.y,oldZ=b.z-a.z;
    const double newY=currentB.y-currentA.y,newZ=currentB.z-currentA.z;
    return std::atan2(oldY*newZ-oldZ*newY,oldY*newY+oldZ*newZ);
}

// Two equal fixed-length cable segments. The folded midpoint hangs
// below the anchors when closed and approaches a straight line open.
inline aowis::physics::Vector mapGlobeRearCableMidpoint(aowis::physics::Vector a,
    aowis::physics::Vector b,double total)
{
    const double dy=b.y-a.y,dz=b.z-a.z;
    const double d=std::hypot(dy,dz);
    if (d<1e-9) return {a.x,a.y,a.z-total*.5};
    const double sag=std::sqrt(std::max(0.0,total*total*.25-d*d*.25));
    return {a.x,(a.y+b.y)*.5-dz/d*sag,(a.z+b.z)*.5+dy/d*sag};
}

using MapGlobeEntranceTransforms = std::array<MapGlobeEntranceTransform, MapGlobeEntrancePartCount>;

inline MapGlobeEntranceTransforms mapGlobeEntranceTransforms(
    const MapGlobeEntrancePivots &pivots, const MapGlobeEntrancePose &pose)
{
    using Part = MapGlobeEntrancePart;
    using aowis::physics::Vector;
    std::size_t (*const idx)(MapGlobeEntrancePart) = mapGlobeEntranceIndex;
    MapGlobeEntranceTransforms result{};
    if (pose.closed()) return result;
    const std::function<MapGlobeEntranceTransform(Part, double)> hinge = [&](Part part, double degrees) {
        const Vector p = pivots[idx(part)];
        return mapGlobeEntranceDelta(p,p,-degrees*std::numbers::pi/180.0);
    };
    result[idx(Part::Upper)] = hinge(Part::Upper,pose.upper_deg);
    result[idx(Part::Lower)] = hinge(Part::Lower,pose.lower_deg);
    result[idx(Part::Ladder)] = mapGlobeEntranceCompose(result[idx(Part::Lower)],
        hinge(Part::Ladder,pose.ladder_deg));
    result[idx(Part::Extension)] = mapGlobeEntranceCompose(result[idx(Part::Ladder)],
        hinge(Part::Extension,pose.extension_deg));
    // Telescoping stays retain both ball-stud attachments for either
    // window. The piston follows the moving anchor, the barrel the body.
    const std::function<void(Part, Part)> stay = [&](Part body,Part window) {
        const std::size_t i=idx(body),j=i+1;
        const Vector a=pivots[i],b=pivots[j],end=result[idx(window)].map(b);
        const double angle=mapGlobeEntranceLinkAngle(a,b,a,end);
        result[i]=mapGlobeEntranceDelta(a,a,angle);
        result[j]=mapGlobeEntranceDelta(b,end,angle);
    };
    stay(Part::LeftBody,Part::Upper);
    stay(Part::RightBody,Part::Upper);

    if (!pose.rearClosed())
    {
        result[idx(Part::RearUpper)] = hinge(Part::RearUpper,pose.rear_upper_deg);
        result[idx(Part::RearLower)] = hinge(Part::RearLower,pose.rear_lower_deg);
        result[idx(Part::RearLadder)] = mapGlobeEntranceCompose(result[idx(Part::RearLower)],
            hinge(Part::RearLadder,pose.rear_ladder_deg));
        result[idx(Part::RearExtension)] = mapGlobeEntranceCompose(result[idx(Part::RearLadder)],
            hinge(Part::RearExtension,pose.rear_extension_deg));
        stay(Part::RearLeftBody,Part::RearUpper);
        stay(Part::RearRightBody,Part::RearUpper);

        const MapGlobeEntranceTransform fullGate=hinge(Part::RearLower,MapGlobeRearLowerDegrees);
        for (Part cable : {Part::RearLeftCableFixed,Part::RearRightCableFixed})
        {
            const std::size_t i=idx(cable),j=i+1;
            const Vector a=pivots[i],b=pivots[j];
            const Vector full=fullGate.map(b),end=result[idx(Part::RearLower)].map(b);
            const double total=std::hypot(full.y-a.y,full.z-a.z)+.004;
            const Vector restMid=mapGlobeRearCableMidpoint(a,b,total);
            const Vector mid=mapGlobeRearCableMidpoint(a,end,total);
            result[i]=mapGlobeEntranceDelta(a,a,mapGlobeEntranceLinkAngle(a,restMid,a,mid));
            result[j]=mapGlobeEntranceDelta(b,end,mapGlobeEntranceLinkAngle(b,restMid,end,mid));
        }
    }
    return result;
}

#endif
