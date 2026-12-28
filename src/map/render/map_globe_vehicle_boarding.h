#ifndef MAP_GLOBE_VEHICLE_BOARDING_H
#define MAP_GLOBE_VEHICLE_BOARDING_H

#include "map/render/map_globe_vehicle_collision.h"

#include <array>
#include <cmath>

namespace MapGlobeBoarding
{
using aowis::physics::BodyState;
using aowis::physics::Vector;

inline double dot(Vector a, Vector b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
inline Vector subtract(Vector a, Vector b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
inline double length(Vector v) { return std::hypot(v.x,v.y,v.z); }
inline bool finite(Vector v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

// These coordinates are the actual asset's glTF space: X right, Y up,
// Z front. Physics axes have the opposite Z sign and the bounds centre
// is not the model origin.
inline Vector toModel(const BodyState &body,const MapGlobeVehicleBounds &bounds,Vector point)
{
    const Vector d = subtract(point,mapGlobeVehicleModelOrigin(body,bounds));
    return {dot(d,body.axisX),dot(d,body.axisY),-dot(d,body.axisZ)};
}
inline Vector directionFromModel(const BodyState &body,Vector d)
{
    return {d.x*body.axisX.x+d.y*body.axisY.x-d.z*body.axisZ.x,
            d.x*body.axisX.y+d.y*body.axisY.y-d.z*body.axisZ.y,
            d.x*body.axisX.z+d.y*body.axisY.z-d.z*body.axisZ.z};
}
inline Vector fromModel(const BodyState &body,const MapGlobeVehicleBounds &bounds,Vector p)
{
    const Vector origin = mapGlobeVehicleModelOrigin(body,bounds);
    const Vector offset = directionFromModel(body,p);
    return {origin.x+offset.x,origin.y+offset.y,origin.z+offset.z};
}

inline bool frontApproach(Vector feet,const MapGlobeVehicleBounds &bounds)
{
    if (!finite(feet)) return false;
    // The front plane and a narrow front sector, not a compass heading
    // or the direction the player happens to look. Side and rear access
    // retain instant boarding. A player on top of a tire isn't in the sector.
    const double forward = feet.z-bounds.maximum.z;
    const double halfWidth = (bounds.maximum.x-bounds.minimum.x)*.5;
    return forward >= -.025 && forward <= 2.05
        && std::abs(feet.x-.05) <= std::min(halfWidth,.75+.35*std::max(0.0,forward))
        && feet.y >= bounds.minimum.y-.45 && feet.y <= bounds.minimum.y+.45;
}

// The animated approach requires a more stable vehicle than the existing
// instant access threshold; a tilted/rolling vehicle is never a moving target.
inline bool stable(const BodyState &body)
{
    return finite(body.center) && finite(body.axisY) && body.axisY.y >= .94
        && length(body.linearVelocity) <= .25 && length(body.angularVelocity) <= .25;
}
inline bool stayedNear(const BodyState &first,const BodyState &body)
{
    return length(subtract(first.center,body.center)) <= .40
        && dot(first.axisY,body.axisY) >= .985 && dot(first.axisZ,body.axisZ) >= .985;
}

struct Camera
{
    Vector eye;
    double yaw = 0.0;   // degrees, model forward +Z
    double pitch = 0.0;
};
inline Vector direction(Camera camera)
{
    const double y = camera.yaw*std::numbers::pi/180.0;
    const double p = camera.pitch*std::numbers::pi/180.0;
    return {std::sin(y)*std::cos(p),std::sin(p),std::cos(y)*std::cos(p)};
}
inline Camera cameraAt(Vector eye,Vector look)
{
    return {eye,std::atan2(look.x,look.z)*180.0/std::numbers::pi,
        std::atan2(look.y,std::hypot(look.x,look.z))*180.0/std::numbers::pi};
}
// Quintic ease only at genuine stops (alignment, the wait for the
// entrance, and the final seat), not at every intermediate keyframe.
inline double smooth(double t)
{
    t = std::clamp(t,0.0,1.0);
    return t*t*t*(10.0+t*(-15.0+6.0*t));
}
inline Camera blend(Camera a,Camera b,double t)
{
    t = smooth(t);
    return {{std::lerp(a.eye.x,b.eye.x,t),std::lerp(a.eye.y,b.eye.y,t),std::lerp(a.eye.z,b.eye.z,t)},
        a.yaw+std::remainder(b.yaw-a.yaw,360.0)*t,std::lerp(a.pitch,b.pitch,t)};
}

// Shape-preserving quintic motion through the authored keyframes.
// The velocity at a knot is shared by the two adjoining segments;
// both also have zero acceleration there (C2). Harmonic-mean tangents
// keep movement flowing without overshooting a tight cabin clearance.
// The 1.25 cap makes the six Bezier controls monotone even for a
// large change of spacing between consecutive keyframes.
template<std::size_t N,typename Value>
double throughKeyframes(const std::array<double,N> &times,Value value,std::size_t right,double t)
{
    const auto tangent = [&](std::size_t i) {
        if (i == 0 || i+1 == N) return 0.0;
        const double h0 = times[i]-times[i-1];
        const double h1 = times[i+1]-times[i];
        const double d0 = (value(i)-value(i-1))/h0;
        const double d1 = (value(i+1)-value(i))/h1;
        if (d0 == 0.0 || d1 == 0.0 || std::signbit(d0) != std::signbit(d1))
            return 0.0;
        const double w0 = 2.0*h1+h0, w1 = h1+2.0*h0;
        const double mean = (w0+w1)/(w0/d0+w1/d1);
        return std::copysign(std::min(std::abs(mean),1.25*std::min(std::abs(d0),std::abs(d1))),mean);
    };
    const std::size_t left = right-1;
    const double h = times[right]-times[left];
    const double a = value(left), b = value(right);
    const double da = h*tangent(left)/5.0, db = h*tangent(right)/5.0;
    std::array<double,6> controls{a,a+da,a+2.0*da,b-2.0*db,b-db,b};
    // de Casteljau evaluation is stable at both ends of a segment.
    t = std::clamp(t,0.0,1.0);
    for (std::size_t n=controls.size()-1;n>0;--n)
        for (std::size_t i=0;i<n;++i)
            controls[i] = std::lerp(controls[i],controls[i+1],t);
    return controls.front();
}

// Authored seconds describe the original motion; the entire boarding
// sequence plays at twice that rate, including the entrance mechanics.
// Keep the independent Tab-menu preview clock unchanged.
inline constexpr double PlaybackRate = 2.0;
inline constexpr double StagingForward = 2.85;
inline constexpr double EntranceX = .05;
inline constexpr double ClearEntranceSeconds = 2.80;
inline constexpr double SeatSeconds = 3.95;
inline constexpr double TurnStartSeconds = 2.34;
// Shared endpoint/occupied cockpit eye. Match COCKPIT_EYE in the GUI
// SHERP generator (Blender coordinates are X, -forward, up).
inline constexpr Camera DriverEye{{-.36,1.87,.98},0.0,0.0};
enum class Stage { Align, Open, Climb, Seat, Close, ExitOpen, LeaveSeat, Descend, ExitClose, Complete };
inline bool isExitStage(Stage stage)
{
    return stage == Stage::ExitOpen || stage == Stage::LeaveSeat ||
        stage == Stage::Descend || stage == Stage::ExitClose;
}

struct Sample
{
    Camera camera;
    double door_seconds = 0;
    Stage stage = Stage::Align;
};

// Share the proven head-clearance corridor in both directions. The
// exit has its own look direction, but no second set of spatial knots.
inline constexpr std::array<double,9> ClimbTimes{0,.46,.95,1.42,1.89,2.34,2.80,3.30,SeatSeconds};
inline std::array<Vector,9> climbEyes(Vector stagingEye)
{
    return {{stagingEye, {.05,1.70,2.57}, {.05,1.83,2.38},
        {.05,1.92,2.16}, {.05,1.91,1.90}, {.05,1.91,1.52},
        {.05,1.94,1.24}, {-.20,1.94,1.12}, DriverEye.eye}};
}
inline Vector climbEyeAt(Vector stagingEye,double seconds)
{
    if (seconds <= 0.0) return stagingEye;
    if (seconds >= SeatSeconds) return DriverEye.eye;
    const auto eyes = climbEyes(stagingEye);
    for (std::size_t i=1;i<ClimbTimes.size();++i)
        if (seconds < ClimbTimes[i])
        {
            const double t = (seconds-ClimbTimes[i-1])/(ClimbTimes[i]-ClimbTimes[i-1]);
            const auto curve = [&](auto value) { return throughKeyframes(ClimbTimes,value,i,t); };
            return {curve([&](std::size_t k) { return eyes[k].x; }),
                    curve([&](std::size_t k) { return eyes[k].y; }),
                    curve([&](std::size_t k) { return eyes[k].z; })};
        }
    return DriverEye.eye;
}

// One authored FPS head trajectory. The path intentionally crouches
// under the raised windshield, rather than adding a standing eye height
// to the ladder rungs. Door closing begins only once past the sill; the
// driver cannot move the vehicle until it completes.
class Path
{
public:
    Path(Camera initial, double stagingEyeY, double initialDoorSeconds)
        : initial(initial), staging{{EntranceX,stagingEyeY,StagingForward},180,-24},
          initial_door(std::clamp(initialDoorSeconds,0.0,MapGlobeEntranceTimes.back())),
          align_seconds(std::clamp(.65+.45*length(subtract(initial.eye,this->staging.eye)),.65,1.60))
    {
    }
    double alignEnd() const { return this->align_seconds/PlaybackRate; }
    double climbStart() const { return alignEnd()+(MapGlobeEntranceTimes.back()-this->initial_door)/PlaybackRate; }
    double closingStart() const { return climbStart()+ClearEntranceSeconds/PlaybackRate; }
    double duration() const { return closingStart()+MapGlobeEntranceTimes.back()/PlaybackRate; }
    Sample sample(double seconds) const
    {
        if (!std::isfinite(seconds)) seconds = 0.0;
        seconds = std::clamp(seconds,0.0,duration());
        if (seconds >= duration())
            return {DriverEye,0.0,Stage::Complete};
        if (seconds < alignEnd())
            return {blend(this->initial,this->staging,seconds/alignEnd()),this->initial_door,Stage::Align};
        if (seconds < climbStart())
            return {this->staging,this->initial_door+(seconds-alignEnd())*PlaybackRate,Stage::Open};
        const double climb = (seconds-climbStart())*PlaybackRate;
        const std::array<double,9> pitches{this->staging.pitch,-33,-24,-13,-5,-4,-9,-6,DriverEye.pitch};
        Camera camera = DriverEye;
        if (climb < SeatSeconds)
        {
            camera.eye = climbEyeAt(this->staging.eye,climb);
            // One smooth half-turn into the seat, independent of the
            // positions. Begin near the doorway.
            camera.yaw = 180.0+180.0*smooth((climb-TurnStartSeconds)/(SeatSeconds-TurnStartSeconds));
            for (std::size_t i=1;i<ClimbTimes.size();++i)
                if (climb < ClimbTimes[i])
                {
                    const double t = (climb-ClimbTimes[i-1])/(ClimbTimes[i]-ClimbTimes[i-1]);
                    camera.pitch = throughKeyframes(ClimbTimes,[&](std::size_t k) { return pitches[k]; },i,t);
                    break;
                }
        }
        const double door = std::clamp(MapGlobeEntranceTimes.back()-
            std::max(0.0,seconds-closingStart())*PlaybackRate,0.0,MapGlobeEntranceTimes.back());
        const Stage stage = climb < ClearEntranceSeconds ? Stage::Climb
            : climb < SeatSeconds ? Stage::Seat : Stage::Close;
        return {camera,door,stage};
    }
private:
    Camera initial;
    Camera staging;
    double initial_door;
    double align_seconds;
};
// Exit from either driving camera. The exterior camera is switched to
// the seat by the host; a cockpit look offset eases back to neutral while
// the entrance deploys. The camera travels forward down the same corridor
// and is level, facing outwards, at the reserved walking destination.
class ExitPath
{
public:
    ExitPath(Camera initial,Camera landing,double initialDoorSeconds)
        : initial(initial), landing(landing),
          initial_door(std::clamp(initialDoorSeconds,0.0,MapGlobeEntranceTimes.back()))
    {
    }
    void setLanding(Camera landing) { this->landing = landing; }
    double descentStart() const
    {
        return std::max(.35,(MapGlobeEntranceTimes.back()-this->initial_door)/PlaybackRate);
    }
    double closingStart() const { return descentStart()+SeatSeconds/PlaybackRate; }
    double duration() const { return closingStart()+MapGlobeEntranceTimes.back()/PlaybackRate; }
    Sample sample(double seconds) const
    {
        if (!std::isfinite(seconds)) seconds = 0.0;
        seconds = std::clamp(seconds,0.0,duration());
        if (seconds >= duration()) return {this->landing,0.0,Stage::Complete};
        if (seconds < descentStart())
            return {blend(this->initial,DriverEye,seconds/descentStart()),
                std::min(MapGlobeEntranceTimes.back(),this->initial_door+seconds*PlaybackRate),
                Stage::ExitOpen};
        if (seconds < closingStart())
        {
            const double elapsed = (seconds-descentStart())*PlaybackRate;
            // Look to the centre of the vehicle as we leave the seat,
            // then down towards the treads. Ease to the actual world's
            // horizontal walking orientation during the final step.
            const double turn = smooth(elapsed/.65)*(1.0-smooth((elapsed-.65)/1.15));
            const double level = smooth((elapsed-2.65)/(SeatSeconds-2.65));
            const double down = smooth(elapsed/1.35)*(1.0-level);
            const Camera camera{climbEyeAt(this->landing.eye,SeatSeconds-elapsed),
                25.0*turn+this->landing.yaw*level,-28.0*down+this->landing.pitch*level};
            return {camera,MapGlobeEntranceTimes.back(),
                elapsed < SeatSeconds-ClearEntranceSeconds ? Stage::LeaveSeat : Stage::Descend};
        }
        // The entire door sweep stays outside the player, who is now
        // standing at the reserved landing. Release input after closing.
        return {this->landing,std::clamp(MapGlobeEntranceTimes.back()-
            (seconds-closingStart())*PlaybackRate,0.0,MapGlobeEntranceTimes.back()),Stage::ExitClose};
    }
private:
    Camera initial;
    Camera landing;
    double initial_door;
};
} // namespace MapGlobeBoarding

#endif
