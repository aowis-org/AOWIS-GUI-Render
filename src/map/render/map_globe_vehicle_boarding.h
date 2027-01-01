#ifndef MAP_GLOBE_VEHICLE_BOARDING_H
#define MAP_GLOBE_VEHICLE_BOARDING_H

#include "map/render/map_globe_vehicle_collision.h"

#include <array>
#include <cmath>
#include <functional>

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

// On a slope, or with a wheel on a rock, the ground beside a vehicle is well
// above or below the plane it stands on.
inline constexpr double ApproachHeightM = .95;
inline bool frontApproach(Vector feet,const MapGlobeVehicleBounds &bounds)
{
    if (!finite(feet)) return false;
    // The front plane and a narrow front sector, not a compass heading
    // or the direction the player happens to look. A player beside
    // or on top of a tire is not in the sector.
    const double forward = feet.z-bounds.maximum.z;
    const double halfWidth = (bounds.maximum.x-bounds.minimum.x)*.5;
    return forward >= -.15 && forward <= 2.60
        && std::abs(feet.x-.05) <= std::min(halfWidth+.20,1.0+.40*std::max(0.0,forward))
        && std::abs(feet.y-bounds.minimum.y) <= ApproachHeightM;
}

inline bool rearApproach(Vector feet,const MapGlobeVehicleBounds &bounds)
{
    if (!finite(feet)) return false;
    const double behind = bounds.minimum.z-feet.z;
    const double halfWidth = (bounds.maximum.x-bounds.minimum.x)*.5;
    return behind >= -.15 && behind <= 2.60
        && std::abs(feet.x) <= std::min(halfWidth+.20,1.0+.40*std::max(0.0,behind))
        && std::abs(feet.y-bounds.minimum.y) <= ApproachHeightM;
}

// Only a sector with an articulated entrance is eligible. No side or
// missing-rig fallback can place a player straight into the seat.
inline std::optional<MapGlobeEntranceSide> boardingSide(Vector feet,
    const MapGlobeVehicleBounds &bounds,bool frontAvailable,bool rearAvailable)
{
    if (frontAvailable && frontApproach(feet,bounds)) return MapGlobeEntranceSide::Front;
    if (rearAvailable && rearApproach(feet,bounds)) return MapGlobeEntranceSide::Rear;
    return std::nullopt;
}

// On its wheels, on a slope of up to 45 degrees.
inline bool standing(const BodyState &body)
{
    return finite(body.center) && finite(body.axisY) && body.axisY.y >= .70;
}
// The animated approach requires a vehicle that hardly moves.
inline bool stable(const BodyState &body)
{
    return standing(body) && length(body.linearVelocity) <= .50 && length(body.angularVelocity) <= .50;
}
// Slow enough to get on or off a vehicle that is still rolling.
inline bool slow(const BodyState &body)
{
    return length(body.linearVelocity) <= 3.5 && length(body.angularVelocity) <= 1.5;
}
inline bool stayedNear(const BodyState &first,const BodyState &body)
{
    return length(subtract(first.center,body.center)) <= .80
        && dot(first.axisY,body.axisY) >= .96 && dot(first.axisZ,body.axisZ) >= .96;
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
    const std::function<double(std::size_t)> tangent = [&](std::size_t i) {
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
enum class Stage { Align, Open, Climb, Traverse, Seat, Close, ExitOpen, LeaveSeat, Descend, Complete };
inline bool isExitStage(Stage stage)
{
    return stage == Stage::ExitOpen || stage == Stage::LeaveSeat ||
        stage == Stage::Descend;
}

struct Sample
{
    Camera camera;
    double door_seconds = 0;
    Stage stage = Stage::Align;
    bool rear = false;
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
    const std::array<Vector, 9> eyes = climbEyes(stagingEye);
    for (std::size_t i=1;i<ClimbTimes.size();++i)
        if (seconds < ClimbTimes[i])
        {
            const double t = (seconds-ClimbTimes[i-1])/(ClimbTimes[i]-ClimbTimes[i-1]);
            using Coordinate = std::function<double(std::size_t)>;
            const std::function<double(const Coordinate &)> curve = [&](const Coordinate &value) { return throughKeyframes(ClimbTimes,value,i,t); };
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
// Board via the split cargo hatch: climb the folding ladder and
// tailgate, duck under the raised window, climb over the raised engine
// cover and descend into the cockpit. The front eye anchor is unchanged.
inline constexpr double RearStagingForward = -3.10;
inline constexpr double RearClearSeconds = 3.10;
inline constexpr double RearSeatSeconds = 7.20;
inline constexpr std::array<double,12> RearClimbTimes{0,.50,1.05,1.65,2.20,2.80,3.55,4.35,5.15,5.95,6.55,RearSeatSeconds};
inline std::array<Vector,12> rearClimbEyes(Vector stagingEye)
{
    return {{stagingEye,{0,1.76,-2.62},{0,1.91,-2.35},{0,1.995,-2.09},
        {0,2.01,-1.62},{0,2.08,-1.08},{0,2.17,-.43},{0,2.20,.10},
        {0,1.99,.84},{.05,1.94,1.22},{-.20,1.94,1.12},DriverEye.eye}};
}
inline Vector rearClimbEyeAt(Vector stagingEye,double seconds)
{
    if (seconds <= 0.0) return stagingEye;
    if (seconds >= RearSeatSeconds) return DriverEye.eye;
    const std::array<Vector, 12> eyes = rearClimbEyes(stagingEye);
    for (std::size_t i=1;i<RearClimbTimes.size();++i)
        if (seconds < RearClimbTimes[i])
        {
            const double t = (seconds-RearClimbTimes[i-1])/(RearClimbTimes[i]-RearClimbTimes[i-1]);
            using Coordinate = std::function<double(std::size_t)>;
            const std::function<double(const Coordinate &)> curve = [&](const Coordinate &value) { return throughKeyframes(RearClimbTimes,value,i,t); };
            return {curve([&](std::size_t k) { return eyes[k].x; }),
                    curve([&](std::size_t k) { return eyes[k].y; }),
                    curve([&](std::size_t k) { return eyes[k].z; })};
        }
    return DriverEye.eye;
}

class RearPath
{
public:
    RearPath(Camera initial,double stagingEyeY,double initialDoorSeconds)
        : initial(initial), staging{{0,stagingEyeY,RearStagingForward},0,-14},
          initial_door(std::clamp(initialDoorSeconds,0.0,MapGlobeRearEntranceSeconds)),
          align_seconds(std::clamp(.65+.45*length(subtract(initial.eye,this->staging.eye)),.65,1.60))
    {}
    double alignEnd() const { return this->align_seconds/PlaybackRate; }
    double climbStart() const { return alignEnd()+(MapGlobeRearEntranceSeconds-this->initial_door)/PlaybackRate; }
    double closingStart() const { return climbStart()+RearClearSeconds/PlaybackRate; }
    double duration() const
    {
        return std::max(climbStart()+RearSeatSeconds/PlaybackRate,closingStart()+MapGlobeRearEntranceSeconds/PlaybackRate);
    }
    Sample sample(double seconds) const
    {
        if (!std::isfinite(seconds)) seconds = 0.0;
        seconds = std::clamp(seconds,0.0,duration());
        if (seconds >= duration()) return {DriverEye,0.0,Stage::Complete,true};
        if (seconds < alignEnd())
            return {blend(this->initial,this->staging,seconds/alignEnd()),this->initial_door,Stage::Align,true};
        if (seconds < climbStart())
            return {this->staging,this->initial_door+(seconds-alignEnd())*PlaybackRate,Stage::Open,true};
        const double climb = (seconds-climbStart())*PlaybackRate;
        // Look down briefly while climbing, then along the aisle. Turn
        // left toward the driver seat and settle facing forward.
        const double down = -14.0*(1.0-smooth(climb/2.5)) - 12.0*smooth(climb/.65)*(1.0-smooth((climb-.65)/1.8))
            - 17.0*smooth((climb-2.9)/.75)*(1.0-smooth((climb-4.3)/.95));
        const double seatTurn = -65.0*smooth((climb-5.0)/1.0)*(1.0-smooth((climb-6.0)/(RearSeatSeconds-6.0)));
        const double door = std::clamp(MapGlobeRearEntranceSeconds-
            std::max(0.0,seconds-closingStart())*PlaybackRate,0.0,MapGlobeRearEntranceSeconds);
        const Stage stage = climb < 2.20 ? Stage::Climb : climb < 5.0 ? Stage::Traverse : Stage::Seat;
        return {{rearClimbEyeAt(this->staging.eye,climb),seatTurn,down},door,stage,true};
    }
private:
    Camera initial;
    Camera staging;
    double initial_door;
    double align_seconds;
};

// End diagonally looking back at the front of the vehicle rather
// than straight ahead, with the player free to turn farther.
inline constexpr double ExitLookBackDegrees = 135.0;
inline double exitOutwardYaw(bool rear) { return rear ? 180.0 : 0.0; }
inline double exitDoorDuration(bool rear)
{
    return rear ? MapGlobeRearEntranceSeconds : MapGlobeEntranceTimes.back();
}

// The eye is upright above the ground, not above the tilted floor: on a slope
// it is up to 1.3 m off, seen from the vehicle.
inline bool validExitLanding(Camera target,bool rear)
{
    const double forward = rear ? -target.eye.z : target.eye.z;
    return finite(target.eye) && std::isfinite(target.yaw) && std::isfinite(target.pitch)
        && forward >= 1.55 && forward <= 4.60
        && std::abs(target.eye.x-(rear ? 0.0 : EntranceX)) <= 1.50;
}

// Try the front first. A failed candidate must leave walking and physics
// occupancy unchanged, so the same Enter press can try the rear instead.
template<typename TryExit>
bool tryExit(bool frontAvailable,bool rearAvailable,TryExit attempt)
{
    return (frontAvailable && attempt(false)) || (rearAvailable && attempt(true));
}

// In addition to head clearance and the destination capsule, check the
// exterior ladder corridor below head height. A low obstacle in front of
// the hatch must not be missed merely because the camera can pass above it.
// This is a conservative access check, not articulated door collision.
template<typename SweepClear>
bool exitLowerCorridorClear(const MapGlobeVehicleBounds &bounds,bool rear,
    Vector landingEye,SweepClear clear)
{
    const double x = rear ? 0.0 : EntranceX;
    const double doorZ = rear ? bounds.minimum.z : bounds.maximum.z;
    for (double offset : {-.20,.20})
        for (double height : {.60,1.10})
        {
            const Vector start{x+offset,bounds.minimum.y+height,doorZ};
            const Vector end{landingEye.x+offset,start.y,landingEye.z};
            if (!clear(start,end,.18)) return false;
        }
    return true;
}

// Exit from either driving camera. The exterior camera is switched to
// the seat by the host; the view turns toward the hatch immediately as
// the entrance deploys. The camera travels forward down the same corridor
// and eases toward the vehicle at the reserved walking destination.
// The player handoff finishes with the entrance still fully open;
// the host then closes the mechanism on its independent clock.
class ExitPath
{
public:
    ExitPath(Camera initial,Camera landing,double initialDoorSeconds,bool rear = false)
        : initial(initial), landing(landing),
          initial_door(std::clamp(initialDoorSeconds,0.0,exitDoorDuration(rear))), rear(rear)
    {
    }
    void setLanding(Camera landing) { this->landing = landing; }
    bool rearExit() const { return this->rear; }
    // Front access still requires the ladder to deploy before moving.
    // Rear access starts walking immediately: the cabin traversal itself
    // provides more time than the entire rear hatch deployment needs.
    double groundRequiredTime() const
    {
        return std::max(.35,(exitDoorDuration(this->rear)-this->initial_door)/PlaybackRate);
    }
    double descentStart() const { return this->rear ? 0.0 : groundRequiredTime(); }
    double duration() const { return descentStart()+(this->rear ? RearSeatSeconds : SeatSeconds)/PlaybackRate; }
    Sample sample(double seconds) const
    {
        if (!std::isfinite(seconds)) seconds = 0.0;
        seconds = std::clamp(seconds,0.0,duration());
        const double open = exitDoorDuration(this->rear);
        if (seconds >= duration()) return {this->landing,open,Stage::Complete,this->rear};
        if (this->rear)
        {
            // The reverse corridor first crosses the cabin and engine
            // cover. Run the hatch clock in parallel with that movement,
            // not after a stationary turn. The fully open requirement is
            // reached before crossing the same clearance threshold at
            // which rear boarding may start closing the hatch.
            static_assert(MapGlobeRearEntranceSeconds < RearSeatSeconds-RearClearSeconds);
            const double elapsed = seconds*PlaybackRate;
            const double door = std::min(open,this->initial_door+elapsed);
            const double yaw = this->initial.yaw
                +std::remainder(180.0-this->initial.yaw,360.0)*smooth(elapsed/1.80)
                +std::remainder(this->landing.yaw-180.0,360.0)*smooth((elapsed-5.0)/(RearSeatSeconds-5.0));
            const double down = this->initial.pitch*(1.0-smooth(elapsed/1.4))
                -18.0*smooth(elapsed/1.4)*(1.0-smooth((elapsed-2.7)/1.1))
                -30.0*smooth((elapsed-3.8)/1.2)*(1.0-smooth((elapsed-5.65)/(RearSeatSeconds-5.65)))
                +this->landing.pitch*smooth((elapsed-5.65)/(RearSeatSeconds-5.65));
            const Stage stage = elapsed >= RearSeatSeconds-RearClearSeconds ? Stage::Descend
                : door < open ? Stage::ExitOpen : Stage::LeaveSeat;
            return {{rearClimbEyeAt(this->landing.eye,RearSeatSeconds-elapsed),yaw,down},door,stage,true};
        }
        // Aim at the actual front access hatch (offset to the right of
        // the driver), not the direction of travel.
        const Camera hatch = cameraAt(DriverEye.eye,subtract({EntranceX,1.63,1.48},DriverEye.eye));
        if (seconds < descentStart())
            return {blend(this->initial,hatch,seconds/std::min(.50,descentStart())),
                std::min(open,this->initial_door+seconds*PlaybackRate),
                Stage::ExitOpen};
        const double elapsed = (seconds-descentStart())*PlaybackRate;
        // Look to the centre of the vehicle as we leave the seat,
        // then down towards the treads. Begin the look back during
        // the latter part of the descent, easing to rest as the
        // actual grounded walking camera takes over.
        const double turn = 1.0-smooth(elapsed/1.80);
        const double lookBack = smooth((elapsed-2.20)/(SeatSeconds-2.20));
        const double level = smooth((elapsed-2.65)/(SeatSeconds-2.65));
        const double down = std::lerp(hatch.pitch,-28.0,smooth(elapsed/1.35))*(1.0-level);
        const Camera camera{climbEyeAt(this->landing.eye,SeatSeconds-elapsed),
            hatch.yaw*turn+std::remainder(this->landing.yaw,360.0)*lookBack,
            down+this->landing.pitch*level};
        return {camera,open,
            elapsed < SeatSeconds-ClearEntranceSeconds ? Stage::LeaveSeat : Stage::Descend};
    }
private:
    Camera initial;
    Camera landing;
    double initial_door;
    bool rear;
};
} // namespace MapGlobeBoarding

#endif
