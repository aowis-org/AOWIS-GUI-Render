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
inline double smooth(double t)
{
    t = std::clamp(t,0.0,1.0);
    return t*t*(3.0-2.0*t);
}
inline Camera blend(Camera a,Camera b,double t)
{
    t = smooth(t);
    return {{std::lerp(a.eye.x,b.eye.x,t),std::lerp(a.eye.y,b.eye.y,t),std::lerp(a.eye.z,b.eye.z,t)},
        a.yaw+std::remainder(b.yaw-a.yaw,360.0)*t,std::lerp(a.pitch,b.pitch,t)};
}

inline constexpr double StagingForward = 2.85;
inline constexpr double EntranceX = .05;
inline constexpr double ClearEntranceSeconds = 2.80;
inline constexpr double SeatSeconds = 3.95;
inline constexpr Camera DriverEye{{-.36,2.03,.71},0.0,0.0};
enum class Stage { Align, Open, Climb, Seat, Close, Complete };

struct Sample
{
    Camera camera;
    double door_seconds = 0;
    Stage stage = Stage::Align;
};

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
    double alignEnd() const { return this->align_seconds; }
    double climbStart() const { return alignEnd()+MapGlobeEntranceTimes.back()-this->initial_door; }
    double closingStart() const { return climbStart()+ClearEntranceSeconds; }
    double duration() const { return closingStart()+MapGlobeEntranceTimes.back(); }
    Sample sample(double seconds) const
    {
        if (!std::isfinite(seconds)) seconds = 0.0;
        seconds = std::clamp(seconds,0.0,duration());
        if (seconds < alignEnd())
            return {blend(this->initial,this->staging,seconds/alignEnd()),this->initial_door,Stage::Align};
        if (seconds < climbStart())
            return {this->staging,this->initial_door+seconds-alignEnd(),Stage::Open};
        const double climb = seconds-climbStart();
        const std::array<double,9> times{0,.46,.95,1.42,1.89,2.34,2.80,3.30,SeatSeconds};
        const std::array<Camera,9> cameras{{
            this->staging, {{.05,1.70,2.57},180,-33}, {{.05,1.83,2.38},180,-24},
            {{.05,1.92,2.16},180,-13}, {{.05,1.91,1.90},180,-5},
            {{.05,1.91,1.52},180,-4}, {{.05,1.94,1.24},185,-9},
            {{-.20,1.94,1.12},265,-6}, DriverEye}};
        Camera camera = DriverEye;
        for (std::size_t i=1;i<times.size();++i)
            if (climb < times[i])
            {
                camera = blend(cameras[i-1],cameras[i],(climb-times[i-1])/(times[i]-times[i-1]));
                break;
            }
        const double door = std::clamp(MapGlobeEntranceTimes.back()-
            std::max(0.0,seconds-closingStart()),0.0,MapGlobeEntranceTimes.back());
        const Stage stage = seconds >= duration() ? Stage::Complete
            : climb < ClearEntranceSeconds ? Stage::Climb
            : climb < SeatSeconds ? Stage::Seat : Stage::Close;
        return {camera,door,stage};
    }
private:
    Camera initial;
    Camera staging;
    double initial_door;
    double align_seconds;
};
} // namespace MapGlobeBoarding

#endif
