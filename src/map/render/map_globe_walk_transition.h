#ifndef MAP_GLOBE_WALK_TRANSITION_H
#define MAP_GLOBE_WALK_TRANSITION_H

#include "map/render/map_globe_picking.h"
#include "map/render/map_globe_walk_transition_motion.h"
#include "map/render/map_globe_walking_motion.h"

// progress = 0 at the orbit, 1 at the FPS eye. Both directions use the same
// continuous path, including optical FOV and depth precision. The end that it flies to
// may move meanwhile: whoever walks or moves the map already is caught up with.
struct MapGlobeWalkTransition
{
    MapGlobeEyePose orbit;
    MapGlobeEyePose walk;
    double orbit_distance_m = MapGlobeWalkingMotion::ReferenceDistanceM;
    double progress = 0.0;
    bool entering = true;
    // As orbit_distance_m; another one where the way up begins before the way down has ended.
    double walk_distance_m = MapGlobeWalkingMotion::ReferenceDistanceM;

    double lengthM() const
    {
        return std::hypot(this->orbit.eye.x - this->walk.eye.x,
            this->orbit.eye.y - this->walk.eye.y, this->orbit.eye.z - this->walk.eye.z);
    }

    bool advance(double seconds)
    {
        const double step = std::max(0.0, seconds) / MapGlobeWalkTransitionMotion::duration(lengthM());
        this->progress = std::clamp(this->progress + (this->entering ? step : -step), 0.0, 1.0);
        return this->entering ? this->progress >= 1.0 : this->progress <= 0.0;
    }

    // Walking can begin below the camera while it still comes down.
    bool nearGround() const { return pose().transition_distance_m <= MapGlobeWalkingMotion::NearGroundM; }

    MapGlobeEyePose pose() const
    {
        using namespace MapGlobeWalkTransitionMotion;
        const double t = ease(this->progress);
        const double remaining = remainingFraction(this->progress, lengthM());
        // Keep looking down towards the landing site for most of the
        // descent, then gently acquire the FPS horizon. On ascent reverse
        // that rotation, rather than snapping to an overhead camera.
        const double turn = ease((this->progress - 0.25) / 0.75);
        MapGlobeEyePose result;
        result.eye = {
            this->walk.eye.x + remaining * (this->orbit.eye.x - this->walk.eye.x),
            this->walk.eye.y + remaining * (this->orbit.eye.y - this->walk.eye.y),
            this->walk.eye.z + remaining * (this->orbit.eye.z - this->walk.eye.z)};
        result.orientation = QQuaternion::slerp(this->orbit.orientation,
            this->walk.orientation, float(turn)).normalized();
        result.magnification = std::exp((1.0 - t) * std::log(this->orbit.magnification)
            + t * std::log(this->walk.magnification));
        result.transition_distance_m = std::exp((1.0 - t) * std::log(this->orbit_distance_m)
            + t * std::log(this->walk_distance_m));
        // Explicit endpoints avoid rounding at the hand-off.
        if (this->progress <= 0.0)
        {
            result.eye = this->orbit.eye;
            result.orientation = this->orbit.orientation;
            result.magnification = this->orbit.magnification;
            result.transition_distance_m = this->orbit_distance_m;
        }
        else if (this->progress >= 1.0)
        {
            result.eye = this->walk.eye;
            result.orientation = this->walk.orientation;
            result.magnification = this->walk.magnification;
            result.transition_distance_m = this->walk_distance_m;
        }
        return result;
    }
};

#endif
