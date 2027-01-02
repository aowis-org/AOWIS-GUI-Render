#include "map/render/map_globe_walking.h"

#include <QtMath>

#include <algorithm>
#include <cmath>
#include <functional>

MapGlobeWalking::MapGlobeWalking(double longitude_deg, double latitude_deg,
                                 double ground_height_m, double heading_deg)
    : longitude_deg(longitude_deg),
      latitude_deg(latitude_deg),
      ground_height_m(ground_height_m),
      heading_deg(std::remainder(heading_deg, 360.0))
{
}

bool MapGlobeWalking::move(double right, double forward, double seconds, bool running)
{
    if (this->driving_vehicle || this->boarding_pose)
        return false;
    const std::optional<MapGlobeWalkingMotion::Offset> offset =
        stride(right, forward, seconds, running);
    if (!offset)
        return false;

    double longitude = 0.0;
    double latitude = 0.0;
    if (!GeoWgs84Ellipsoid::offsetGeodetic(this->longitude_deg, this->latitude_deg,
                                          offset->east_m, offset->north_m, &longitude, &latitude))
        return false;
    this->longitude_deg = longitude;
    this->latitude_deg = latitude;
    return true;
}

std::optional<MapGlobeWalkingMotion::Offset> MapGlobeWalking::stride(double right, double forward, double seconds,
                                                                     bool running) const
{
    using namespace MapGlobeWalkingMotion;
    std::optional<Offset> result = offset(this->heading_deg, right, forward, seconds, running && this->crouch_share < 0.5);
    if (result && this->crouch_share > 0.0)
    {
        const double pace = std::lerp(1.0, CrouchSpeedMps / WalkSpeedMps, this->crouch_share);
        result->east_m *= pace;
        result->north_m *= pace;
    }
    if (result && this->current_posture.low() > 0.0)
    {
        const double upright = std::hypot(result->east_m, result->north_m) / seconds;
        const double full = std::min(1.0, std::hypot(right, forward));
        const double crawling = full * std::lerp(running ? AllFoursHurryMps : AllFoursSpeedMps,
                                                 running ? ProneHurryMps : ProneSpeedMps, this->current_posture.flatness());
        const double pace = std::lerp(upright, crawling, this->current_posture.low()) / upright;
        result->east_m *= pace;
        result->north_m *= pace;
    }
    return result;
}

bool MapGlobeWalking::advancePosture(MapGlobeStance taken, double seconds)
{
    this->taken_stance = taken;
    return this->current_posture.advance(taken, seconds);
}

void MapGlobeWalking::setEyeHeightM(double metres)
{
    if (!std::isfinite(metres))
        return;
    const double wanted = std::clamp(metres, LowestEyesM, HighestEyesM);
    // In a vehicle the eyes are where they are.
    if (this->driving_vehicle)
        this->ground_height_m += this->eye_height_m - wanted;
    this->eye_height_m = wanted;
}

double MapGlobeWalking::eyeDropM() const
{
    return figureScale() * std::lerp(CrouchEyeDropM * this->crouch_share,
                     std::lerp(AllFoursEyeDropM, ProneEyeDropM, this->current_posture.flatness()), this->current_posture.low());
}

double MapGlobeWalking::pivotHeightM() const
{
    if (this->fall_pivot_m)
        return *this->fall_pivot_m;
    return std::max(FollowPivotLowestM, FollowPivotHeightM * figureScale() + this->follow_pivot_offset_m - 0.8 * eyeDropM());
}

void MapGlobeWalking::raiseFollowPivot(double steps)
{
    if (followCamera() && std::isfinite(steps))
        this->follow_pivot_offset_wanted_m = std::clamp(this->follow_pivot_offset_wanted_m + 0.05 * steps,
            FollowPivotLowestM - FollowPivotHeightM, FollowPivotHighestM - FollowPivotHeightM);
}

void MapGlobeWalking::shiftFollowCamera(double steps)
{
    if (!followCamera() || !std::isfinite(steps))
        return;
    const double behind = followBehindM();
    const double most = FollowSideMost * behind;
    if (!this->follow_side_chosen)
    {
        this->follow_side = this->follow_side_wanted = followSideM();
        this->follow_side_chosen = true;
    }
    // From where it is seen, not from where it would be farther away.
    this->follow_side = std::clamp(this->follow_side, -most, most);
    // About 6 cm at usual distances, more from far away.
    const double step = std::max(0.02 * behind, 0.06 * std::min(1.0, behind));
    this->follow_side_wanted = std::clamp(std::clamp(this->follow_side_wanted, -most, most) + step * steps, -most, most);
}

double MapGlobeWalking::followSideByItselfM() const
{
    const double close = std::clamp((FollowAsideFromM - followBehindM()) / (FollowAsideFromM - FollowAsideAtM), 0.0, 1.0);
    return FollowAsideM * close * close * (3.0 - 2.0 * close);
}

double MapGlobeWalking::followSideM() const
{
    const double most = FollowSideMost * followBehindM();
    return std::clamp(this->follow_side_chosen ? this->follow_side : followSideByItselfM() + this->follow_side, -most, most);
}

bool MapGlobeWalking::advanceCamera(double seconds)
{
    if (!std::isfinite(seconds) || seconds <= 0.0)
        return false;
    // Fast enough to feel direct, slow enough to join the clicks of a wheel.
    const double part = 1.0 - std::exp(-10.0 * seconds);
    bool changed = false;
    const std::function<void(double &, double, double)> glide = [part, &changed](double &value, double wanted, double settled)
    {
        if (value == wanted)
            return;
        value = std::abs(wanted - value) < settled ? wanted : value + (wanted - value) * part;
        changed = true;
    };
    // Distances by factors: equally smooth near and far.
    const std::function<void(double &, double)> zoom = [&glide](double &scale, double wanted)
    {
        if (scale == wanted)
            return;
        double shown = std::log(scale);
        glide(shown, std::log(wanted), 0.0005);
        scale = shown == std::log(wanted) ? wanted : std::exp(shown);
    };
    zoom(this->follow_scale, this->follow_scale_wanted);
    if (!this->chase_reset_active)
        zoom(this->chase_distance_scale, this->chase_distance_wanted);
    glide(this->follow_pivot_offset_m, this->follow_pivot_offset_wanted_m, 0.0005);
    glide(this->follow_side, this->follow_side_wanted, 0.0002);
    if (this->camera_lag)
    {
        *this->camera_lag *= float(std::exp(-6.0 * seconds));
        if (this->camera_lag->length() < 0.002f)
            this->camera_lag.reset();
        changed = true;
    }
    return changed;
}

bool MapGlobeWalking::advanceCrouch(bool down, double seconds)
{
    constexpr double DownSeconds = 0.22;
    const double target = down ? 1.0 : 0.0;
    if (this->crouch_share == target || !std::isfinite(seconds) || seconds <= 0.0)
        return false;
    const double step = seconds / DownSeconds;
    this->crouch_share = down ? std::min(1.0, this->crouch_share + step) : std::max(0.0, this->crouch_share - step);
    return true;
}

bool MapGlobeWalking::look(double heading_delta_deg, double elevation_delta_deg)
{
    if (this->boarding_pose || !std::isfinite(heading_delta_deg) || !std::isfinite(elevation_delta_deg))
        return false;
    if (this->driving_vehicle)
    {
        if (heading_delta_deg != 0.0 || elevation_delta_deg != 0.0)
        {
            this->chase_reset_active = false;
            this->chase_transition_active = false;
        }
        this->driving_yaw = std::remainder(this->driving_yaw + heading_delta_deg, 360.0);
        const double neutral = this->cockpit_camera ? 0.0 : this->chase_default_angle;
        this->driving_pitch = std::clamp(this->driving_pitch + elevation_delta_deg,
                                        neutral - MaxElevationDeg, neutral + MaxElevationDeg);
        return heading_delta_deg != 0.0 || elevation_delta_deg != 0.0;
    }
    const double heading = std::remainder(this->heading_deg + heading_delta_deg, 360.0);
    const double elevation = std::clamp(this->elevation_deg + elevation_delta_deg,
                                       -MaxElevationDeg, MaxElevationDeg);
    if (heading == this->heading_deg && elevation == this->elevation_deg)
        return false;
    this->heading_deg = heading;
    this->elevation_deg = elevation;
    return true;
}

double MapGlobeWalking::chaseRecoveryAngle(double required, double seconds) const
{
    if (required >= this->chase_correction)
        return required;
    const double dt = std::isfinite(seconds) ? std::max(0.0, seconds) : 0.0;
    const double result = required + (this->chase_correction - required) * std::exp(-8.0 * dt);
    return result - required < 0.01 ? required : result;
}

double MapGlobeWalking::resolveChaseDistance(double permitted, double seconds)
{
    if (this->chase_actual_distance < 0.0 || permitted <= this->chase_actual_distance)
        this->chase_actual_distance = permitted;
    else
    {
        this->chase_actual_distance += (permitted - this->chase_actual_distance) *
            (1.0 - std::exp(-8.0 * std::max(0.0, seconds)));
        if (seconds > 0.0 && permitted - this->chase_actual_distance < 0.001)
            this->chase_actual_distance = permitted;
    }
    return this->chase_actual_distance;
}

bool MapGlobeWalking::releaseChaseEmergency(double seconds)
{
    if (this->chase_emergency_yaw == 0.0)
        return true;
    if (std::isfinite(seconds) && seconds > 0.0)
        this->chase_clear_seconds += std::min(seconds, 0.1);
    if (this->chase_clear_seconds < 0.25)
        return false;
    this->chase_emergency_yaw = 0.0;
    this->chase_clear_seconds = 0.0;
    return true;
}

bool MapGlobeWalking::chaseStateChanged(const MapGlobeWalking &previous) const
{
    // Hosts copy the transient walking state back only on a Moved result.
    // Persist hysteresis and transition progress even if the eye is stationary.
    return this->chase_default_angle != previous.chase_default_angle ||
        this->chase_actual_distance != previous.chase_actual_distance ||
        this->chase_correction != previous.chase_correction ||
        this->chase_emergency_yaw != previous.chase_emergency_yaw ||
        this->chase_clear_seconds != previous.chase_clear_seconds ||
        this->chase_exterior != previous.chase_exterior ||
        this->chase_transition_active != previous.chase_transition_active ||
        this->chase_published_emergency_yaw != previous.chase_published_emergency_yaw;
}

void MapGlobeWalking::zoomChaseCamera(double steps)
{
    if (!std::isfinite(steps) || steps == 0.0)
        return;
    if (followCamera())
    {
        this->follow_scale_wanted = std::clamp(this->follow_scale_wanted * std::exp(-0.15 * steps), FollowNearestScale, FollowFarthestScale);
        return;
    }
    if (!this->driving_vehicle || this->cockpit_camera)
        return;
    if (this->chase_reset_active)
        this->chase_distance_wanted = this->chase_distance_scale;
    this->chase_reset_active = false;
    this->chase_transition_active = false;
    this->chase_distance_wanted = std::clamp(this->chase_distance_wanted * std::exp(-0.15 * steps), this->chase_nearest_scale,
                                            ChaseFarthestScale);
}

void MapGlobeWalking::resetChaseCamera()
{
    if (followCamera())
    {
        this->follow_scale_wanted = 1.0;
        this->follow_pivot_offset_wanted_m = 0.0;
        // From where it is back to where it goes by itself.
        this->follow_side = followSideM() - followSideByItselfM();
        this->follow_side_wanted = 0.0;
        this->follow_side_chosen = false;
    }
    if (this->driving_vehicle && !this->cockpit_camera)
    {
        this->chase_reset_active = true;
        this->chase_distance_wanted = 1.0;
        this->chase_transition_active = false;
    }
}

bool MapGlobeWalking::advanceChaseCamera(double seconds)
{
    if (!this->chase_reset_active || this->cockpit_camera || !std::isfinite(seconds) || seconds <= 0.0)
        return false;
    const double decay = std::exp(-8.0 * seconds);
    this->driving_yaw *= decay;
    this->driving_pitch *= decay;
    this->chase_distance_scale = 1.0 + (this->chase_distance_scale - 1.0) * decay;
    if (std::abs(this->driving_yaw) < 0.05 && std::abs(this->driving_pitch) < 0.05
        && std::abs(this->chase_distance_scale - 1.0) < 0.001)
    {
        this->driving_yaw = this->driving_pitch = 0.0;
        this->chase_distance_scale = 1.0;
        this->chase_reset_active = false;
    }
    return true;
}

bool MapGlobeWalking::setGroundHeightM(double ground_height_m)
{
    if (this->driving_vehicle || this->boarding_pose || !std::isfinite(ground_height_m)
        || std::abs(ground_height_m - this->ground_height_m) < 0.001)
        return false;
    this->ground_height_m = ground_height_m;
    return true;
}

GeoWgs84Ellipsoid::EcefPositionD MapGlobeWalking::feetPosition() const
{
    return GeoWgs84Ellipsoid::geodeticToEcefD(this->longitude_deg, this->latitude_deg,
                                            this->ground_height_m);
}

bool MapGlobeWalking::setFeetPosition(const GeoWgs84Ellipsoid::EcefPositionD &feet)
{
    if (this->driving_vehicle || !std::isfinite(feet.x) || !std::isfinite(feet.y) || !std::isfinite(feet.z))
        return false;
    double longitude = 0.0, latitude = 0.0, height = 0.0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(feet, &longitude, &latitude, &height)
        || !std::isfinite(longitude) || !std::isfinite(latitude) || !std::isfinite(height))
        return false;
    const GeoWgs84Ellipsoid::EcefPositionD previous = feetPosition();
    if (std::hypot(feet.x - previous.x, feet.y - previous.y, feet.z - previous.z) < 0.0001)
        return false;
    this->longitude_deg = longitude;
    this->latitude_deg = latitude;
    this->ground_height_m = height;
    return true;
}

namespace
{
// Following from slightly above also when looking at the horizon.
constexpr double FollowTiltDeg = 9.0;
constexpr double FollowMinimumHeightM = 0.25;
}

namespace
{
QVector3D cameraMoved(const GeoWgs84Ellipsoid::EcefPositionD &from, const GeoWgs84Ellipsoid::EcefPositionD &to)
{
    return QVector3D(float(to.x - from.x), float(to.y - from.y), float(to.z - from.z));
}
}

void MapGlobeWalking::beginFall(const GeoWgs84Ellipsoid::EcefPositionD &feet, double pivot_m)
{
    const bool outside = chaseCamera() || followCamera();
    const bool driving = this->driving_vehicle;
    const GeoWgs84Ellipsoid::EcefPositionD before = eyePose().eye;
    const double elevation = this->elevation_deg;
    this->driving_vehicle = false;
    this->boarding_pose.reset();
    this->figure_eyes.reset();
    this->jump_requested = false;
    this->wanted_stance = this->taken_stance = MapGlobeStance::Upright;
    this->fall_shown = true;
    setFeetPosition(feet);
    this->fall_pivot_m = pivot_m;
    this->camera_lag.reset();
    if (driving)
    {
        this->crouch_share = 0.0;
        this->current_posture = {};
        this->follow_distance_m = -1.0;
        clearChaseTransition();
        if (outside)
        {
            // As the vehicle was seen; from there to the distance on foot.
            this->elevation_deg = std::clamp(elevation + FollowTiltDeg, -MaxElevationDeg, MaxElevationDeg);
            const double away = double(cameraMoved(followPivot(), before).length());
            this->follow_scale = std::clamp(away / FollowDistanceM, FollowNearestScale, FollowFarthestScale);
        }
    }
    if (outside)
        this->camera_lag = cameraMoved(eyePose().eye, before);
}

void MapGlobeWalking::endFall()
{
    if (!this->fall_pivot_m)
        return;
    const GeoWgs84Ellipsoid::EcefPositionD before = eyePose().eye;
    this->fall_pivot_m.reset();
    this->crouch_share = 0.0;
    this->taken_stance = MapGlobeStance::Prone;
    this->current_posture.settle(MapGlobeStance::Prone);
    this->camera_lag.reset();
    this->camera_lag = cameraMoved(eyePose().eye, before);
}

bool MapGlobeWalking::endFallView()
{
    if (!this->fall_shown || this->fall_pivot_m)
        return false;
    this->fall_shown = false;
    if (!this->outside_view)
        this->follow_distance_m = -1.0;
    return true;
}

bool MapGlobeWalking::setBoardingCamera(const GeoWgs84Ellipsoid::EcefPositionD &eye,
    double heading_deg, double elevation_deg)
{
    double lon = 0.0, lat = 0.0, height = 0.0;
    if (!this->boarding_pose || !std::isfinite(heading_deg)
        || !std::isfinite(elevation_deg) || !std::isfinite(eye.x) || !std::isfinite(eye.y)
        || !std::isfinite(eye.z) || !GeoWgs84Ellipsoid::ecefToGeodetic(eye,&lon,&lat,&height)
        || !std::isfinite(height) || !std::isfinite(lon) || !std::isfinite(lat))
        return false;
    MapGlobeWalking visual(lon,lat,height-EyeHeightM,heading_deg);
    visual.elevation_deg = std::clamp(elevation_deg,-MaxElevationDeg,MaxElevationDeg);
    this->boarding_pose = visual.eyePose();
    return true;
}

bool MapGlobeWalking::setDrivingCamera(const GeoWgs84Ellipsoid::EcefPositionD &eye,
                                       double heading_deg, double elevation_deg)
{
    double lon = 0.0, lat = 0.0, height = 0.0;
    if (!std::isfinite(heading_deg) || !std::isfinite(elevation_deg)
        || !std::isfinite(eye.x) || !std::isfinite(eye.y) || !std::isfinite(eye.z)
        || !GeoWgs84Ellipsoid::ecefToGeodetic(eye, &lon, &lat, &height)
        || !std::isfinite(lon) || !std::isfinite(lat) || !std::isfinite(height))
        return false;
    const GeoWgs84Ellipsoid::EcefPositionD previous = eyePose().eye;
    const double heading = std::remainder(heading_deg, 360.0);
    const double elevation = std::clamp(elevation_deg, -MaxElevationDeg, MaxElevationDeg);
    const bool changed = !this->driving_vehicle
        || std::hypot(eye.x-previous.x, eye.y-previous.y, eye.z-previous.z) > 0.0001
        || std::abs(std::remainder(heading-this->heading_deg,360.0)) > 1e-5
        || std::abs(elevation-this->elevation_deg) > 1e-5;
    this->longitude_deg = lon;
    this->latitude_deg = lat;
    this->ground_height_m = height - this->eye_height_m;
    this->heading_deg = heading;
    this->elevation_deg = elevation;
    this->driving_vehicle = true;
    this->crouch_share = 0.0;
    this->wanted_stance = this->taken_stance = MapGlobeStance::Upright;
    this->current_posture = {};
    this->boarding_pose.reset();
    return changed;
}

double MapGlobeWalking::followDistanceM() const
{
    double distance = followRequestedDistanceM();
    if (this->follow_distance_m >= 0.0)
        distance = std::min(distance + this->follow_beyond_m, this->follow_distance_m);
    else
    {
        // Without an obstacle query at least stay above level ground.
        const double rise = std::sin(qDegreesToRadians(std::clamp(this->elevation_deg - FollowTiltDeg,
                                                                  -MaxElevationDeg, MaxElevationDeg)));
        if (rise > 0.0)
            distance = std::min(distance, (pivotHeightM() - FollowMinimumHeightM) / rise);
    }
    return distance;
}

GeoWgs84Ellipsoid::EcefPositionD MapGlobeWalking::followPivot() const
{
    return GeoWgs84Ellipsoid::geodeticToEcefD(this->longitude_deg, this->latitude_deg, this->ground_height_m + pivotHeightM());
}

QVector3D MapGlobeWalking::followDirection() const
{
    return lookPose(this->elevation_deg - FollowTiltDeg).orientation.rotatedVector(
        QVector3D(-float(followSideM()), 0, -float(followBehindM()))).normalized();
}

bool MapGlobeWalking::resolveFollowDistance(double permitted_m, double seconds,
                                            const std::vector<MapGlobeCameraClearance::Range> &people, double own_m)
{
    using MapGlobeCameraClearance::Range;
    if (!followCamera() || !std::isfinite(permitted_m))
        return false;
    // Nearer than this it would be in the player's back.
    constexpr double NearestM = 0.5;
    // Room needed behind somebody before the camera goes back there, so that
    // it does not jump to and fro.
    constexpr double ReturnM = 0.15;
    // Hosts copy the state back only on a change: compare what is stored, not
    // followDistanceM(), which has a new wheel distance in it already.
    const double stored = this->follow_distance_m;
    const double previous = followDistanceM();
    const double requested = followRequestedDistanceM();
    // On the way to the player's shoulder it is only this far behind.
    const double behind = std::max(0.05, 1.0 - this->eyes_share);
    const double own = this->eyes_share > 0.0 ? 0.0 : own_m;
    std::vector<Range> blocked;
    for (const Range &range : people)
        blocked.push_back({range.from / behind, range.to / behind});
    blocked = MapGlobeCameraClearance::merged(std::move(blocked));

    double target = std::clamp(permitted_m, 0.0, requested);
    // No room behind his own body: over the shoulder.
    if (target < own)
        target = own + (stored >= 0.0 && previous < own ? ReturnM : 0.0) <= permitted_m ? own : 0.0;
    if (const std::optional<Range> inside = MapGlobeCameraClearance::around(blocked, target))
    {
        const bool before = inside->from >= std::max(NearestM, own);
        const bool there = previous >= 0.5 * (inside->from + inside->to) && inside->to <= requested + FollowBeyondM;
        target = inside->to <= permitted_m && (there || !before) ? inside->to : before ? inside->from : 0.0;
    }
    else if (stored >= 0.0)
    {
        for (const Range &range : blocked)
            if (range.from >= std::max(NearestM, own) && previous <= range.from + 1e-6 && target > range.to
                && target < range.to + ReturnM)
                target = range.from;
    }

    if (this->fall_shown && stored >= 0.0 && target < previous)
        // He may be thrown past anything: no cuts.
        this->follow_distance_m = previous + (target - previous) * (1.0 - std::exp(-7.0 * std::max(0.0, seconds)));
    else if (stored < 0.0 || target <= previous || (this->follow_unhindered && target >= requested - 1.0e-9))
        this->follow_distance_m = target;
    else
    {
        const double dt = std::isfinite(seconds) ? std::max(0.0, seconds) : 0.0;
        double distance = previous + (target - previous) * (1.0 - std::exp(-7.0 * dt));
        if (target - distance < 0.001)
            distance = target;
        // Past bodies in one step, never through them.
        if (distance < own && target >= own)
            distance = own;
        if (const std::optional<Range> inside = MapGlobeCameraClearance::around(blocked, distance))
            distance = target >= inside->to ? inside->to : target;
        this->follow_distance_m = distance;
    }
    this->follow_beyond_m = std::max(0.0, this->follow_distance_m - requested);
    this->follow_unhindered = std::abs(this->follow_distance_m - requested) < 1.0e-6;
    return stored < 0.0 || std::abs(this->follow_distance_m - stored) > 1e-6;
}

MapGlobeEyePose MapGlobeWalking::eyePose() const
{
    if (this->boarding_pose)
        return *this->boarding_pose;
    if (!followCamera())
    {
        MapGlobeEyePose pose = headPose();
        if (this->figure_eyes && ownEyes())
            pose.eye = {pose.eye.x + double(this->figure_eyes->x()), pose.eye.y + double(this->figure_eyes->y()),
                        pose.eye.z + double(this->figure_eyes->z())};
        return pose;
    }
    const double distance = followDistanceM();
    // Only where something keeps it nearer than asked for.
    const double from = std::min(FollowShoulderFromM, 0.98 * followRequestedDistanceM());
    const double at = std::min(FollowShoulderAtM, 0.5 * from);
    const double close = std::clamp((from - distance) / (from - at), 0.0, 1.0);
    const double shoulder = std::max(this->eyes_share, close);
    const double behind = 1.0 - shoulder;
    MapGlobeEyePose pose = lookPose(this->elevation_deg - behind * FollowTiltDeg);
    const GeoWgs84Ellipsoid::EcefPositionD pivot = followPivot();
    const QVector3D direction = followDirection();
    pose.eye = {pivot.x - distance * double(direction.x()), pivot.y - distance * double(direction.y()),
                pivot.z - distance * double(direction.z())};
    if (shoulder > 0.0)
    {
        // Aside first, then forward: clear of the head all the way.
        const QVector3D right = pose.orientation.rotatedVector(QVector3D(1, 0, 0));
        const double aside = FollowShoulderAsideM * std::min(1.0, 2.0 * shoulder);
        const GeoWgs84Ellipsoid::EcefPositionD head = headPose().eye;
        pose.eye = {head.x + behind * (pose.eye.x - head.x) + aside * double(right.x()),
                    head.y + behind * (pose.eye.y - head.y) + aside * double(right.y()),
                    head.z + behind * (pose.eye.z - head.z) + aside * double(right.z())};
    }
    if (this->camera_lag)
        pose.eye = {pose.eye.x + double(this->camera_lag->x()), pose.eye.y + double(this->camera_lag->y()),
                    pose.eye.z + double(this->camera_lag->z())};
    pose.behind_player_m = behind * distance * std::cos(qDegreesToRadians(this->elevation_deg - FollowTiltDeg));
    return pose;
}

MapGlobeEyePose MapGlobeWalking::headPose() const
{
    return lookPose(this->elevation_deg);
}

MapGlobeEyePose MapGlobeWalking::lookPose(double elevation_deg) const
{
    const double heading = qDegreesToRadians(this->heading_deg);
    const double elevation = qDegreesToRadians(std::clamp(elevation_deg, -MaxElevationDeg, MaxElevationDeg));
    const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(
        this->longitude_deg, this->latitude_deg, this->ground_height_m);
    const QVector3D right = frame.east * float(std::cos(heading))
        - frame.north * float(std::sin(heading));
    const QVector3D horizontal_forward = frame.north * float(std::cos(heading))
        + frame.east * float(std::sin(heading));
    const QVector3D forward = horizontal_forward * float(std::cos(elevation))
        + frame.up * float(std::sin(elevation));
    const QVector3D up = QVector3D::crossProduct(right, forward).normalized();

    MapGlobeEyePose pose;
    pose.eye = GeoWgs84Ellipsoid::geodeticToEcefD(this->longitude_deg, this->latitude_deg,
                                                this->ground_height_m + this->eye_height_m - eyeDropM());
    pose.orientation = QQuaternion::fromAxes(right.normalized(), up, -forward.normalized()).normalized();
    // MapModel's nominal vertical FoV is 45 degrees; widen it to 70 degrees.
    pose.magnification = std::tan(qDegreesToRadians(22.5)) / std::tan(qDegreesToRadians(35.0));
    pose.ground_walk = true;
    pose.way_east_m = this->driving_vehicle ? this->way_east_m : 0.0;
    pose.way_north_m = this->driving_vehicle ? this->way_north_m : 0.0;
    return pose;
}
