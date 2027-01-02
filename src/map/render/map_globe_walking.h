#ifndef MAP_GLOBE_WALKING_H
#define MAP_GLOBE_WALKING_H

#include "map/render/map_globe_camera_clearance.h"
#include "map/render/map_globe_picking.h"
#include "map/render/map_globe_posture.h"
#include "map/render/map_globe_walking_motion.h"

#include <cmath>

// Distinguish a build without physics from an enabled simulation waiting
// for collision coverage. Waiting must never fall back to kinematic motion.
enum class MapGlobeWalkingStep { Unavailable, Waiting, Unchanged, Moved };

// Transient walking state, independent of input devices, project data and
// rendering APIs. Height is the current feet position, not a terrain query
// when a physics controller is active.
class MapGlobeWalking
{
public:
    static constexpr double EyeHeightM = 1.7;
    static constexpr double LowestEyesM = 0.5, HighestEyesM = 3.0;
    static constexpr double WalkSpeedMps = MapGlobeWalkingMotion::WalkSpeedMps;
    static constexpr double RunSpeedMps = MapGlobeWalkingMotion::RunSpeedMps;
    static constexpr double MaxElevationDeg = 89.0;

    MapGlobeWalking(double longitude_deg, double latitude_deg,
                    double ground_height_m, double heading_deg);

    double longitudeDeg() const { return this->longitude_deg; }
    double latitudeDeg() const { return this->latitude_deg; }
    double groundHeightM() const { return this->ground_height_m; }
    // Of somebody standing, above his feet. His figure is as much larger or smaller;
    // the room that he needs and his speed stay.
    void setEyeHeightM(double metres);
    double eyeHeightM() const { return this->eye_height_m; }
    double figureScale() const { return this->eye_height_m / EyeHeightM; }
    double headingDeg() const { return this->heading_deg; }
    double elevationDeg() const { return this->elevation_deg; }

    // Right and forward in the horizontal plane, independent of look pitch.
    // Normalize diagonals, integrate actual metres along WGS84.
    bool move(double right, double forward, double seconds, bool running);
    bool look(double heading_delta_deg, double elevation_delta_deg);
    bool setGroundHeightM(double ground_height_m);

    // Adopt the actual simulated feet position without changing mouse-look.
    // Returns true only for a valid position changed by at least 0.1 mm.
    bool setFeetPosition(const GeoWgs84Ellipsoid::EcefPositionD &feet);
    GeoWgs84Ellipsoid::EcefPositionD feetPosition() const;

    // During front entry/exit the visual head is independent of the
    // reserved grounded character. Physics owns the transient override.
    bool boardingVehicle() const { return this->boarding_pose.has_value(); }
    void beginBoardingCamera() { if (!this->driving_vehicle && !this->boarding_pose) this->boarding_pose = headPose(); }
    void beginExitCamera() { if (this->driving_vehicle && !this->boarding_pose) this->boarding_pose = eyePose(); }
    bool setBoardingCamera(const GeoWgs84Ellipsoid::EcefPositionD &eye,
        double heading_deg, double elevation_deg);
    void clearBoardingCamera() { this->boarding_pose.reset(); }

    // During driving the state describes the vehicle camera, not a physical
    // character capsule. The renderer is authoritative for camera heading
    // and position; exiting installs a fresh ordinary walking state.
    bool setDrivingCamera(const GeoWgs84Ellipsoid::EcefPositionD &eye,
                          double heading_deg, double elevation_deg);
    bool cockpitCamera() const { return this->cockpit_camera; }
    double drivingYaw() const { return this->driving_yaw; }
    double drivingPitch() const { return this->driving_pitch; }
    double chaseDistanceScale() const { return this->chase_distance_scale; }
    // How close the wheel may get to the vehicle that is driven.
    void setChaseNearestScale(double scale)
    {
        this->chase_nearest_scale = std::min(scale, 1.0);
        this->chase_distance_scale = std::max(this->chase_distance_scale, this->chase_nearest_scale);
        this->chase_distance_wanted = std::max(this->chase_distance_wanted, this->chase_nearest_scale);
    }
    void setChaseDefaultAngle(double degrees) { this->chase_default_angle = degrees; }
    double chaseRecoveryAngle(double required, double seconds) const;
    void setChaseCorrection(double degrees) { this->chase_correction = degrees; }
    double resolveChaseDistance(double permitted, double seconds);
    double chaseEmergencyYaw() const { return this->chase_emergency_yaw; }
    void holdChaseEmergency(double yaw) { this->chase_emergency_yaw = yaw; this->chase_clear_seconds = 0.0; }
    bool releaseChaseEmergency(double seconds);
    bool chaseTransitionNeeded(double emergency_yaw) const {
        return this->chase_exterior && (this->chase_transition_active ||
            this->chase_published_emergency_yaw != emergency_yaw);
    }
    void recordChaseExterior(double emergency_yaw, bool transitioning) {
        this->chase_exterior = true;
        this->chase_published_emergency_yaw = emergency_yaw;
        this->chase_transition_active = transitioning;
    }
    void clearChaseTransition() {
        this->chase_exterior = false;
        this->chase_published_emergency_yaw = 0.0;
        this->chase_transition_active = false;
    }
    bool chaseStateChanged(const MapGlobeWalking &previous) const;
    void zoomChaseCamera(double steps);
    // The camera glides to what the wheel asks for. The host calls this in every
    // frame, before the physics. True while something changes.
    bool advanceCamera(double seconds);
    void resetChaseCamera();
    bool advanceChaseCamera(double seconds);
    void toggleDrivingCamera() {
        if (!this->driving_vehicle || this->boarding_pose) return;
        this->cockpit_camera = !this->cockpit_camera;
        this->outside_view = !this->cockpit_camera;
        this->driving_yaw = this->driving_pitch = 0.0;
        this->chase_reset_active = false;
        this->chase_actual_distance = -1.0;
        this->chase_correction = 0.0;
        this->chase_emergency_yaw = 0.0;
        this->chase_clear_seconds = 0.0;
        clearChaseTransition();
    }
    // The player's choice between looking through the eyes and following from
    // behind. Kept on entering and leaving vehicles.
    bool outsideView() const { return this->outside_view; }
    void setOutsideView(bool outside) { this->outside_view = outside; }
    // The same for a player on foot.
    void toggleWalkingCamera() {
        if (this->driving_vehicle || this->boarding_pose) return;
        this->outside_view = !this->outside_view;
        this->follow_distance_m = -1.0;
    }
    bool followCamera() const
    {
        return (this->outside_view || this->fall_shown) && !this->driving_vehicle && !this->boarding_pose;
    }
    // Thrown off a vehicle or knocked over: always seen from outside, until he
    // stands again. The camera stays where it is at first, keeps its direction and
    // looks at a point this far above the feet.
    void beginFall(const GeoWgs84Ellipsoid::EcefPositionD &feet, double pivot_m);
    void setFallPivotM(double pivot_m) { if (this->fall_pivot_m) this->fall_pivot_m = pivot_m; }
    bool falling() const { return this->fall_pivot_m.has_value(); }
    // Lies flat on the ground now and gets up from there.
    void endFall();
    // From the beginning until he stands.
    bool fallView() const { return this->fall_shown; }
    // Back to the camera that the player chose.
    bool endFallView();
    // Always, however close the camera is: it then passes the figure at
    // the shoulder instead of going through it.
    bool playerFigureVisible() const { return followCamera(); }
    // Zooming in from behind would show the player's back: the camera goes
    // forward to the shoulder, from 0 behind to 1 there. No effect elsewhere.
    void setEyesShare(double share) { this->eyes_share = std::clamp(share, 0.0, 1.0); }
    static constexpr double FollowDistanceM = 3.4;
    // Mouse wheel: 0.38 to 60 m behind on foot, up to 12 times as far as usual in a vehicle.
    static constexpr double FollowNearestScale = 0.38 / FollowDistanceM;
    static constexpr double FollowFarthestScale = 60.0 / FollowDistanceM;
    static constexpr double ChaseFarthestScale = 12.0;
    // Coming close it moves over to the player's right by itself, up to this far,
    // and is there as near as it can be without being in the figure.
    static constexpr double FollowAsideM = 0.34;
    static constexpr double FollowAsideFromM = 1.9;
    static constexpr double FollowAsideAtM = 0.6;
    static constexpr double FollowPivotHeightM = 1.50;
    static constexpr double FollowPivotLowestM = 0.35;
    static constexpr double FollowPivotHighestM = 2.40;
    // Nearer than the first distance the camera moves beside the head, where
    // it is at the second one.
    static constexpr double FollowShoulderFromM = 0.8;
    static constexpr double FollowShoulderAtM = 0.4;
    static constexpr double FollowShoulderAsideM = 0.32;
    // The camera looks at the pivot between the player's shoulders. Distance
    // without obstacles, and as limited by the last query for obstacles.
    double followRequestedDistanceM() const { return std::hypot(followBehindM(), followSideM()); }
    double followDistanceM() const;
    GeoWgs84Ellipsoid::EcefPositionD followPivot() const;
    // Direction from the camera to the pivot, a unit vector in ECEF. The camera
    // looks past the pivot if it stands to its right or left.
    QVector3D followDirection() const;
    // In at once, out again smoothly. Never at a distance in `people`; the
    // player's own body reaches up to own_m. Then the camera may be somewhat
    // farther away than requested. True if it moved.
    static constexpr double FollowBeyondM = 0.8;
    bool resolveFollowDistance(double permitted_m, double seconds,
                               const std::vector<MapGlobeCameraClearance::Range> &people = {}, double own_m = 0.0);
    void raiseFollowPivot(double steps);
    // Moves the camera to the right or left. From then on it stays this many metres
    // aside until it is reset: the wheel moves it straight forwards and back, as
    // it looks. Only where the player would leave the picture it comes closer.
    void shiftFollowCamera(double steps);
    static constexpr double FollowSideMost = 1.0; // metres aside per metre behind
    // Held by the driver; has no effect on foot.
    void setHandbrake(bool pulled) { this->handbrake_pulled = pulled; }
    bool handbrake() const { return this->handbrake_pulled && this->driving_vehicle; }
    // Following the vehicle from outside, not looking out of it.
    bool chaseCamera() const { return this->driving_vehicle && !this->cockpit_camera && !this->boarding_pose; }
    void requestJump() { if (!this->driving_vehicle && !this->boarding_pose) this->jump_requested = true; }
    bool takeJumpRequest() { const bool requested = this->jump_requested; this->jump_requested = false; return requested; }
    bool drivingVehicle() const { return this->driving_vehicle; }
    // Held by the player on foot; stands up again when released and there is
    // room. The share goes from 0 upright to 1 crouched.
    static constexpr double CrouchEyeDropM = 0.55;
    static constexpr double StandingHeightM = 1.8;
    static constexpr double CrouchingHeightM = 1.25;
    void setCrouch(bool held) { this->crouch_held = held; }
    bool crouchHeld() const { return this->crouch_held && !this->driving_vehicle && !this->boarding_pose; }
    double crouchShare() const { return this->crouch_share; }
    bool advanceCrouch(bool down, double seconds);
    // Chosen by the player on foot, not held. Whoever has no room to get up stays
    // down: the physics hands the stance that fits to advancePosture().
    static constexpr double AllFoursHeightM = 0.90;
    static constexpr double ProneHeightM = 0.72;
    static constexpr double AllFoursEyeDropM = 0.95;
    static constexpr double ProneEyeDropM = 1.27;
    void setStance(MapGlobeStance stance) { this->wanted_stance = stance; }
    MapGlobeStance stance() const
    {
        return this->driving_vehicle || this->boarding_pose ? MapGlobeStance::Upright : this->wanted_stance;
    }
    MapGlobeStance takenStance() const { return this->taken_stance; }
    const MapGlobePosture &posture() const { return this->current_posture; }
    bool advancePosture(MapGlobeStance taken, double seconds);
    // Offset walked with these keys, slower while crouching or crawling.
    std::optional<MapGlobeWalkingMotion::Offset> stride(double right, double forward, double seconds, bool running) const;

    // What is drawn: from the eyes, from behind, or the boarding animation.
    MapGlobeEyePose eyePose() const;
    // While driving: MapGlobeEyePose::way_east_m and way_north_m.
    void setWayAhead(double east_m, double north_m) { this->way_east_m = east_m; this->way_north_m = north_m; }
    // Looking out of the visible figure instead of from the usual height: from
    // there to its eyes [m, ECEF]. No effect on the other cameras.
    void setFigureEyes(const std::optional<QVector3D> &offset) { this->figure_eyes = offset; }
    const std::optional<QVector3D> &figureEyes() const { return this->figure_eyes; }
    // On foot or in the driver's seat, not seen from outside.
    bool ownEyes() const { return !this->boarding_pose && !followCamera() && !chaseCamera(); }
    // From the walker's eyes, whichever camera is chosen.
    MapGlobeEyePose headPose() const;

private:
    MapGlobeEyePose lookPose(double elevation_deg) const;
    // How far the eyes are below those of somebody standing.
    double eyeDropM() const;
    double pivotHeightM() const;
    double longitude_deg;
    double latitude_deg;
    double ground_height_m;
    double heading_deg;
    double elevation_deg = 0.0;
    double eye_height_m = EyeHeightM;
    bool jump_requested = false;
    bool outside_view = false;
    bool fall_shown = false;
    std::optional<double> fall_pivot_m;
    // From where the camera should be to where it still is; fades away.
    std::optional<QVector3D> camera_lag;
    double follow_scale = 1.0;
    double follow_scale_wanted = 1.0;
    double eyes_share = 0.0;
    double follow_distance_m = -1.0; // negative: no obstacle query yet
    double follow_beyond_m = 0.0;
    double follow_pivot_offset_m = 0.0;
    double follow_pivot_offset_wanted_m = 0.0;
    double followBehindM() const { return FollowDistanceM * this->follow_scale; }
    // Metres to the right: by itself, and what the player chose.
    double followSideByItselfM() const;
    double followSideM() const;
    bool follow_side_chosen = false;
    double follow_side = 0.0;
    double follow_side_wanted = 0.0;
    bool follow_unhindered = false;
    bool handbrake_pulled = false;
    bool crouch_held = false;
    double crouch_share = 0.0;
    MapGlobeStance wanted_stance = MapGlobeStance::Upright;
    MapGlobeStance taken_stance = MapGlobeStance::Upright;
    MapGlobePosture current_posture;
    std::optional<MapGlobeEyePose> boarding_pose;
    std::optional<QVector3D> figure_eyes;
    bool driving_vehicle = false;
    double way_east_m = 0.0;
    double way_north_m = 0.0;
    bool cockpit_camera = false;
    double driving_yaw = 0.0;
    double driving_pitch = 0.0;
    double chase_distance_scale = 1.0;
    double chase_distance_wanted = 1.0;
    double chase_default_angle = 0.0;
    double chase_nearest_scale = 0.65;
    double chase_actual_distance = -1.0;
    double chase_correction = 0.0;
    double chase_emergency_yaw = 0.0;
    double chase_clear_seconds = 0.0;
    bool chase_reset_active = false;
    bool chase_exterior = false;
    bool chase_transition_active = false;
    double chase_published_emergency_yaw = 0.0;
};

#endif // MAP_GLOBE_WALKING_H
