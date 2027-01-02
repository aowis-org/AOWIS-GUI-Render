#ifndef MAP_GLOBE_TERRAIN_PHYSICS_H
#define MAP_GLOBE_TERRAIN_PHYSICS_H

#include "map/render/map_globe_walking.h"
#include "map/render/map_globe_character_ragdoll.h"
#include "map/render/map_globe_companion.h"
#include "map/render/map_globe_stroller.h"
#include "map/render/map_globe_chase_diagnostics.h"
#include "map/render/map_globe_vehicle_boarding.h"

#include <cstddef>
#include <functional>
#include <map>
#include <unordered_map>
#include <memory>
#include <variant>

class MapGlobeSurfacePreparation;
struct MapGlobeEyePose;

// Per-map-view walking physics session. No physics type or build option
// changes the public map-view ABI. All operations run on the map frame thread.
class MapGlobeTerrainPhysics
{
public:
    MapGlobeTerrainPhysics();
    ~MapGlobeTerrainPhysics();
    MapGlobeTerrainPhysics(const MapGlobeTerrainPhysics &) = delete;
    MapGlobeTerrainPhysics &operator=(const MapGlobeTerrainPhysics &) = delete;

    // Call after final retained topology (including GPU fallback) is known.
    // True requests another frame to finish the bounded body build budget.
    // The disabled-physics implementation is a no-op.
    bool sync(const MapGlobeSurfacePreparation &surface, const MapGlobeEyePose &eye);
    // True when this build contains Jolt, independently of terrain readiness.
    static bool enabled();
    // Advance on the host navigation clock, after a successful sync of the
    // retained terrain. No time is accumulated while coverage is incomplete.
    MapGlobeWalkingStep advanceWalking(const MapGlobeSurfacePreparation &surface,
        MapGlobeWalking &walking, double right, double forward, double seconds, bool running);
    // Reconcile nearby dynamic vehicle bodies in the same world as the
    // character. Call before movement; a null bounds value removes all
    // bodies (e.g. asset not rendered). Placement IDs must not be reused.
    void syncVehicleColliders(const MapGlobeSurfacePreparation &surface,
        std::span<const MapGlobeVehiclePlacement> vehicles,
        const std::optional<MapGlobeVehicleBounds> &bounds, const MapGlobeEyePose &eye,
        const aowis::physics::VehicleCollisionShape *rigShape = nullptr,
        const std::optional<MapGlobeVehicleBounds> &motorbikeBounds = {},
        const aowis::physics::VehicleCollisionShape *motorbikeShape = nullptr,
        const std::optional<MapGlobeVehicleBounds> &buggyBounds = {},
        const aowis::physics::VehicleCollisionShape *buggyShape = nullptr,
        const std::optional<MapGlobeVehicleBounds> &desertBuggyBounds = {},
        const aowis::physics::VehicleCollisionShape *desertBuggyShape = nullptr);
    // Publish the full ECEF pose, velocities and wheel state after a physics
    // tick, before the world can be destroyed/rebased. True means a visible
    // chassis or wheel pose changed.
    bool captureVehicleStates(std::span<MapGlobeVehiclePlacement> vehicles);
    // Send normalized drive demand to one active placement (not a raw Jolt
    // handle). Parked on coverage loss or recreation; never queue commands
    // for missing bodies. The host must submit fresh input on resume.
    bool setVehicleDriveInput(std::uint64_t id, aowis::physics::VehicleDriverInput input);
    void parkVehicles();
    void raiseBuriedCompanions(const MapGlobeSurfacePreparation &surface);
    // Board at the closest available front/rear entrance. Exit reserves
    // a safe front landing first, then tries the rear; no instant access.
    bool toggleDriving(const MapGlobeSurfacePreparation &surface, MapGlobeWalking &walking,
                       const MapGlobeVehicleBounds &bounds,
                       bool entranceAvailable = false,
                       std::span<const MapGlobeVehiclePlacement> placements = {},
                       bool rearEntranceAvailable = false);
    // Motorbike mounts from either side without SHERP entrance animation.
    bool toggleMotorbikeDriving(const MapGlobeSurfacePreparation &surface, MapGlobeWalking &walking,
        const MapGlobeVehicleBounds &bounds, std::span<const MapGlobeVehiclePlacement> placements);
    bool toggleSideEntryDriving(const MapGlobeSurfacePreparation &surface, MapGlobeWalking &walking,
        const MapGlobeVehicleBounds &bounds, std::span<const MapGlobeVehiclePlacement> placements,
        MapGlobeVehicleKind kind);
    // The same choice without boarding: is a vehicle of this kind near enough
    // to get in from where the player stands?
    bool vehicleInReach(const MapGlobeWalking &walking, const MapGlobeVehicleBounds &bounds,
        std::span<const MapGlobeVehiclePlacement> placements, MapGlobeVehicleKind kind,
        bool entranceAvailable = false, bool rearEntranceAvailable = false) const;
    bool occupiedMotorbike() const { return drivingVehicle() && this->occupied_kind == MapGlobeVehicleKind::Motorbike; }
    // Either buggy; occupiedKind() tells which.
    bool occupiedBuggy() const { return drivingVehicle() && mapGlobeVehicleIsBuggy(this->occupied_kind); }
    MapGlobeVehicleKind occupiedKind() const { return this->occupied_kind; }
    // The player in the driver's seat: not through his own eyes, nor when the
    // camera had to fall back to the seat.
    bool seatedFigureVisible() const { return drivingVehicle() && this->figure_visible; }
    void hideSeatedFigure() { this->figure_visible = false; }
    std::uint64_t boardingVehicleId() const { return this->boarding ? this->boarding->id : 0; }
    std::optional<MapGlobeBoarding::Sample> boardingSample() const
    {
        if (!this->boarding) return std::nullopt;
        return this->boarding->sample();
    }
    // Asked to leave while still rolling, the driver brakes first. True once,
    // when the vehicle has come to rest: call toggleDriving() again.
    bool readyToLeave()
    {
        const bool ready = this->ready_to_leave;
        this->ready_to_leave = false;
        return ready && this->occupied_vehicle_id != 0 && !this->boarding;
    }
    bool takeBoardingInterrupted()
    {
        const bool interrupted = this->boarding_interrupted;
        this->boarding_interrupted = false;
        return interrupted;
    }
    std::uint64_t occupiedVehicleId() const { return this->occupied_vehicle_id; }
    bool drivingVehicle() const { return this->occupied_vehicle_id != 0; }
    // Other people. Followers go with the player (MapGlobeCompanion): on foot, and
    // in the vehicle as far as it has seats. The rest stays behind when
    // the player drives off and turns up again when that ends. The
    // others are where they were left, also after the walk has ended.
    struct Companion
    {
        enum class Place { Away, OnFoot, Riding };
        // Stand: does not move or turn. Roam: MapGlobeStroller.
        enum class Behaviour { Stand, Roam, Follow };
        // Never used again for another one.
        int id = 0;
        Place place = Place::Away;
        std::size_t seat = 0; // while riding, of mapGlobePassengerSeats()
        GeoWgs84Ellipsoid::EcefPositionD feet;
        bool airborne = false;
        bool crouched = false;
        MapGlobeStance stance = MapGlobeStance::Upright;
        QVector3D ground_normal; // ECEF
        // Counts the times he was placed anew instead of walking there.
        int arrivals = 0;
        QString model; // the host's name for his figure
        QString variant; // and for the clothes that it wears
        Behaviour behaviour = Behaviour::Follow;
        bool carried = false; // see carryCompanion()
        GeoWgs84Ellipsoid::EcefPositionD home; // where he was told to stay
        // What he turns to while standing; the player if he follows.
        std::optional<GeoWgs84Ellipsoid::EcefPositionD> looks_at;
    };
    static constexpr std::size_t MaximumCompanions = 12;
    // One more who follows and turns up near the player; false if there are
    // enough or without physics.
    bool callCompanion(const QString &model = {});
    // One more who stands here. His id, 0 if there are enough or without physics.
    int addCompanion(const QString &model, const GeoWgs84Ellipsoid::EcefPositionD &feet, const QString &variant = {});
    bool setCompanionBehaviour(int id, Companion::Behaviour behaviour);
    // Holds him at a place, without a body, until he is released: there to
    // stand, or to do what he did before.
    bool carryCompanion(int id, const GeoWgs84Ellipsoid::EcefPositionD &feet);
    void releaseCompanion(int id, bool stays);
    // Somebody who was thrown off the motorbike or hit by a vehicle. He falls
    // about, lies there, and gets up: the player when a movement key is pressed
    // after he has come to rest, the others by themselves.
    struct Fallen
    {
        std::vector<aowis::physics::BodyState> parts; // MapGlobeCharacterRagdoll::Part, ECEF
        GeoWgs84Ellipsoid::EcefPositionD feet;        // on the ground below him
        double heading_deg = 0.0;                     // his way up begins lying flat, this way
        std::optional<GeoWgs84Ellipsoid::EcefPositionD> ground; // below his hips, if it is known
        QVector3D ground_normal;
        double rising = -1.0; // 0 to 1 from where he lies to flat on his belly, negative before
        bool may_rise = false;
    };
    static constexpr int Player = 0; // otherwise Companion::id
    const Fallen *fallen(int person) const;
    // How somebody is drawn right now, to fall on from there: his parts with
    // poses in ECEF. Without them he falls as if he had been standing.
    void setFigureParts(std::function<MapGlobeCharacterRagdoll::Parts(int person)> source) { this->figure_parts = std::move(source); }
    // A motorbike lies here that the player could pick up.
    bool lyingMotorbikeInReach(const MapGlobeWalking &walking, std::span<const MapGlobeVehiclePlacement> placements) const
    {
        return nearestLyingMotorbike(walking, placements) != 0;
    }
    // No vehicle where somebody would stand.
    bool personFits(const GeoWgs84Ellipsoid::EcefPositionD &feet) const;
    bool dismissCompanion(int id);
    // Whom the player stands close to and looks at, 0 for nobody.
    int companionInReach(const MapGlobeWalking &walking) const;
    // Whom the player talks to: he stops and turns to him. 0 for nobody.
    void attendCompanion(int id) { this->attended_companion = id; }
    // The one called last; false if there is none.
    bool dismissCompanion();
    void dismissCompanions();
    const std::vector<Companion> &companions() const { return this->player_companions; }
    // The walking player jumps or falls, as of the last step.
    bool playerAirborne() const { return this->player_airborne; }
    // Standing, he bends his knees for a moment before he jumps: 0 to 1, about to take off.
    double playerJumpPreparation() const;
    // Of the ground below him, a unit vector in ECEF; null before the first step.
    QVector3D playerGroundNormal() const { return this->player_ground_normal; }
    void clearVehicleColliders();
    std::size_t vehicleColliderCount() const;
    void reset();
    std::size_t bodyCount() const;
    // True only when the complete reserved footprint has colliders and
    // any expected native DEM has replaced temporary stand-ins.
    bool coverageReady() const { return this->coverage_ready; }
    const MapGlobeChaseDiagnostics &chaseDiagnostics() const { return this->chase_diagnostics; }

private:
    struct BoardingSession
    {
        using AnyPath = std::variant<MapGlobeBoarding::Path, MapGlobeBoarding::RearPath,
                                     MapGlobeBoarding::ExitPath>;
        std::uint64_t id;
        MapGlobeVehicleBounds bounds;
        AnyPath path;
        aowis::physics::BodyState initial_ecef;
        double elapsed = 0.0;
        aowis::physics::Vector reserved_feet_ecef{};
        bool exiting() const { return std::holds_alternative<MapGlobeBoarding::ExitPath>(this->path); }
        double duration() const
        {
            return std::visit([]<typename BoardingPath>(const BoardingPath &p) { return p.duration(); },this->path);
        }
        MapGlobeBoarding::Sample sample() const
        {
            return std::visit([this]<typename BoardingPath>(const BoardingPath &p) { return p.sample(this->elapsed); },this->path);
        }
    };
    struct Reachable
    {
        std::uint64_t id = 0;
        bool rear = false;
    };
    std::optional<Reachable> nearestSherp(const MapGlobeWalking &walking, const MapGlobeVehicleBounds &bounds,
        std::span<const MapGlobeVehiclePlacement> placements, bool entranceAvailable, bool rearEntranceAvailable) const;
    std::optional<Reachable> nearestSideEntry(const MapGlobeWalking &walking, const MapGlobeVehicleBounds &bounds,
        std::span<const MapGlobeVehiclePlacement> placements, MapGlobeVehicleKind kind) const;
    void cancelBoarding(MapGlobeWalking &walking, bool interrupted);
    struct Fall
    {
        Fallen shown;
        std::uint64_t ragdoll = 0; // of the physics world, 0 once he gets up
        double seconds = 0.0;
        double still_seconds = 0.0;
        bool released = false; // no movement key since he may get up
        aowis::physics::Vector middle; // of the hips, ECEF, followed calmly
        double low_m = 0.0;            // the lowest part of him below that
    };
    std::map<int, Fall> falls;
    std::function<MapGlobeCharacterRagdoll::Parts(int)> figure_parts;
    bool beginFall(int person, const aowis::physics::Vector &feet_ecef, double heading_deg,
                   const aowis::physics::Vector &velocity, std::uint64_t through);
    // True once he lies flat and is as anybody on his belly.
    bool advanceFall(Fall &fall, const MapGlobeSurfacePreparation &surface, bool rise, double seconds);
    void readFall(Fall &fall, double seconds);
    void fallFromVehicle(MapGlobeWalking &walking);
    void knockOver(MapGlobeWalking &walking);
    MapGlobeWalkingStep advancePlayerFall(const MapGlobeSurfacePreparation &surface, MapGlobeWalking &walking, bool keys, double seconds);
    bool advanceCompanionFall(std::size_t index, const MapGlobeSurfacePreparation &surface, double seconds);
    bool followPlayer(MapGlobeWalking &walking, const aowis::physics::Vector &feet, double seconds);
    std::uint64_t nearestLyingMotorbike(const MapGlobeWalking &walking, std::span<const MapGlobeVehiclePlacement> placements) const;
    bool pickUpMotorbike(const MapGlobeSurfacePreparation &surface, std::uint64_t id, const MapGlobeVehicleBounds &bounds);
    MapGlobeWalkingStep advancePlayer(const MapGlobeSurfacePreparation &surface, MapGlobeWalking &walking,
                                      double right, double forward, double seconds, bool running);
    // Before and after the physics step that moves them and the player.
    void steerCompanions(const MapGlobeSurfacePreparation &surface, const MapGlobeWalking &walking, double seconds);
    void followCompanions();
    void steerCompanion(std::size_t index, const MapGlobeSurfacePreparation &surface, const MapGlobeWalking &walking,
                        double seconds);
    bool placeCompanion(std::size_t index, const MapGlobeSurfacePreparation &surface, const MapGlobeWalking &walking);
    void removeCompanionBody(int id);
    void steerResident(std::size_t index, const MapGlobeSurfacePreparation &surface, const MapGlobeWalking &walking,
                       double seconds);
    int attended_companion = 0;
    struct CompanionMind
    {
        MapGlobeCompanion mind;
        MapGlobeStroller stroller;
        double distance_m = 2.4; // where he turns up next
    };
    std::vector<Companion> player_companions;
    std::vector<CompanionMind> companion_minds; // of the same ones
    int next_companion_id = 1;
    MapGlobeWalkingStep advanceBoarding(MapGlobeWalking &walking, double seconds);
    std::optional<BoardingSession> boarding;
    bool boarding_interrupted = false;
    static constexpr double LeavingSeconds = 3.0;
    double leaving_seconds = 0.0; // left to come to rest, 0: not leaving
    bool ready_to_leave = false;
    struct Impl;
    std::unique_ptr<Impl> impl;
    bool initialization_failed = false;
    bool coverage_ready = false;
    // Keep the published player position across a physics-frame rebase.
    bool walking_started = false;
    bool player_airborne = false;
    double player_jump_in_s = 0.0; // 0 if he is not about to jump
    QVector3D player_ground_normal;
    // Keep occupancy across a local physics-frame rebuild, not across
    // a walk-mode reset. IDs refer to the stable Render placements.
    std::uint64_t occupied_vehicle_id = 0;
    // How high a vehicle's middle was above the drawn ground, by id.
    std::unordered_map<std::uint64_t, double> vehicle_clearances;
    bool vehicles_on_smooth = false;
    MapGlobeVehicleBounds occupied_bounds{};
    MapGlobeVehicleKind occupied_kind = MapGlobeVehicleKind::Sherp;
    bool figure_visible = false;
    MapGlobeChaseDiagnostics chase_diagnostics;
};

#endif // MAP_GLOBE_TERRAIN_PHYSICS_H
