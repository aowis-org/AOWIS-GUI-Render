#include "geo/geo_wgs84_ellipsoid.h"
#include "map/core/map_model.h"
#include "map/render/map_globe_walk_transition.h"
#include "map/render/map_globe_camera.h"
#include "map/render/map_globe_surface_preparation.h"
#include "map/render/map_globe_terrain_body_cache.h"
#include "map/render/map_globe_terrain_physics.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

// A whole ride that ends at an obstacle, and somebody who is run over, as the
// map view plays it.
namespace
{
int failures = 0;
void check(bool ok, const char *what)
{
    if (ok)
        return;
    std::fprintf(stderr, "FAIL: %s\n", what);
    ++failures;
}

constexpr double Frame = 1.0 / 60.0;
constexpr double Lon = 8.6821, Lat = 50.1109;
const MapGlobeVehicleBounds SherpBounds{{-1.2, 0, -1.7}, {1.2, 2.3, 1.7}};
const MapGlobeVehicleBounds BikeBounds{{-.45, 0, -1.15}, {.45, 1.51, 1.15}};

aowis::physics::VehicleCollisionShape bikeShape()
{
    aowis::physics::VehicleCollisionShape bike;
    bike.motorcycle = true;
    bike.chassisCenter = {0, .025, .053};
    bike.chassisHalfExtent = {.30, .37, .62};
    bike.wheels[0] = {{0, -.391, -.792}, .363, .09};
    bike.wheels[1] = {{0, -.407, .808}, .347, .125};
    bike.characterBoxes = {{{0, .465, -.35}, {.45, .09, .13}, 0}, {{0, .605, -.53}, {.20, .15, .09}, 0}};
    return bike;
}

double away(const GeoWgs84Ellipsoid::EcefPositionD &a, const GeoWgs84Ellipsoid::EcefPositionD &b)
{
    return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

struct Session
{
    MapModel model;
    MapGlobeSurfacePreparation surface{&this->model};
    MapGlobeTerrainPhysics physics;
    std::vector<MapGlobeVehiclePlacement> vehicles;
    aowis::physics::VehicleCollisionShape bike = bikeShape();
    MapGlobeWalking walking;
    // Of the camera in one frame [m, degrees].
    double farthest_jump = 0.0, farthest_turn = 0.0;

    explicit Session(double heading) : walking(Lon, Lat, 0.05, heading)
    {
        const QSize viewport(1280, 720);
        this->model.setCenter(Lon, Lat);
        this->model.setViewMode(MapViewMode::Globe, viewport);
        this->model.setViewGlobeDistanceM(5000.0);
        this->model.setGlobeEyePose(this->walking.eyePose());
        this->surface.setRenderOriginEcef(this->walking.feetPosition());
        this->surface.prepareVisibleWindow(viewport);
    }
    void place(std::uint64_t id, MapGlobeVehicleKind kind, double east, double north, double heading)
    {
        double lon = 0, lat = 0;
        GeoWgs84Ellipsoid::offsetGeodetic(Lon, Lat, east, north, &lon, &lat);
        MapGlobeVehiclePlacement vehicle{id, lon, lat, 0, heading};
        vehicle.kind = kind;
        this->vehicles.push_back(vehicle);
    }
    MapGlobeWalkingStep frame(double right, double forward, bool running = false)
    {
        const MapGlobeEyePose eye = this->walking.eyePose();
        for (int i = 0; i < 64 && this->physics.sync(this->surface, eye); ++i)
            continue;
        this->physics.syncVehicleColliders(this->surface, this->vehicles, SherpBounds, eye, nullptr, BikeBounds, &this->bike);
        this->walking.advanceCamera(Frame);
        const MapGlobeWalkingStep step = this->physics.advanceWalking(this->surface, this->walking, right, forward, Frame, running);
        this->physics.captureVehicleStates(this->vehicles);
        const MapGlobeEyePose now = this->walking.eyePose();
        this->farthest_jump = std::max(this->farthest_jump, away(eye.eye, now.eye));
        const QVector3D before = eye.orientation.rotatedVector(QVector3D(0, 0, -1)), after = now.orientation.rotatedVector(QVector3D(0, 0, -1));
        this->farthest_turn = std::max(this->farthest_turn, std::acos(std::min(1.0, double(QVector3D::dotProduct(before, after)))) * 57.2957795);
        return step;
    }
    void run(double seconds, double right = 0, double forward = 0)
    {
        for (int i = 0; i < int(std::lround(seconds / Frame)); ++i)
            frame(right, forward);
    }
    const MapGlobeTerrainPhysics::Fallen *fallen() const { return this->physics.fallen(MapGlobeTerrainPhysics::Player); }
    bool mount() { return this->physics.toggleMotorbikeDriving(this->surface, this->walking, BikeBounds, this->vehicles); }
};

void ride(bool outside)
{
    Session session(0.0);
    session.place(1, MapGlobeVehicleKind::Motorbike, 1.2, 0.2, 0.0);
    session.place(2, MapGlobeVehicleKind::Sherp, 1.2, 45.0, 90.0);
    session.walking.setOutsideView(outside);
    session.run(2.5);
    check(session.mount() && session.walking.drivingVehicle(), "on the motorbike");
    session.run(0.5);
    for (int i = 0; i < 900 && !session.fallen(); ++i)
    {
        session.farthest_jump = session.farthest_turn = 0.0;
        session.frame(0, 1);
    }
    check(session.fallen() != nullptr, "the ride ends at the obstacle");
    check(!session.walking.drivingVehicle() && !session.physics.drivingVehicle() && session.walking.falling(), "thrown off");
    check(session.walking.followCamera(), "seen from outside");
    if (outside)
        check(session.farthest_jump < 0.7 && session.farthest_turn < 1.0, "the camera stays where it was");
    const double heading = session.walking.headingDeg();
    session.farthest_jump = session.farthest_turn = 0.0;
    // The key is still held.
    session.run(6.5, 0, 1);
    std::printf("fall: camera %.2f m and %.2f degrees per frame at most\n", session.farthest_jump, session.farthest_turn);
    check(session.farthest_jump < 0.7 && session.farthest_turn < 1.0, "a calm camera");
    check(session.walking.headingDeg() == heading, "that keeps its direction");
    check(session.fallen() && session.fallen()->may_rise && session.fallen()->rising < 0.0, "a key held since before does not count");
    session.run(3.0);
    check(session.fallen() && session.fallen()->rising < 0.0, "stays down without a key");
    session.farthest_jump = session.farthest_turn = 0.0;
    session.frame(0, 1);
    check(session.fallen() && session.fallen()->rising >= 0.0, "a movement key gets him up");
    session.run(1.2);
    check(!session.fallen() && !session.walking.falling() && session.walking.posture().low() > 0.0, "first flat, then on his knees");
    for (int i = 0; i < 300 && session.walking.posture().low() > 0.02; ++i)
        session.frame(0, 0);
    std::printf("getting up: camera %.2f m and %.2f degrees per frame at most\n", session.farthest_jump, session.farthest_turn);
    if (outside)
        check(session.farthest_jump < 0.2 && session.farthest_turn < 1.0, "calm on the way up as well");
    session.run(0.2);
    check(session.walking.posture().low() < 0.01 && session.walking.followCamera() == outside, "stands, seen as before");
    check(std::abs(session.walking.groundHeightM()) < 0.15, "on the ground");

    // The bike.
    check(session.vehicles[0].fallen, "the motorbike lies there");
    const GeoWgs84Ellipsoid::EcefPositionD at{session.vehicles[0].physical_state->center.x, session.vehicles[0].physical_state->center.y,
                                              session.vehicles[0].physical_state->center.z};
    for (int i = 0; i < 1500 && !session.physics.lyingMotorbikeInReach(session.walking, session.vehicles); ++i)
    {
        const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(session.walking.longitudeDeg(), session.walking.latitudeDeg(), 0);
        const GeoWgs84Ellipsoid::EcefPositionD feet = session.walking.feetPosition();
        const QVector3D way(float(at.x - feet.x), float(at.y - feet.y), float(at.z - feet.z));
        const double wanted = std::atan2(QVector3D::dotProduct(way, frame.east), QVector3D::dotProduct(way, frame.north)) * 57.2957795;
        session.walking.look(std::remainder(wanted - session.walking.headingDeg(), 360.0), 0);
        session.frame(0, 1);
    }
    check(session.physics.vehicleInReach(session.walking, BikeBounds, session.vehicles, MapGlobeVehicleKind::Motorbike), "in reach");
    check(session.mount() && !session.walking.drivingVehicle(), "the first click picks it up");
    session.run(0.3);
    check(!session.physics.vehicleInReach(session.walking, BikeBounds, session.vehicles, MapGlobeVehicleKind::Motorbike), "not while it is on its way");
    session.run(2.5);
    check(!session.vehicles[0].fallen, "it stands");
    // One gets on from the side: if it lay the other way round, he steps round it first.
    for (int i = 0; i < 300 && !session.physics.vehicleInReach(session.walking, BikeBounds, session.vehicles, MapGlobeVehicleKind::Motorbike); ++i)
        session.frame(1, 0.3);
    session.run(0.5);
    check(session.mount() && session.walking.drivingVehicle(), "the second one gets on");
}

// Far and fast: the local physics world is built anew on the way.
void rideFar()
{
    Session session(0.0);
    session.place(1, MapGlobeVehicleKind::Motorbike, 1.2, 0.2, 0.0);
    session.walking.setOutsideView(true);
    session.run(2.5);
    check(session.mount(), "on the motorbike");
    const GeoWgs84Ellipsoid::EcefPositionD from = session.walking.feetPosition();
    GeoWgs84Ellipsoid::EcefPositionD origin = from;
    int waits = 0, waiting = 0, longest = 0;
    double fastest = 0.0, slowest = 1.0e9, ahead = 0.0;
    for (int i = 0; i < 60 * 75; ++i)
    {
        waiting = session.frame(0, 1, true) == MapGlobeWalkingStep::Waiting ? waiting + 1 : 0;
        waits += waiting > 0;
        longest = std::max(longest, waiting);
        const aowis::physics::Vector &v = session.vehicles[0].physical_state->linearVelocity;
        const double speed = std::hypot(v.x, v.y, v.z);
        fastest = std::max(fastest, speed);
        if (i > 60 * 20)
            slowest = std::min(slowest, speed);
        const MapGlobeEyePose eye = session.walking.eyePose();
        ahead = std::max(ahead, std::hypot(eye.way_east_m, eye.way_north_m));
        // As the map does: a new origin only after a good while.
        if (away(eye.eye, origin) > 1000.0)
            session.surface.setRenderOriginEcef(origin = eye.eye);
        session.model.setGlobeEyePose(eye);
        session.surface.prepareVisibleWindow(QSize(1280, 720));
    }
    std::printf("far: %.0f m, %.0f to %.0f km/h once it is fast, %d frames waited, %d in a row\n", away(from, session.walking.feetPosition()),
                slowest * 3.6, fastest * 3.6, waits, longest);
    check(!session.fallen() && session.physics.drivingVehicle(), "still on it");
    check(away(from, session.walking.feetPosition()) > 2500.0 && fastest * 3.6 > 155.0 && fastest * 3.6 < 166.0, "about 160 km/h");
    check(slowest > 0.9 * fastest, "nothing slows it down on the way");
    check(ahead > 290.0 && ahead < 351.0, "the ground ahead is asked for early");
}

// Walking begins below the camera while it still comes down, as a host does it: W is held
// from the start, and the view turns on the way.
void comeDown(double from_m)
{
    const QSize viewport(1280, 720);
    Session session(0.0);
    session.model.setGlobeEyePose(std::nullopt);
    session.model.setViewGlobeFocusAnchor(Lon, Lat, 0.0, 30.0, 50.0, from_m, 0.0, viewport);
    MapGlobeCamera camera;
    camera.setViewportSize(viewport);
    camera.syncFromMapModel(session.model);
    MapGlobeWalkTransition flight{camera.orbitEyePose(), session.walking.eyePose(), camera.orbitDistanceM()};
    const GeoWgs84Ellipsoid::EcefPositionD start = session.walking.feetPosition();
    double controls = -1.0, walks = -1.0, arrives = -1.0, lowest = 1.0e9, apart = flight.lengthM();
    MapGlobeEyePose last = flight.pose();
    for (int i = 0; i < 60 * 8 && arrives < 0.0; ++i)
    {
        const double now = i * Frame;
        flight.walk = session.walking.eyePose();
        const bool complete = flight.advance(Frame);
        if (controls < 0.0 && (complete || flight.nearGround()))
            controls = now;
        const MapGlobeEyePose shown = complete ? session.walking.eyePose() : flight.pose();
        if (controls < 0.0)
            session.model.setGlobeEyePose(shown);
        else
        {
            session.model.setGlobeEyePose(session.walking.eyePose());
            session.model.setGlobeFlightPose(complete ? std::optional<MapGlobeEyePose>() : shown);
        }
        camera.syncFromMapModel(session.model);
        camera.updateRenderOrigin();
        session.surface.setRenderOriginEcef(camera.renderOriginEcef());
        session.surface.prepareVisibleWindow(viewport);
        session.walking.look(0.5, 0.0);
        if (controls >= 0.0)
            session.frame(0, 1);
        if (walks < 0.0 && away(start, session.walking.feetPosition()) > 0.3)
            walks = now;
        // Never back up, and never through the ground.
        const double distance = away(shown.eye, session.walking.eyePose().eye);
        check(distance < apart + 0.2, "the camera only comes closer");
        apart = distance;
        check(away(last.eye, shown.eye) < 0.12 * from_m + 1.0, "without a jump");
        last = shown;
        double lon = 0.0, lat = 0.0, height = 0.0;
        GeoWgs84Ellipsoid::ecefToGeodetic(session.walking.feetPosition(), &lon, &lat, &height);
        lowest = std::min(lowest, height);
        if (complete)
            arrives = now;
    }
    std::printf("from %.0f m: controls after %.2f s, walks after %.2f s, camera there after %.2f s, %.1f m walked by then\n", from_m, controls, walks,
                arrives, away(start, session.walking.feetPosition()));
    check(controls >= 0.0 && controls < (from_m <= 3000.0 ? 0.05 : 0.6 * arrives), "the controls come early");
    check(walks >= 0.0 && walks < controls + 0.35, "and he walks at once");
    check(arrives > 1.3 && apart < 0.1, "the camera arrives where he is by then");
    check(lowest > -0.3, "he stays on the ground");
}

// Somebody behind the driver comes off with him.
void rideTogether()
{
    Session session(0.0);
    session.place(1, MapGlobeVehicleKind::Motorbike, 1.2, 0.2, 0.0);
    session.place(2, MapGlobeVehicleKind::Sherp, 1.2, 45.0, 90.0);
    session.walking.setOutsideView(true);
    check(session.physics.callCompanion(), "a companion");
    session.run(2.5);
    using Place = MapGlobeTerrainPhysics::Companion::Place;
    const int other = session.physics.companions().front().id;
    check(session.mount(), "on the motorbike");
    session.run(0.5);
    check(session.physics.companions().front().place == Place::Riding, "both");
    for (int i = 0; i < 900 && !session.fallen(); ++i)
        session.frame(0, 1);
    check(session.fallen() && session.physics.fallen(other), "both thrown off");
    check(session.physics.companions().front().place == Place::OnFoot, "no longer on the seat");
    double fastest = 0.0;
    for (int i = 0; i < 60; ++i)
    {
        session.frame(0, 0);
        for (const int who : {int(MapGlobeTerrainPhysics::Player), other})
            if (const MapGlobeTerrainPhysics::Fallen *const one = session.physics.fallen(who))
                for (const aowis::physics::BodyState &part : one->parts)
                    fastest = std::max(fastest, std::hypot(part.linearVelocity.x, part.linearVelocity.y, part.linearVelocity.z));
    }
    std::printf("both off the motorbike: %.1f m/s at most\n", fastest);
    check(fastest < 40.0, "they do not burst apart");
    session.run(14.0);
    check(!session.physics.fallen(other) && session.physics.companions().front().place == Place::OnFoot, "the other one gets up by himself");
}

void runOver()
{
    Session session(90.0);
    session.place(1, MapGlobeVehicleKind::Sherp, 0.0, -14.0, 0.0);
    session.walking.setOutsideView(true);
    session.run(1.0);
    const GeoWgs84Ellipsoid::EcefPositionD beside = [&]
    {
        double lon = 0, lat = 0;
        GeoWgs84Ellipsoid::offsetGeodetic(Lon, Lat, 1.0, 1.0, &lon, &lat);
        return GeoWgs84Ellipsoid::geodeticToEcefD(lon, lat, 0);
    }();
    const int other = session.physics.addCompanion({}, beside);
    session.run(1.5);
    bool hit = false;
    for (int i = 0; i < 600 && !(session.fallen() && session.physics.fallen(other)); ++i)
    {
        session.physics.setVehicleDriveInput(1, {1, 0, true});
        session.frame(0, 0);
        hit = hit || session.fallen();
    }
    check(hit, "run over");
    session.run(5.0);
    check(session.fallen() && session.fallen()->may_rise, "lies there");
    check(away(session.walking.feetPosition(), GeoWgs84Ellipsoid::geodeticToEcefD(Lon, Lat, 0)) > 0.5, "some way off");
    check(session.physics.companionInReach(session.walking) == 0, "nobody to talk to");
    session.frame(1, 0);
    session.run(3.5);
    check(!session.fallen() && session.walking.posture().low() < 0.01, "and gets up");
    session.run(4.0);
    check(session.physics.fallen(other) == nullptr, "the other one by himself");
    const std::vector<MapGlobeTerrainPhysics::Companion> &all = session.physics.companions();
    check(all.size() == 1 && all[0].place == MapGlobeTerrainPhysics::Companion::Place::OnFoot, "and is still there");
}
}

int main()
{
    ride(true);
    ride(false);
    rideTogether();
    rideFar();
    for (const double from_m : {300.0, 5000.0, 2000000.0})
        comeDown(from_m);
    runOver();
    if (failures == 0)
        std::puts("falls: ok");
    return failures == 0 ? 0 : 1;
}
