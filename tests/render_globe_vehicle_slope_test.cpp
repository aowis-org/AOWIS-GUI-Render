// Vehicles on a hillside: they stay where they are put, and the player gets in and
// out of them there, also while they still roll slowly.
#include "geo/geo_wgs84_ellipsoid.h"
#include "geo/geo_web_mercator.h"
#include "map/core/map_model.h"
#include "map/data/map_terrain_tile.h"
#include "map/data/map_terrain_tile_source.h"
#include "map/render/map_globe_surface_preparation.h"
#include "map/render/map_globe_terrain_body_cache.h"
#include "map/render/map_globe_terrain_physics.h"
#include "map/render/map_globe_vehicle_access.h"

#include <QCoreApplication>
#include <QThread>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <set>
#include <vector>

namespace
{
constexpr double Longitude = 8.6821;
constexpr double Latitude = 50.1109;
constexpr double Degrees = 57.29577951308232;
constexpr double Frame = 1.0 / 60.0;
int failures = 0;

// Rises to the north, about 800 m of it; level farther away.
class Hillside : public MapTerrainTileSource
{
public:
    explicit Hillside(double degrees) : rise(std::tan(degrees / Degrees))
    {
        this->dataset.dataset = QStringLiteral("copernicus-glo30");
        this->dataset.provider = QStringLiteral("copernicus");
        this->dataset.nominal_resolution_m = 30.0;
        this->dataset.vertical_datum = MapTerrainVerticalDatum::Egm2008;
        this->dataset.surface_model = QStringLiteral("dsm");
        this->dataset.minimum_zoom = 8;
        this->dataset.maximum_zoom = 14;
    }
    const MapTerrainTile *tile(const QString &key) const override
    {
        const std::map<QString, MapTerrainTile>::const_iterator found = this->tiles.find(key);
        return found != this->tiles.end() ? &found->second : nullptr;
    }
    const MapTerrainTile *tile(const QString &, int zoom, quint32 x, quint32 y) const override
    {
        return tile(mapTerrainTileKey(this->dataset.dataset, {zoom, x, y}));
    }
    void requestTile(const QString &, int zoom, quint32 x, quint32 y) override
    {
        MapTerrainTile made;
        made.address = {zoom, x, y};
        made.dataset = this->dataset.dataset;
        made.nominal_resolution_m = 30.0;
        made.vertical_datum = this->dataset.vertical_datum;
        for (int row = 0; row < MapTerrainTileGridSize; ++row)
        {
            const double latitude = GeoWebMercator::tileYToLat(y + double(row) / (MapTerrainTileGridSize - 1), zoom);
            const double north = std::clamp((latitude - Latitude) * 111230.0, -400.0, 400.0);
            for (int column = 0; column < MapTerrainTileGridSize; ++column)
                made.elevations_m.append(float(500.0 + north * this->rise));
        }
        made.minimum_elevation_m = 500.0 - 400.0 * this->rise;
        made.maximum_elevation_m = 500.0 + 400.0 * this->rise;
        this->tiles[mapTerrainTileKey(this->dataset.dataset, made.address)] = made;
    }
    const MapTerrainDatasetInfo *activeDataset() const override { return &this->dataset; }

private:
    double rise;
    MapTerrainDatasetInfo dataset;
    std::map<QString, MapTerrainTile> tiles;
};

struct Kind
{
    MapGlobeVehicleKind kind;
    const char *name;
    MapGlobeVehicleBounds bounds;
    aowis::physics::VehicleCollisionShape shape;
    aowis::physics::Vector approach; // where the player waits, as seen from the vehicle
};

std::vector<Kind> kinds()
{
    std::vector<Kind> result(4);
    result[0] = {MapGlobeVehicleKind::Sherp, "SHERP", {{-1.28, 0, -1.7}, {1.32, 2.4, 1.96}}, {},
        {MapGlobeBoarding::EntranceX, 0, MapGlobeBoarding::StagingForward}};
    result[1] = {MapGlobeVehicleKind::Motorbike, "motorbike", {{-.487, .002, -1.142}, {.487, 1.510, 1.168}}, {}, {-1.1, 0, -.40}};
    result[1].shape.motorcycle = true;
    result[1].shape.chassisCenter = {0, .025, .053};
    result[1].shape.chassisHalfExtent = {.30, .37, .62};
    result[1].shape.wheels[0] = {{0, -.391, -.792}, .363, .090};
    result[1].shape.wheels[1] = {{0, -.407, .808}, .347, .125};
    result[2] = {MapGlobeVehicleKind::Buggy, "buggy", {{-1.149, -.003, -1.971}, {1.149, 2.141, 2.030}}, {}, {-1.5, 0, -.12}};
    result[2].shape.buggy = true;
    result[2].shape.chassisCenter = {0, -.25, 0};
    result[2].shape.chassisHalfExtent = {.61, .46, 1.48};
    result[2].shape.wheels = {{{{-.915, -.634, -1.2705}, .438, .145}, {{.915, -.634, -1.2705}, .438, .145},
                               {{-.970, -.614, 1.3295}, .458, .164}, {{.970, -.614, 1.3295}, .458, .164}}};
    result[3] = {MapGlobeVehicleKind::DesertBuggy, "desert buggy", {{-1.059, -.005, -2.205}, {1.059, 1.841, 1.849}}, {}, {-1.5, 0, -.12}};
    result[3].shape.buggy = true;
    result[3].shape.chassisCenter = {0, -.278, -.078};
    result[3].shape.chassisHalfExtent = {.61, .28, 1.15};
    result[3].shape.wheels = {{{{-.90, -.538, -1.598}, .385, .124}, {{.90, -.538, -1.598}, .385, .124},
                               {{-.90, -.498, 1.242}, .425, .159}, {{.90, -.498, 1.242}, .425, .159}}};
    return result;
}

class Scene
{
public:
    Scene(const Kind &kind, double slope, double heading)
        : vehicle(kind), source(slope), surface(&this->model), heading(heading)
    {
        // Into the vehicle's own axes and back to east and north.
        const double turn = heading / Degrees;
        const double east = kind.approach.x * std::cos(turn) + kind.approach.z * std::sin(turn);
        const double north = kind.approach.z * std::cos(turn) - kind.approach.x * std::sin(turn);
        double longitude = 0.0, latitude = 0.0;
        GeoWgs84Ellipsoid::offsetGeodetic(Longitude, Latitude, east, north, &longitude, &latitude);
        const double height = 500.0 + north * std::tan(slope / Degrees);
        this->walking = MapGlobeWalking(longitude, latitude, height, heading);
        this->model.setCenter(Longitude, Latitude);
        this->model.setViewMode(MapViewMode::Globe, this->viewport);
        this->model.setViewGlobeDistanceM(5000.0);
        this->eye = this->walking.eyePose();
        this->model.setGlobeEyePose(this->eye);
        this->surface.setTerrainRepository(&this->source);
        this->surface.setRenderOriginEcef(this->eye.eye);
        this->vehicles = {{1, Longitude, Latitude, 500.0, heading}};
        this->vehicles[0].kind = kind.kind;
    }
    bool prepare()
    {
        for (int i = 0; i < 3000; ++i)
        {
            this->surface.prepareVisibleWindow(this->viewport);
            this->surface.requestMissingTerrainTiles();
            this->surface.scheduleReadyTerrainMeshes();
            QVector<MapGlobeSurfaceVertexPatch> patches;
            this->surface.applyReadyTerrainMeshes(&patches);
            this->physics.sync(this->surface, this->eye);
            if (this->physics.coverageReady())
                return true;
            QThread::msleep(2);
        }
        return false;
    }
    void run(double seconds, double forward = 0.0)
    {
        for (int i = 0; i < int(seconds / Frame + .5); ++i)
        {
            sync();
            this->physics.advanceWalking(this->surface, this->walking, 0.0, forward, Frame, false);
            if (this->physics.readyToLeave())
                toggle();
            this->physics.captureVehicleStates(this->vehicles);
        }
    }
    bool toggle()
    {
        if (this->vehicle.kind == MapGlobeVehicleKind::Sherp)
            return this->physics.toggleDriving(this->surface, this->walking, this->vehicle.bounds, true, this->vehicles, true);
        return this->physics.toggleSideEntryDriving(this->surface, this->walking, this->vehicle.bounds, this->vehicles,
                                                    this->vehicle.kind);
    }
    aowis::physics::BodyState body() const { return *this->vehicles[0].physical_state; }
    double speed() const
    {
        const aowis::physics::Vector v = body().linearVelocity;
        return std::hypot(v.x, v.y, v.z);
    }

    Kind vehicle;
    MapGlobeTerrainPhysics physics;
    MapGlobeWalking walking{Longitude, Latitude, 500.0, 0.0};

private:
    void sync()
    {
        const std::optional<MapGlobeVehicleBounds> none, own = this->vehicle.bounds;
        const aowis::physics::VehicleCollisionShape *const shape = &this->vehicle.shape;
        const MapGlobeVehicleKind kind = this->vehicle.kind;
        this->physics.syncVehicleColliders(this->surface, this->vehicles, kind == MapGlobeVehicleKind::Sherp ? own : none, this->eye,
            nullptr, kind == MapGlobeVehicleKind::Motorbike ? own : none, shape, kind == MapGlobeVehicleKind::Buggy ? own : none, shape,
            kind == MapGlobeVehicleKind::DesertBuggy ? own : none, shape);
    }

    const QSize viewport{1280, 720};
    Hillside source;
    MapModel model;
    MapGlobeSurfacePreparation surface;
    MapGlobeEyePose eye;
    std::vector<MapGlobeVehiclePlacement> vehicles;
    double heading;
};

double apart(const aowis::physics::Vector &a, const aowis::physics::Vector &b)
{
    return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

void check(bool ok, const Kind &kind, double slope, double heading, const char *what, double value = 0.0)
{
    if (ok)
        return;
    std::cerr << "FAIL: " << kind.name << " on " << slope << " degrees, heading " << heading << ": " << what
              << " (" << value << ")\n";
    ++failures;
}

void testOnSlope(const Kind &kind, double slope, double heading)
{
    Scene scene(kind, slope, heading);
    if (!scene.prepare())
    {
        check(false, kind, slope, heading, "terrain is ready");
        return;
    }
    scene.run(2.0);
    const aowis::physics::BodyState placed = scene.body();
    scene.run(6.0);
    check(apart(placed.center, scene.body().center) < .30, kind, slope, heading, "stays where it was put",
          apart(placed.center, scene.body().center));
    check(scene.toggle(), kind, slope, heading, "can be entered");
    scene.run(7.0);
    check(scene.physics.drivingVehicle() && !scene.walking.boardingVehicle(), kind, slope, heading, "is entered");
    if (!scene.physics.drivingVehicle())
        return;
    check(apart(placed.center, scene.body().center) < .50, kind, slope, heading, "stays there with somebody in it",
          apart(placed.center, scene.body().center));
    check(scene.toggle(), kind, slope, heading, "can be left");
    scene.run(7.0);
    check(!scene.physics.drivingVehicle() && !scene.walking.boardingVehicle(), kind, slope, heading, "is left");
}

// Followers fill the seats, everybody his own; the rest waits and all are back afterwards.
void testPassengers(const Kind &kind, std::size_t seats)
{
    using Place = MapGlobeTerrainPhysics::Companion::Place;
    Scene scene(kind, 0.0, 0.0);
    if (!scene.prepare())
    {
        check(false, kind, 0, 0, "terrain is ready");
        return;
    }
    while (scene.physics.callCompanion())
        continue;
    scene.run(2.0);
    check(scene.toggle(), kind, 0, 0, "can be entered");
    scene.run(8.0);
    std::set<std::size_t> taken;
    std::size_t riding = 0;
    for (const MapGlobeTerrainPhysics::Companion &one : scene.physics.companions())
        if (one.place == Place::Riding)
        {
            ++riding;
            taken.insert(one.seat);
        }
    check(riding == seats && taken.size() == seats && *taken.rbegin() == seats - 1, kind, 0, 0, "the seats are taken", double(riding));
    check(scene.toggle(), kind, 0, 0, "can be left");
    scene.run(8.0);
    for (const MapGlobeTerrainPhysics::Companion &one : scene.physics.companions())
        check(one.place == Place::OnFoot, kind, 0, 0, "everybody is back on foot", one.id);
}

void testWhileRolling(const Kind &kind)
{
    Scene scene(kind, 0.0, 0.0);
    if (!scene.prepare())
    {
        check(false, kind, 0, 0, "terrain is ready");
        return;
    }
    scene.run(2.0);
    check(scene.toggle(), kind, 0, 0, "can be entered");
    scene.run(7.0);
    for (int i = 0; i < 600 && scene.speed() < 2.2; ++i)
        scene.run(Frame, 1.0);
    const double speed = scene.speed();
    check(speed >= 2.2 && scene.toggle(), kind, 0, 0, "can be left while rolling slowly", speed);
    scene.run(8.0, 1.0);
    check(!scene.physics.drivingVehicle() && !scene.walking.boardingVehicle(), kind, 0, 0, "is left");
    check(scene.speed() < .1, kind, 0, 0, "stops by itself once left", scene.speed());
}

void testTooFast(const Kind &kind)
{
    Scene scene(kind, 0.0, 0.0);
    if (!scene.prepare())
        return;
    scene.run(2.0);
    scene.toggle();
    scene.run(7.0);
    for (int i = 0; i < 900 && scene.speed() < 5.0; ++i)
        scene.run(Frame, 1.0);
    check(scene.speed() >= 5.0 && !scene.toggle() && scene.physics.drivingVehicle(), kind, 0, 0,
          "cannot be left at speed", scene.speed());
}
}

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    for (const Kind &kind : kinds())
    {
        for (const double slope : {0.0, 10.0, 20.0, 30.0})
            for (const double heading : {0.0, 90.0, 180.0, 225.0})
                testOnSlope(kind, slope, heading);
        testWhileRolling(kind);
        testTooFast(kind);
        testPassengers(kind, kind.kind == MapGlobeVehicleKind::Sherp ? 7 : 1);
    }
    if (failures == 0)
        std::cout << "Vehicles on slopes passed\n";
    return failures == 0 ? 0 : 1;
}
