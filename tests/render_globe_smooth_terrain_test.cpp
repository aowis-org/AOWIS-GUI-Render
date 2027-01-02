// Smoothed walking terrain (experimental): the curve, its tiles side by side, and the
// ground changing under somebody who walks, a vehicle and a person who waits.
#include "geo/geo_web_mercator.h"
#include "geo/geo_wgs84_ellipsoid.h"
#include "map/core/map_model.h"
#include "map/data/map_terrain_tile_source.h"
#include "map/render/map_globe_surface_preparation.h"
#include "map/render/map_globe_terrain_physics.h"
#include "map/render/map_terrain_mesh_scheduler.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QThread>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <vector>

namespace
{
constexpr double Longitude = 8.6821;
constexpr double Latitude = 50.1109;
constexpr double Frame = 1.0 / 60.0;
int failures = 0;

void check(bool ok, const char *what, double value = 0.0)
{
    if (ok)
        return;
    std::cerr << "FAIL: " << what << " (" << value << ")\n";
    ++failures;
}

double hills(double longitude, double latitude)
{
    const double east = (longitude - Longitude) * 71500.0, north = (latitude - Latitude) * 111230.0;
    return 300.0 + 12.0 * std::sin(east / 37.0) * std::cos(north / 41.0) + 40.0 * std::sin(north / 310.0);
}

class Hills : public MapTerrainTileSource
{
public:
    Hills()
    {
        this->dataset.dataset = QStringLiteral("copernicus-glo30");
        this->dataset.provider = QStringLiteral("copernicus");
        this->dataset.nominal_resolution_m = 30.0;
        this->dataset.vertical_datum = MapTerrainVerticalDatum::Egm2008;
        this->dataset.surface_model = QStringLiteral("dsm");
        this->dataset.minimum_zoom = 8;
        this->dataset.maximum_zoom = 14;
    }
    static MapTerrainTile make(int zoom, quint32 x, quint32 y)
    {
        MapTerrainTile made;
        made.address = {zoom, x, y};
        made.dataset = QStringLiteral("copernicus-glo30");
        made.nominal_resolution_m = 30.0;
        made.vertical_datum = MapTerrainVerticalDatum::Egm2008;
        made.minimum_elevation_m = 1e9;
        made.maximum_elevation_m = -1e9;
        for (int row = 0; row < MapTerrainTileGridSize; ++row)
            for (int column = 0; column < MapTerrainTileGridSize; ++column)
            {
                const float height = float(hills(
                    GeoWebMercator::tileXToLon(x + double(column) / MapTerrainTileCellCount, zoom),
                    GeoWebMercator::tileYToLat(y + double(row) / MapTerrainTileCellCount, zoom)));
                made.elevations_m.append(height);
                made.minimum_elevation_m = std::min(made.minimum_elevation_m, double(height));
                made.maximum_elevation_m = std::max(made.maximum_elevation_m, double(height));
            }
        return made;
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
        const QString key = mapTerrainTileKey(this->dataset.dataset, {zoom, x, y});
        this->tiles[key] = make(zoom, x, y);
        this->arrived.append(key);
    }
    const MapTerrainDatasetInfo *activeDataset() const override { return &this->dataset; }

    QVector<QString> arrived;

private:
    MapTerrainDatasetInfo dataset;
    std::map<QString, MapTerrainTile> tiles;
};

void testCurve()
{
    check(mapGlobeSmoothTerrainHeight(1, 4, 2, 7, 0) == 4 && mapGlobeSmoothTerrainHeight(1, 4, 2, 7, 1) == 2, "passes through the samples");
    for (double t = 0; t <= 1; t += .05)
    {
        check(std::abs(mapGlobeSmoothTerrainHeight(1, 3, 5, 7, t) - (3 + 2 * t)) < 1e-12, "an even slope stays even", t);
        check(mapGlobeSmoothTerrainHeight(-9, 5, 5, 80, t) == 5, "level ground stays level", t);
        const double steep = mapGlobeSmoothTerrainHeight(0, 0.5, 60, 61, t);
        check(steep >= 0.5 && steep <= 60, "no false bumps at a cliff", steep);
    }
    // The same slope on both sides of a sample.
    constexpr double Step = 1e-5;
    const double before = (mapGlobeSmoothTerrainHeight(2, 3, 7, 9, 1) - mapGlobeSmoothTerrainHeight(2, 3, 7, 9, 1 - Step)) / Step;
    const double after = (mapGlobeSmoothTerrainHeight(3, 7, 9, 8, Step) - mapGlobeSmoothTerrainHeight(3, 7, 9, 8, 0)) / Step;
    check(std::abs(before - after) < 1e-3, "no kink at a sample", before - after);
}

MapTerrainMeshRequest requestFor(int zoom, int x, int y, bool neighbors)
{
    MapTerrainMeshRequest request;
    request.terrain_zoom = 14;
    request.imagery_zoom = zoom;
    request.virtual_x = request.tile_x = x;
    request.y = y;
    const int shift = zoom - 14;
    request.terrain_tile = Hills::make(14, quint32(x >> shift), quint32(y >> shift));
    request.terrain_available = true;
    request.smooth_cell_count = mapGlobeSmoothTerrainCellCount(zoom, y, 14);
    constexpr int East[] = {-1, 1, 0, 0, -1, 1, -1, 1}, South[] = {0, 0, -1, 1, -1, -1, 1, 1};
    for (int i = 0; neighbors && i < MapTerrainMeshNeighborCount; ++i)
        request.terrain_neighbors[i] = Hills::make(14, quint32((x >> shift) + East[i]), quint32((y >> shift) + South[i]));
    return request;
}

void testTilesSideBySide()
{
    // The corner where four DEM tiles meet, looked at from two sides.
    const int shift = 4, zoom = 14 + shift;
    const int x = (int(GeoWebMercator::lonToTileX(Longitude, 14)) + 1) << shift;
    const int y = (int(GeoWebMercator::latToTileY(Latitude, 14)) + 1) << shift;
    const MapTerrainMeshResult west = buildTerrainMeshResult(requestFor(zoom, x - 1, y, true));
    const MapTerrainMeshResult east = buildTerrainMeshResult(requestFor(zoom, x, y, true));
    const int cells = west.cell_count, width = cells + 1;
    check(cells == 32 && east.cell_count == cells && west.missing_neighbor_mask == 0, "cells", cells);
    for (int row = 0; row < width; ++row)
    {
        const MapTerrainMeshVertex &a = west.vertices.at(row * width + cells), &b = east.vertices.at(row * width);
        check(std::hypot(a.x - b.x, a.y - b.y, a.z - b.z) < 1.01, "no gap between DEM tiles", a.z - b.z);
        check(a.normal.x == b.normal.x && a.normal.y == b.normal.y && a.normal.z == b.normal.z, "no edge in the light");
    }
    // The DEM samples keep their heights, and the finer and the coarser tile agree there.
    MapTerrainMeshRequest plain = requestFor(zoom, x, y, true);
    plain.smooth_cell_count = 0;
    const MapTerrainMeshResult measured = buildTerrainMeshResult(plain);
    const int step = cells / measured.cell_count;
    for (int row = 0; row <= measured.cell_count; ++row)
        for (int column = 0; column <= measured.cell_count; ++column)
        {
            const MapTerrainMeshVertex &a = measured.vertices.at(row * (measured.cell_count + 1) + column);
            const MapTerrainMeshVertex &b = east.vertices.at(row * step * width + column * step);
            check(a.x == b.x && a.y == b.y && a.z == b.z, "samples keep their heights");
        }
    const int missing = buildTerrainMeshResult(requestFor(zoom, x, y, false)).missing_neighbor_mask;
    check(missing == ((1 << MapTerrainMeshNeighborWest) | (1 << MapTerrainMeshNeighborNorth)
                      | (1 << MapTerrainMeshNeighborNorthWest)), "knows which neighbors are missing", missing);
}

class Scene
{
public:
    Scene() : surface(&this->model), walking(Longitude, Latitude, hills(Longitude, Latitude) + 1.0, 0.0)
    {
        this->model.setCenter(Longitude, Latitude);
        this->model.setViewMode(MapViewMode::Globe, this->viewport);
        this->model.setViewGlobeDistanceM(5000.0);
        this->model.setGlobeEyePose(this->walking.eyePose());
        this->surface.setTerrainRepository(&this->source);
        this->surface.setRenderOriginEcef(this->walking.eyePose().eye);
        this->shape.buggy = true;
        this->shape.chassisCenter = {0, -.25, 0};
        this->shape.chassisHalfExtent = {.61, .46, 1.48};
        this->shape.wheels = {{{{-.915, -.634, -1.2705}, .438, .145}, {{.915, -.634, -1.2705}, .438, .145},
                               {{-.970, -.614, 1.3295}, .458, .164}, {{.970, -.614, 1.3295}, .458, .164}}};
    }
    void frame()
    {
        this->surface.prepareVisibleWindow(this->viewport);
        this->surface.requestMissingTerrainTiles();
        for (const QString &key : std::exchange(this->source.arrived, {}))
            this->surface.notifyTerrainTileAvailable(key);
        this->surface.scheduleReadyTerrainMeshes();
        QVector<MapGlobeSurfaceVertexPatch> patches;
        this->surface.applyReadyTerrainMeshes(&patches);
        this->physics.sync(this->surface, this->walking.eyePose());
        const std::optional<MapGlobeVehicleBounds> none, bounds = MapGlobeVehicleBounds{{-1.149, -.003, -1.971}, {1.149, 2.141, 2.030}};
        this->physics.syncVehicleColliders(this->surface, this->vehicles, none, this->walking.eyePose(), nullptr, none, nullptr,
                                           bounds, &this->shape, none, nullptr);
        this->physics.advanceWalking(this->surface, this->walking, 0.0, 0.0, Frame, false);
        this->physics.captureVehicleStates(this->vehicles);
    }
    void run(double seconds)
    {
        for (int i = 0; i < int(seconds / Frame); ++i)
        {
            frame();
            if (!this->physics.coverageReady())
                QThread::msleep(2);
        }
    }
    double ground(double longitude, double latitude) const
    {
        double height = -1e9;
        this->surface.drawnSurfaceHeightAt({longitude, latitude}, 50000.0, &height);
        return height;
    }
    template <typename Position>
    double above(const Position &ecef) const
    {
        double longitude = 0, latitude = 0, height = 0;
        GeoWgs84Ellipsoid::ecefToGeodetic(GeoWgs84Ellipsoid::EcefPositionD{ecef.x, ecef.y, ecef.z}, &longitude, &latitude, &height);
        return height - ground(longitude, latitude);
    }

    const QSize viewport{1280, 720};
    Hills source;
    MapModel model;
    MapGlobeSurfacePreparation surface;
    MapGlobeTerrainPhysics physics;
    MapGlobeWalking walking;
    aowis::physics::VehicleCollisionShape shape;
    std::vector<MapGlobeVehiclePlacement> vehicles;
};

void testSwitching()
{
    Scene scene;
    scene.run(1.5);
    check(scene.physics.coverageReady(), "terrain is ready");
    // Wherever the ground rises and sinks most when it is smoothed.
    struct Place { double longitude, latitude, height; };
    std::vector<Place> places;
    for (int north = -12; north <= 12; ++north)
        for (int east = -12; east <= 12; ++east)
        {
            Place place{};
            GeoWgs84Ellipsoid::offsetGeodetic(Longitude, Latitude, 3.0 * east, 3.0 * north, &place.longitude, &place.latitude);
            place.height = scene.ground(place.longitude, place.latitude);
            places.push_back(place);
        }
    std::map<quint64, quint64> outside;
    for (const MapGlobeSurfaceTile &tile : scene.surface.windowTiles())
        if (!tile.physics_coverage)
            outside[MapGlobeSurfaceScene::positionKey(tile.zoom, tile.tile_x, tile.tile_y)] = tile.collision_revision;

    scene.surface.setSmoothWalkingTerrain(true);
    QElapsedTimer timer;
    timer.start();
    scene.frame();
    std::cerr << "switching frame " << timer.nsecsElapsed() / 1e6 << " ms\n";
    scene.run(1.5);
    check(scene.physics.coverageReady(), "smooth terrain is ready");
    qsizetype smooth = 0, triangles = 0, missing = 0;
    for (const MapGlobeSurfaceTile &tile : scene.surface.windowTiles())
    {
        check(tile.smooth_terrain == tile.physics_coverage, "only the walking terrain is smoothed");
        if (tile.smooth_terrain)
        {
            ++smooth;
            triangles += 2 * tile.grid_cell_count * tile.grid_cell_count;
            missing += tile.terrain_missing_neighbor_mask != 0;
        }
        else if (outside.contains(MapGlobeSurfaceScene::positionKey(tile.zoom, tile.tile_x, tile.tile_y)))
            check(outside[MapGlobeSurfaceScene::positionKey(tile.zoom, tile.tile_x, tile.tile_y)] == tile.collision_revision, "the rest is untouched");
    }
    std::cerr << smooth << " tiles, " << triangles << " triangles\n";
    check(smooth > 0 && missing == 0, "all neighbors have arrived", double(missing));
    Place up = places.front(), down = places.front();
    double most = -1e9, least = 1e9, error_before = 0, error_after = 0;
    for (const Place &place : places)
    {
        const double now = scene.ground(place.longitude, place.latitude), change = now - place.height;
        error_before += std::abs(place.height - hills(place.longitude, place.latitude));
        error_after += std::abs(now - hills(place.longitude, place.latitude));
        if (change > most) { most = change; up = place; }
        if (change < least) { least = change; down = place; }
    }
    std::cerr << "ground moves by " << least << " to " << most << " m; mean error against the true hills "
              << error_before / places.size() << " -> " << error_after / places.size() << " m\n";
    check(most > .3 && least < -.3 && most < 5 && least > -5, "the ground changes a little", most);
    check(error_after < error_before, "closer to the real shape");

    // Put a buggy and a person where it makes the greatest difference; back and forth.
    for (const Place &place : {up, down})
    {
        scene.vehicles = {{1, place.longitude, place.latitude, scene.ground(place.longitude, place.latitude) + .2, 0.0}};
        scene.vehicles[0].kind = MapGlobeVehicleKind::Buggy;
        double beside = 0, north = 0;
        GeoWgs84Ellipsoid::offsetGeodetic(place.longitude, place.latitude, 2.5, 0.0, &beside, &north);
        const int person = scene.physics.addCompanion(QStringLiteral("guide"), GeoWgs84Ellipsoid::geodeticToEcefD(beside, north, scene.ground(beside, north) + .05));
        scene.run(3.0);
        const double vehicle = scene.above(scene.vehicles[0].physical_state->center);
        for (const bool enabled : {false, true, false, true})
        {
            scene.surface.setSmoothWalkingTerrain(enabled);
            scene.run(2.0);
            check(std::abs(scene.above(scene.vehicles[0].physical_state->center) - vehicle) < .25, "the vehicle stays on the ground",
                  scene.above(scene.vehicles[0].physical_state->center) - vehicle);
            check(std::abs(scene.above(scene.physics.companions().back().feet)) < .25, "the person stays on the ground",
                  scene.above(scene.physics.companions().back().feet));
            check(std::abs(scene.above(scene.walking.feetPosition())) < .25, "the player stays on the ground", scene.above(scene.walking.feetPosition()));
        }
        scene.physics.dismissCompanion(person);
    }
}
}

int main(int argc, char **argv)
{
    QCoreApplication application(argc, argv);
    testCurve();
    testTilesSideBySide();
    testSwitching();
    return failures == 0 ? 0 : 1;
}
