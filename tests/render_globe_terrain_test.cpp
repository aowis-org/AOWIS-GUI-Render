// Globe terrain pipeline in Render (AOWIS::RenderGlobeTerrain) behind the
// host's MapTerrainTileSource: terrain levels from the active dataset and
// the injected detail reduction, tile requests from the preparation.
// Checks do not depend on assert(), so they also run in Release builds.

#include "geo/geo_wgs84_ellipsoid.h"
#include "geo/geo_web_mercator.h"
#include "map/core/map_model.h"
#include "map/render/map_globe_camera.h"
#include "map/render/map_globe_walk_transition.h"
#include "map/data/map_terrain_tile_source.h"
#include "map/render/map_globe_surface_preparation.h"
#include "map/render/map_globe_terrain_navigation.h"
#include "map/render/map_globe_terrain_physics.h"
#include "map/render/map_terrain_mesh_scheduler.h"

#include <QSize>
#include <QSet>

#include <cstdio>
#include <cmath>
#include <algorithm>
#include <functional>

namespace
{
int g_failures = 0;
int g_checks = 0;

void expectTrue(bool condition, const char *message)
{
    ++g_checks;
    if (condition)
        return;
    std::fprintf(stderr, "FAIL: %s\n", message);
    ++g_failures;
}

// A catalog with one 30 m dataset (z8..14) and no cached tiles; records
// requests.
class FakeTerrainSource : public MapTerrainTileSource
{
public:
    MapTerrainDatasetInfo dataset;
    bool catalog_known = true;
    int requests = 0;
    QVector<MapTerrainTileAddress> requested_addresses;
    MapTerrainTile cached_tile;
    bool has_cached_tile = false;

    FakeTerrainSource()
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
        return has_cached_tile && key == mapTerrainTileKey(dataset.dataset, cached_tile.address)
            ? &cached_tile : nullptr;
    }

    const MapTerrainTile *tile(const QString &dataset_id, int zoom, quint32 x, quint32 y) const override
    {
        return has_cached_tile && dataset_id == dataset.dataset
            && zoom == cached_tile.address.zoom && x == cached_tile.address.x
            && y == cached_tile.address.y ? &cached_tile : nullptr;
    }

    void requestTile(const QString &, int zoom, quint32 x, quint32 y) override
    {
        ++this->requests;
        this->requested_addresses.append(MapTerrainTileAddress{zoom, x, y});
    }

    const MapTerrainDatasetInfo *activeDataset() const override
    {
        return this->catalog_known ? &this->dataset : nullptr;
    }
};

void testFixedEyeCamera()
{
    const QSize viewport(800, 400);
    MapModel model;
    model.setViewMode(MapViewMode::Globe, viewport);
    MapGlobeCamera camera;
    camera.setViewportSize(viewport);
    camera.syncFromMapModel(model);
    MapGlobeScreenRay original;
    expectTrue(camera.screenRay(QPointF(400, 200), &original), "initial orbit ray");
    MapGlobeEyePose pose;
    pose.eye = original.origin_ecef;
    for (int angle : {0, 90, 180, 270})
    {
        pose.orientation = QQuaternion::fromAxisAndAngle(0, 1, 0, angle)
            * QQuaternion::fromAxisAndAngle(0, 0, 1, 35);
        model.setGlobeEyePose(pose);
        camera.syncFromMapModel(model);
        camera.updateRenderOrigin();
        MapGlobeScreenRay ray;
        expectTrue(camera.screenRay(QPointF(600, 100), &ray), "off-center fixed-eye ray");
        expectTrue(ray.origin_ecef.x == original.origin_ecef.x
                   && ray.origin_ecef.y == original.origin_ecef.y
                   && ray.origin_ecef.z == original.origin_ecef.z, "rotating preserves the exact eye");
        const QVector3D projected = camera.viewProjectionMatrixForOrigin(pose.eye)
            .map(ray.direction * 100000.0f);
        expectTrue(std::abs(projected.x() - 0.5f) < 0.0001f
                   && std::abs(projected.y() - 0.5f) < 0.0001f, "rolled matrix agrees with the screen ray");
        camera.screenRay(QPointF(400, 200), &ray);
        expectTrue((ray.direction - pose.orientation.rotatedVector(QVector3D(0, 0, -1))).length()
                   < 0.0001f, "screen faces along the device back axis");
    }
    const QQuaternion before_zoom = model.globeEyePose()->orientation;
    for (double steps : {1.0, -2.0, 100.0, -100.0})
    {
        const double before_scale = model.globeEyePose()->magnification;
        model.zoomGlobeEyeBy(steps);
        const MapGlobeEyePose &zoomed = *model.globeEyePose();
        expectTrue(zoomed.eye.x == pose.eye.x && zoomed.eye.y == pose.eye.y && zoomed.eye.z == pose.eye.z
                   && zoomed.orientation == before_zoom, "zoom preserves the exact camera pose");
        const double scale = std::clamp(before_scale * std::exp2(steps), 0.5, 8.0);
        camera.syncFromMapModel(model);
        MapGlobeScreenRay ray;
        camera.screenRay(QPointF(600, 200), &ray);
        const QVector3D local = before_zoom.conjugated().rotatedVector(ray.direction);
        const double expected = std::tan(MapModel::GlobeFieldOfViewDeg * std::acos(-1.0) / 360.0) / scale;
        expectTrue(std::abs(local.x() / -local.z() - expected) < 0.00001, "ray uses optical zoom");
        const QVector3D projected = camera.viewProjectionMatrixForOrigin(pose.eye).map(ray.direction * 100000.0f);
        expectTrue(std::abs(projected.x() - 0.5f) < 0.0001f, "zoomed projection agrees with picking");
    }
    model.setGlobeEyePose(std::nullopt);
    expectTrue(model.globeFieldOfViewDeg() == MapModel::GlobeFieldOfViewDeg, "orbit resumes at default FOV");
    camera.syncFromMapModel(model);
    MapGlobeScreenRay restored;
    camera.screenRay(QPointF(400, 200), &restored);
    expectTrue((restored.direction - original.direction).length() < 0.0001f, "exit restores orbit");
}

void testWalkCameraTransition()
{
    const QSize viewport(960, 540);
    MapModel model;
    model.setViewMode(MapViewMode::Globe, viewport);
    for (double distance : {100.0, 10000.0, 5000000.0})
    {
        model.setViewGlobeFocusAnchor(179.9, 65.0, 200.0, 42.0, 55.0,
                                      distance, 17.0, viewport);
        MapGlobeCamera camera;
        camera.setViewportSize(viewport);
        camera.syncFromMapModel(model);
        MapGlobeScreenRay initial;
        expectTrue(camera.screenRay(QPointF(700, 150), &initial), "orbit ray before walking");
        const MapGlobeWalking walking(179.9, 65.0, 200.0, -42.0);
        MapGlobeWalkTransition transition{camera.orbitEyePose(), walking.eyePose(),
            camera.orbitDistanceM()};
        const MapGlobeEyePose start = transition.pose();
        expectTrue(start.eye.x == initial.origin_ecef.x && start.eye.y == initial.origin_ecef.y
            && start.eye.z == initial.origin_ecef.z, "flight begins at the exact orbit eye");
        model.setGlobeEyePose(start);
        camera.syncFromMapModel(model);
        MapGlobeScreenRay flight_ray;
        expectTrue(camera.screenRay(QPointF(700, 150), &flight_ray)
            && (initial.direction - flight_ray.direction).length() < 0.00001f,
            "entering flight preserves orbit orientation and FOV");
        double previous_distance = transition.lengthM();
        for (int i = 1; i <= 100; ++i)
        {
            transition.progress = i / 100.0;
            const MapGlobeEyePose pose = transition.pose();
            const double remaining = std::hypot(pose.eye.x - transition.walk.eye.x,
                pose.eye.y - transition.walk.eye.y, pose.eye.z - transition.walk.eye.z);
            expectTrue(remaining <= previous_distance + 1e-8 && !pose.ground_walk
                && std::abs(pose.orientation.length() - 1.0f) < 0.0001f,
                "intermediate eye is normalized, approaches landing and does not activate physics");
            previous_distance = remaining;
        }
        const MapGlobeEyePose landing = transition.pose();
        expectTrue(landing.eye.x == transition.walk.eye.x && landing.eye.y == transition.walk.eye.y
            && landing.eye.z == transition.walk.eye.z && landing.orientation == transition.walk.orientation
            && landing.magnification == transition.walk.magnification,
            "handoff matches the original walking controller exactly");
        model.setGlobeEyePose(landing);
        camera.syncFromMapModel(model);
        expectTrue(camera.orbitDistanceM() == MapGlobeWalkingMotion::ReferenceDistanceM,
            "landing uses walking depth precision before handoff");
        transition.entering = false;
        int ticks = 0;
        while (!transition.advance(0.016) && ++ticks < 500) {}
        expectTrue(transition.progress == 0.0 && ticks < 500,
            "ascent completes using the shared frame clock");
        const MapGlobeEyePose restored = transition.pose();
        expectTrue(restored.eye.x == start.eye.x && restored.eye.y == start.eye.y
            && restored.eye.z == start.eye.z && restored.orientation == start.orientation
            && restored.magnification == start.magnification,
            "ascent ends at the exact orbit pose");
        model.setGlobeEyePose(std::nullopt);

        // The picture alone flies: who walks is on the ground already, and the map
        // can be moved while the camera still rises to it.
        model.setGlobeEyePose(walking.eyePose());
        transition.entering = true;
        transition.progress = 0.3;
        const MapGlobeEyePose shown = transition.pose();
        model.setGlobeFlightPose(shown);
        camera.syncFromMapModel(model);
        expectTrue(camera.screenRay(QPointF(480, 270), &flight_ray)
            && std::hypot(flight_ray.origin_ecef.x - shown.eye.x, flight_ray.origin_ecef.y - shown.eye.y, flight_ray.origin_ecef.z - shown.eye.z) < 1e-6
            && model.globeEyePose()->ground_walk && !model.globeViewPose()->ground_walk,
            "the camera is on its way while the walk is on the ground");
        expectTrue(camera.orbitDistanceM() == shown.transition_distance_m, "depth precision of the flight");
        model.setGlobeFlightPose(std::nullopt);
        camera.syncFromMapModel(model);
        expectTrue(camera.orbitDistanceM() == MapGlobeWalkingMotion::ReferenceDistanceM, "and then of the walk");
        model.setGlobeEyePose(std::nullopt);
        MapGlobeWalkTransition rising{camera.orbitEyePose(), shown, model.viewGlobeDistanceM(), 1.0, false, shown.transition_distance_m};
        expectTrue(rising.pose().eye.x == shown.eye.x && rising.pose().transition_distance_m == shown.transition_distance_m,
            "turning round on the way goes on from there");
        for (int i = 0; i < 400; ++i)
        {
            if (i < 40)
                model.orbitViewGlobeByPointerDelta(QPoint(5, 0), true);
            camera.syncFromMapModel(model);
            rising.orbit = camera.orbitEyePose();
            if (rising.advance(0.016))
                break;
        }
        const MapGlobeEyePose turned = camera.orbitEyePose();
        expectTrue(rising.progress == 0.0 && rising.pose().eye.x == turned.eye.x && rising.pose().orientation == turned.orientation
            && std::abs(turned.eye.x - start.eye.x) + std::abs(turned.eye.y - start.eye.y) > 1.0,
            "the camera rises to where the map has been turned meanwhile");
    }
    model.setGlobeFlightPose(MapGlobeEyePose());
    model.setViewMode(MapViewMode::TwoD, viewport);
    expectTrue(!model.globeFlightPose() && !model.globeViewPose(), "no flight in 2D");
}

void testForeshorteningFloor()
{
    const QVector3D center(6371000.0f, 0.0f, 0.0f);
    const QVector3D grazing_eye(6371000.0f, 100000.0f, 0.0f);
    const QVector3D head_on_eye(6471000.0f, 0.0f, 0.0f);
    const QVector3D near_eye(6371000.0f, 1000.0f, 0.0f);
    constexpr double radius = 1000.0;
    expectTrue(std::abs(mapGlobeQuadtreeNodeForeshortening(center, radius, grazing_eye) - 0.125) < 1e-9,
               "default grazing floor is unchanged");
    for (const double floor : {0.125, 0.25, 0.5, 1.0})
    {
        expectTrue(std::abs(mapGlobeQuadtreeNodeForeshortening(center, radius, grazing_eye, floor) - floor) < 1e-9,
                   "benchmark floor controls grazing refinement");
        expectTrue(std::abs(mapGlobeQuadtreeNodeForeshortening(center, radius, head_on_eye, floor) - 1.0) < 1e-6,
                   "head-on refinement is independent of the benchmark floor");
        expectTrue(mapGlobeQuadtreeNodeForeshortening(center, radius, near_eye, floor) == 1.0,
                   "near-camera refinement is independent of the benchmark floor");
    }
}

void testTerrainLevels()
{
    FakeTerrainSource source;
    const MapGlobeTerrainLevels none = mapGlobeTerrainLevels(nullptr, 1);
    expectTrue(!none.enabled(), "no tile source: no relief");

    source.catalog_known = false;
    expectTrue(!mapGlobeTerrainLevels(&source, 1).enabled(), "no relief before the catalog arrives");
    source.catalog_known = true;

    const MapGlobeTerrainLevels levels = mapGlobeTerrainLevels(&source, 1);
    expectTrue(levels.enabled() && levels.dataset == QStringLiteral("copernicus-glo30")
                   && levels.minimum_zoom == 8 && levels.maximum_zoom == 14,
               "levels follow the active dataset's zoom range");
    expectTrue(levels.terrainZoomForImageryZoom(12) == 11 && levels.terrainZoomForImageryZoom(18) == 14,
               "one level below the imagery, never finer than the native detail");
    expectTrue(mapGlobeTerrainLevels(&source, 7).detail_reduction == MapGlobeTerrainMaximumDetailReduction
                   && mapGlobeTerrainLevels(&source, -2).detail_reduction == 0,
               "the detail reduction is clamped");

    expectTrue(mapGlobeTerrainDetailReduction(std::function<int()>()) == MapGlobeTerrainDefaultDetailReduction,
               "without a source the default detail reduction applies");
    const std::function<int()> zero = []() { return 0; };
    expectTrue(mapGlobeTerrainDetailReduction(zero) == 0, "the injected source is read");

    source.dataset.minimum_zoom = 0;
    source.dataset.native_minimum_zoom = 8;
    const MapGlobeTerrainLevels overview = mapGlobeTerrainLevels(&source, 1);
    expectTrue(overview.minimum_zoom == 0 && overview.reliefAtImageryZoom(0)
                   && overview.terrainZoomForImageryZoom(0) == 0
                   && overview.terrainZoomForImageryZoom(7) == 6,
               "catalog can enable global coarse relief");
    expectTrue(overview.terrainZoomForImageryZoom(8) == 8
                   && overview.terrainZoomForImageryZoom(9) == 8
                   && overview.terrainZoomForImageryZoom(12) == 11,
               "global overview must not reduce previous native detail");
    expectTrue(levels.overviewFallbackZoom(14) == -1
                   && overview.overviewFallbackZoom(7) == -1
                   && overview.overviewFallbackZoom(8) == 7
                   && overview.overviewFallbackZoom(14) == 7
                   && overview.overviewFallbackZoom(15) == -1,
               "fallback uses only the finest advertised overview for native targets");
    const MapGlobeTerrainLevels coarse = mapGlobeTerrainLevels(&source, 3);
    expectTrue(coarse.terrainZoomForImageryZoom(8) == 8
                   && coarse.terrainZoomForImageryZoom(7) == 4,
               "native detail floor is preserved at larger reductions");
}

void testTerrainErrorRefinesVisibleLeaf()
{
    FakeTerrainSource source;
    MapModel model;
    const QSize viewport(1280, 720);
    model.setCenter(7.65, 45.9);
    model.setViewMode(MapViewMode::Globe, viewport);
    model.setViewGlobeDistanceM(20000.0);
    model.setViewGlobePitchDeg(20.0);
    const auto levels = mapGlobeTerrainLevels(&source, 1);
    MapGlobeSurfaceScene scene;
    scene.setBenchmarkForeshortening(0.125);
    scene.setBenchmarkTerrainError(0.0);
    const auto baseline = scene.selectVisibleLeaves(model, viewport, &source, levels);
    const auto chosen = std::find_if(baseline.begin(), baseline.end(), [&](const auto &leaf) {
        const int z = levels.terrainZoomForImageryZoom(leaf.zoom);
        return z >= levels.minimum_zoom && z < levels.maximum_zoom;
    });
    expectTrue(chosen != baseline.end(), "fixture has a visible non-native DEM leaf");
    if (chosen == baseline.end()) return;
    const int dem_zoom = levels.terrainZoomForImageryZoom(chosen->zoom);
    const int shift = chosen->zoom - dem_zoom;
    source.cached_tile.address = {dem_zoom, quint32(chosen->tile_x) >> shift,
                                  quint32(chosen->tile_y) >> shift};
    source.cached_tile.vertical_datum = MapTerrainVerticalDatum::Egm2008;
    source.has_cached_tile = true;
    const auto contains = [&](const auto &leaves) {
        return std::any_of(leaves.begin(), leaves.end(), [&](const auto &leaf) {
            return leaf.zoom == chosen->zoom && leaf.tile_x == chosen->tile_x
                && leaf.tile_y == chosen->tile_y;
        });
    };
    scene.setBenchmarkTerrainError(4.0);
    expectTrue(contains(scene.selectVisibleLeaves(model, viewport, &source, levels)),
               "unknown metadata retains ordinary imagery leaf");
    source.cached_tile.geometric_error = Aowis::TerrainWire::TerrainGeometricError{0,0,0,10,0,0,0};
    scene.clearVisibilityHistory();
    expectTrue(contains(scene.selectVisibleLeaves(model, viewport, &source, levels)),
               "zero observed error retains ordinary imagery leaf");
    source.cached_tile.geometric_error->maximum_underestimation_m = 10000;
    scene.clearVisibilityHistory();
    const auto refined = scene.selectVisibleLeaves(model, viewport, &source, levels);
    expectTrue(!contains(refined), "large observed error subdivides visible leaf");
    expectTrue(std::any_of(refined.begin(), refined.end(), [&](const auto &leaf) {
        const int delta = leaf.zoom - chosen->zoom;
        return delta > 0 && (leaf.tile_x >> delta) == chosen->tile_x
            && (leaf.tile_y >> delta) == chosen->tile_y;
    }), "refinement retains visible descendants");
    for (const auto &original : baseline)
    {
        expectTrue(std::any_of(refined.begin(), refined.end(), [&](const auto &leaf) {
            const int delta = leaf.zoom - original.zoom;
            return delta >= 0 && (leaf.tile_x >> delta) == original.tile_x
                && (leaf.tile_y >> delta) == original.tile_y;
        }), "priority refinement preserves each ordinary leaf or visible descendants");
    }
    QSet<quint64> baseline_imagery;
    QSet<quint64> refined_imagery;
    for (const MapGlobeQuadtreeLeaf &leaf : baseline)
    {
        expectTrue(leaf.imagery_zoom == leaf.zoom, "ordinary leaf uses its own imagery");
        baseline_imagery.insert(MapGlobeSurfaceScene::positionKey(leaf.zoom, leaf.tile_x, leaf.tile_y));
    }
    int geometry_only = 0;
    for (const MapGlobeQuadtreeLeaf &leaf : refined)
    {
        const int delta = leaf.zoom - leaf.imagery_zoom;
        expectTrue(delta >= 0, "imagery target cannot be finer than geometry");
        if (delta < 0) continue;
        if (delta > 0) ++geometry_only;
        refined_imagery.insert(MapGlobeSurfaceScene::positionKey(
            leaf.imagery_zoom, leaf.tile_x >> delta, leaf.tile_y >> delta));
    }
    expectTrue(geometry_only > 0, "SSE creates geometry-only descendants");
    expectTrue(refined_imagery == baseline_imagery, "SSE preserves exactly the ordinary imagery target set");
    expectTrue(refined.size() <= MapGlobeSurfaceScene::MaximumLeafCount,
               "priority refinement respects the leaf budget");
    expectTrue(source.requests == 0, "selection never initiates network requests");
    scene.setBenchmarkTerrainError(0.0);
    expectTrue(contains(scene.selectVisibleLeaves(model, viewport, &source, levels)),
               "disabling refinement restores ordinary leaf despite high error");

    // Check the actual retained surface as well as the scene selection:
    // geometry requests and texture addresses must stay separate.
    MapGlobeSurfacePreparation preparation(&model);
    preparation.setTerrainRepository(&source);
    preparation.setTerrainDetailReductionSource([] { return 1; });
    preparation.setBenchmarkForeshortening(0.125);
    preparation.setBenchmarkTerrainError(4.0);
    expectTrue(preparation.prepareVisibleWindow(viewport), "prepare refined geometry window");
    QSet<quint64> prepared_imagery;
    int prepared_geometry_only = 0;
    for (const MapGlobeSurfaceTile &tile : preparation.windowTiles())
    {
        const int delta = tile.zoom - tile.imagery_zoom;
        expectTrue(delta >= 0, "prepared imagery zoom cannot exceed geometry zoom");
        if (delta < 0) continue;
        if (delta > 0) ++prepared_geometry_only;
        const int x = tile.tile_x >> delta;
        const int y = tile.tile_y >> delta;
        prepared_imagery.insert(MapGlobeSurfaceScene::positionKey(tile.imagery_zoom, x, y));
        expectTrue(tile.imagery_key == model.tileCacheKey(x, y, tile.imagery_zoom),
                   "prepared key addresses the inherited imagery tile");
        expectTrue(tile.terrain_zoom == levels.terrainZoomForImageryZoom(tile.zoom),
                   "terrain level still follows geometry zoom");
    }
    expectTrue(prepared_geometry_only > 0 && prepared_imagery == baseline_imagery,
               "retained geometry shares baseline imagery targets");
    preparation.refreshImageryKeys();
    for (const MapGlobeSurfaceTile &tile : preparation.windowTiles())
    {
        const int delta = tile.zoom - tile.imagery_zoom;
        if (delta < 0) continue;
        expectTrue(tile.imagery_key == model.tileCacheKey(tile.tile_x >> delta, tile.tile_y >> delta, tile.imagery_zoom),
                   "provider refresh preserves inherited imagery target");
    }
    preparation.setBenchmarkTerrainError(0.0);
    expectTrue(preparation.prepareVisibleWindow(viewport), "restore ordinary window");
    for (const MapGlobeSurfaceTile &tile : preparation.windowTiles())
        expectTrue(tile.imagery_zoom == tile.zoom, "disabling SSE restores ordinary imagery targets");
}

void testCollisionMeshWindow()
{
    const QSize viewport(1280, 720);
    constexpr double lon = 8.6821, lat = 50.1109;
    MapModel model;
    model.setCenter(lon, lat);
    model.setViewMode(MapViewMode::Globe, viewport);
    model.setViewGlobeDistanceM(5000.0);

    const GeoWgs84Ellipsoid::EcefPositionD ecef =
        GeoWgs84Ellipsoid::geodeticToEcefD(lon, lat, 0.0);
    const auto frame = MapGlobePhysicsFrame::fromEcefOrigin(
        {ecef.x, ecef.y, ecef.z}, lon, lat);
    expectTrue(frame.has_value(), "valid local collision frame");
    if (!frame) return;

    MapGlobeSurfacePreparation preparation(&model);
    preparation.setRenderOriginEcef(ecef);
    expectTrue(!preparation.collisionMeshForWindowTile(0, *frame),
               "dirty or absent terrain cannot be exported");
    expectTrue(preparation.prepareVisibleWindow(viewport), "prepare collision source window");

    bool found = false;
    for (qsizetype i = 0; i < preparation.windowTiles().size(); ++i)
    {
        const auto mesh = preparation.collisionMeshForWindowTile(i, *frame);
        if (!mesh) continue;
        const MapGlobeSurfaceTile &tile = preparation.windowTiles().at(i);
        expectTrue(mesh->vertices.size() == std::size_t(mapGlobeTileGridVertexCount(tile.grid_cell_count)),
                   "collision export excludes skirt vertices");
        expectTrue(mesh->indices.size() == std::size_t(tile.surfaceIndexCount()),
                   "collision export excludes skirt triangles");
        const MapGlobeSurfaceVertex &v = preparation.windowVertices().at(tile.first_vertex);
        const auto expected = frame->renderRelativeToLocal({ecef.x, ecef.y, ecef.z}, {v.x, v.y, v.z});
        expectTrue(std::hypot(mesh->origin.x - expected.x, mesh->origin.y - expected.y,
                              mesh->origin.z - expected.z) < 1e-6,
                   "collision body origin corresponds to retained vertex");
        found = true;
        break;
    }
    expectTrue(found, "at least one nearby window tile exports collision geometry");
    expectTrue(!preparation.collisionMeshForWindowTile(-1, *frame),
               "negative collision tile index rejected");
    expectTrue(!preparation.collisionMeshForWindowTile(preparation.windowTiles().size(), *frame),
               "out of range collision tile index rejected");
    preparation.setRenderOriginEcef({ecef.x + 10, ecef.y, ecef.z});
    expectTrue(!preparation.collisionMeshForWindowTile(0, *frame),
               "stale vertex pool rejected during render-origin rebase");
}

void testPreparationUsesSource()
{
    FakeTerrainSource source;
    MapModel model;
    model.setCenter(8.6821, 50.1109);
    model.setViewMode(MapViewMode::Globe, QSize(1280, 720));
    model.setViewGlobeDistanceM(5000.0);

    MapGlobeSurfacePreparation preparation(&model);
    int reduction = 2;
    const std::function<int()> reduction_source = [&reduction]() { return reduction; };
    preparation.setTerrainDetailReductionSource(reduction_source);
    preparation.setTerrainRepository(&source);
    expectTrue(preparation.terrainRepository() == &source, "the preparation keeps its tile source");

    // The levels are refreshed with each view request.
    expectTrue(preparation.requestTerrainForCurrentView(QSize(1280, 720)),
               "a view request runs with a source and a viewport");
    expectTrue(preparation.terrainLevels().detail_reduction == 2
                   && preparation.terrainLevels().maximum_zoom == 14,
               "the preparation's levels use the source's dataset and the injected reduction");
    expectTrue(source.requests > 0, "a close globe view requests DEM tiles from the source");
    for (const MapTerrainTileAddress &address : source.requested_addresses)
        expectTrue(address.zoom >= 8, "without an overview, no coarse fallback requests");

    MapGlobeTerrainNavigation navigation(&model);
    navigation.setTerrainRepository(&source);
    navigation.setTerrainDetailReductionSource(reduction_source);
    navigation.setSurfacePreparation(&preparation);
    expectTrue(true, "navigation accepts the same source and reduction");
}

void testNativeSurfaceReplacement(bool reduced_normalized=false)
{
    class NativeSource : public FakeTerrainSource
    {
    public:
        bool supportsNativeDemGrid() const override { return true; }
        std::shared_ptr<const MapNativeDemGrid> nativeDemGrid(
            const QString &id,MapNativeDemWindowAddress address) const override
        {
            if (!address.valid()) return {};
            const auto b=mapNativeDemWindowBounds(address);
            constexpr double step=1.0/3600;
            const double x=std::floor(b.west/step),y=std::floor(-b.north/step);
            auto result=std::make_shared<MapNativeDemGrid>();
            result->dataset=id;
            result->vertical_datum=MapTerrainVerticalDatum::Egm2008;
            result->geometry={x*step,-y*step,step,step,
                int(std::ceil(b.east/step)-x)+1,int(std::ceil(-b.south/step)-y)+1};
            result->elevations_m.assign(result->geometry.sampleCount(),25.f);
            return result;
        }
    } source;
    // Keep every selected normalized terrain level below its catalog maximum
    // in the second run, independently of exact quadtree split decisions.
    if (reduced_normalized) source.dataset.maximum_zoom=MapModel::MaxTileZoom;
    const QSize viewport(800,600);
    MapModel model;
    model.setCenter(18,12);
    model.setViewMode(MapViewMode::Globe,viewport);
    model.setViewGlobePitchDeg(80);
    model.setViewGlobeZoomLevel(19,viewport);
    MapGlobeSurfacePreparation preparation(&model);
    preparation.setTerrainRepository(&source);
    if (reduced_normalized)
        preparation.setTerrainDetailReductionSource([] { return 3; });
    preparation.setWireframeVisible(true);
    preparation.setRenderOriginEcef(GeoWgs84Ellipsoid::geodeticToEcefD(18,12,0));
    expectTrue(preparation.prepareVisibleWindow(viewport),"prepare high detail native test view");
    const auto verifyWireframe=[&] {
        qsizetype wire_vertices=preparation.capIndices().size()*2;
        for (const auto &tile:preparation.windowTiles())
            wire_vertices+=tile.native_dem?tile.native_wire_indices.size():tile.surfaceIndexCount()*2;
        expectTrue(preparation.wireframeVertices().size()==wire_vertices,
                   "wireframe uses native source edges and ordinary fallback triangles");
    };
    verifyWireframe();
    bool more=false;
    expectTrue(preparation.applyNativeTerrainMeshes(&more),"native tiles replace normalized mesh");
    verifyWireframe();
    for (auto &tile:preparation.windowTiles())
    {
        if (!tile.native_dem) continue;
        expectTrue(!tile.native_wire_indices.isEmpty() && tile.native_wire_indices.size()%2==0,
                   "native DEM has original wire edges");
        for (auto index:tile.native_wire_indices)
            expectTrue(index<tile.native_surface_vertex_count,"native wire index references surface");
        if (reduced_normalized)
            expectTrue(tile.terrain_zoom<preparation.terrainLevels().maximum_zoom,
                       "native mesh does not depend on maximum normalized terrain LOD");
        expectTrue(tile.vertex_count>tile.native_surface_vertex_count
                   && tile.meshIndices().size()==tile.index_count,
                   "native surface and skirts retained in common window pool");
        CoordinateWGS84 point;
        point.longitude_deg=GeoWebMercator::tileXToLon(tile.tile_x+.5,tile.zoom);
        point.latitude_deg=GeoWebMercator::tileYToLat(tile.tile_y+.5,tile.zoom);
        double h=0;
        expectTrue(preparation.drawnSurfaceHeightAt(point,500,&h)==
                   MapGlobeSurfacePreparation::DrawnSurfaceHeight::Relief && std::abs(h-25)<.2,
                   "native retained triangles used for height queries");
        MapGlobeSurfacePreparation::DrawnTile covering;
        preparation.drawnSurfaceHeightAt(point,500,&h,&covering);
        expectTrue(preparation.drawnTileUnchanged(covering),"heights stay valid while their tile does");
        preparation.restoreRegularTopology(&tile);
        expectTrue(!preparation.drawnTileUnchanged(covering),"and end with its mesh");
        preparation.refreshWireframeTopology();
        expectTrue(!tile.native_dem && tile.vertex_count==mapGlobeTileVertexCount(tile.grid_cell_count),
                   "native GPU allocation fallback restores regular vertex layout");
        verifyWireframe();
        return;
    }
    expectTrue(false,"at least one native tile visible");
}

void testOverviewFallbackRequests()
{
    FakeTerrainSource source;
    source.dataset.minimum_zoom = 0;
    source.dataset.native_minimum_zoom = 8;
    MapModel model;
    const QSize viewport(1280, 720);
    model.setCenter(8.6821, 50.1109);
    model.setViewMode(MapViewMode::Globe, viewport);
    model.setViewGlobeDistanceM(5000.0);
    MapGlobeSurfacePreparation preparation(&model);
    preparation.setTerrainRepository(&source);
    preparation.setBenchmarkTerrainError(0.0);
    preparation.setBenchmarkForeshortening(0.125);
    expectTrue(preparation.requestTerrainForCurrentView(viewport), "overview fallback view request");

    QSet<QString> native_targets;
    QSet<QString> expected;
    QSet<QString> overview_targets;
    MapTerrainTileAddress first_overview;
    for (const MapGlobeSurfaceTile &tile : preparation.windowTiles())
    {
        if (tile.terrain_zoom < 0 || tile.terrain_key.isEmpty())
            continue;
        expected.insert(tile.terrain_key);
        if (tile.terrain_zoom < 8)
            continue;
        native_targets.insert(tile.terrain_key);
        const int shift = tile.zoom - 7;
        const MapTerrainTileAddress address{7, quint32(tile.tile_x) >> shift,
                                            quint32(tile.tile_y) >> shift};
        first_overview = address;
        const QString key = mapTerrainTileKey(source.dataset.dataset, address);
        overview_targets.insert(key);
        expected.insert(key);
    }
    expectTrue(!native_targets.isEmpty() && !overview_targets.isEmpty(), "fixture has native targets and overview ancestors");
    QSet<QString> actual;
    bool native_requested = false;
    bool overview_before_native = true;
    for (const MapTerrainTileAddress &address : source.requested_addresses)
    {
        const QString key = mapTerrainTileKey(source.dataset.dataset, address);
        if (address.zoom >= 8)
            native_requested = true;
        if (overview_targets.contains(key) && native_requested)
            overview_before_native = false;
        actual.insert(key);
    }
    expectTrue(actual == expected && actual.size() == source.requested_addresses.size(),
               "request exact targets plus deduplicated overview, no extra native levels");
    expectTrue(overview_before_native, "request local overview before native misses");

    source.cached_tile.address = first_overview;
    source.cached_tile.dataset = source.dataset.dataset;
    source.cached_tile.vertical_datum = MapTerrainVerticalDatum::Egm2008;
    source.cached_tile.elevations_m.fill(123.0f, MapTerrainTileSampleCount);
    source.has_cached_tile = true;
    source.requested_addresses.clear();
    preparation.requestMissingTerrainTiles();
    QSet<QString> after_cache;
    for (const MapTerrainTileAddress &address : source.requested_addresses)
        after_cache.insert(mapTerrainTileKey(source.dataset.dataset, address));
    expected.remove(mapTerrainTileKey(source.dataset.dataset, first_overview));
    expectTrue(after_cache == expected, "cached overview is not requested again and native targets remain");
}

// The actual mesh joins NE and SW. Sampling a non-planar quad must use
// those triangles rather than the opposite diagonal or a bilinear blend.
void testNavigationTriangleInterpolation()
{
    FakeTerrainSource source;
    source.has_cached_tile = true;
    source.cached_tile.address = {14, 8192, 8192};
    source.cached_tile.dataset = source.dataset.dataset;
    source.cached_tile.nominal_resolution_m = 30.0;
    source.cached_tile.elevations_m.fill(100.0f, MapTerrainTileSampleCount);
    source.cached_tile.elevations_m[1] = 300.0f;
    source.cached_tile.elevations_m[MapTerrainTileGridSize] = 500.0f;
    source.cached_tile.elevations_m[MapTerrainTileGridSize + 1] = 1200.0f;
    MapModel model;
    MapGlobeTerrainNavigation navigation(&model);
    navigation.setTerrainRepository(&source);
    const auto check = [&](double u, double v, double expected)
    {
        CoordinateWGS84 coordinate;
        coordinate.longitude_deg = GeoWebMercator::tileXToLon(8192.0 + u / MapTerrainTileCellCount, 14);
        coordinate.latitude_deg = GeoWebMercator::tileYToLat(8192.0 + v / MapTerrainTileCellCount, 14);
        double elevation = 0.0, cell_size = 0.0;
        expectTrue(navigation.terrainElevationAtCoordinate(coordinate, &elevation, &cell_size)
                       && std::abs(elevation - expected) < 1e-5 && cell_size > 0.0,
                   "navigation samples the mesh's NE-SW triangles");
    };
    check(0.25, 0.25, 250.0);
    check(0.5, 0.5, 400.0);
    check(0.75, 0.75, 800.0);
    check(0.75, 0.25, 350.0);
    check(0.25, 0.75, 450.0);
    check(1.0, 1.0, 1200.0);
}

// The rig's eye height above the ellipsoid (as the renderer builds it).
double eyeHeightM(const MapModel &model)
{
    const GeoWgs84Ellipsoid::EcefPositionD eye = GeoWgs84Ellipsoid::orbitCameraEyeEcefD(
        model.centerLon(), model.centerLat(), model.viewGlobeYawDeg(),
        std::clamp(model.viewGlobePitchDeg(), MapModel::MinViewGlobeFreeLookPitchDeg,
                   MapModel::MaxViewGlobePitchDeg),
        std::max(MapModel::MinViewGlobeDistanceM, model.viewGlobeDistanceM()),
        model.viewGlobeVerticalOffsetM(), model.viewGlobeCameraCollisionLiftM());
    double lon_deg = 0.0;
    double lat_deg = 0.0;
    double height_m = 0.0;
    GeoWgs84Ellipsoid::ecefToGeodetic(eye, &lon_deg, &lat_deg, &height_m);
    return height_m;
}

// State machine: free look turns with a frozen target, then pans with
// terrain following that keeps the eye's height above the ground (flat
// ground here: the eye must neither sink nor rise, also after a look up that
// put the target high above the eye).
void testAdaptiveTerrainWorkerTopology()
{
    MapTerrainMeshRequest request;
    request.terrain_available = true;
    request.terrain_zoom = 14;
    request.imagery_zoom = 14;
    request.tile_x = request.virtual_x = 8538;
    request.y = 5851;
    request.terrain_tile.address = MapTerrainTileAddress{14, 8538, 5851};
    request.terrain_tile.elevations_m.fill(1000.0f, MapTerrainTileSampleCount);
    request.terrain_tile.minimum_elevation_m = 1000.0f;
    request.terrain_tile.maximum_elevation_m = 1000.0f;
    const GeoWgs84Ellipsoid::EcefPositionD origin = GeoWgs84Ellipsoid::geodeticToEcefD(
        GeoWebMercator::tileXToLon(8538.5, 14), GeoWebMercator::tileYToLat(5851.5, 14), 0.0);
    request.globe_render_origin_x = origin.x;
    request.globe_render_origin_y = origin.y;
    request.globe_render_origin_z = origin.z;
    const MapTerrainMeshResult regular = buildTerrainMeshResult(request);
    expectTrue(regular.adaptive_indices.isEmpty(), "default worker retains regular topology");
    request.adaptive_tolerance_m = 8.0;
    const MapTerrainMeshResult adaptive = buildTerrainMeshResult(request);
    expectTrue(adaptive.vertices.size() == regular.vertices.size(), "adaptive topology keeps vertex ABI");
    expectTrue(adaptive.adaptive_surface_index_count > 0
        && adaptive.adaptive_surface_index_count < mapGlobeTileGridIndexCount(64),
        "adaptive worker reduces surface indices");
    const QVector<quint16> &reference = mapGlobeTileIndices(64);
    const int skirt_count = mapGlobeTileIndexCount(64) - mapGlobeTileGridIndexCount(64);
    const bool size_ok = adaptive.adaptive_indices.size() == adaptive.adaptive_surface_index_count + skirt_count;
    expectTrue(size_ok, "adaptive worker retains skirt index count");
    if (size_ok)
    {
        bool same = true;
        for (int i = 0; i < skirt_count; ++i)
            same = same && adaptive.adaptive_indices.at(adaptive.adaptive_surface_index_count + i)
                == reference.at(mapGlobeTileGridIndexCount(64) + i);
        expectTrue(same, "adaptive worker keeps exact regular skirt indices");
    }
    MapGlobeSurfaceTile tile;
    tile.grid_cell_count = 64;
    tile.adaptive_indices = adaptive.adaptive_indices;
    tile.adaptive_surface_index_count = adaptive.adaptive_surface_index_count;
    tile.adaptive_index_revision = 123;
    tile.index_count = int(tile.adaptive_indices.size());
    expectTrue(tile.surfaceIndexCount() == adaptive.adaptive_surface_index_count,
        "retained tile exposes adaptive surface range");
    MapGlobeSurfacePreparation preparation(nullptr);
    tile.collision_revision = 777;
    preparation.restoreRegularTopology(&tile);
    expectTrue(tile.collision_revision != 0 && tile.collision_revision != 777,
               "adaptive fallback invalidates the collision body revision");
    const quint64 regular_revision = tile.collision_revision;
    preparation.restoreRegularTopology(&tile);
    expectTrue(tile.collision_revision == regular_revision,
               "already regular topology retains its collision body revision");
    expectTrue(tile.adaptive_indices.isEmpty() && tile.adaptive_index_revision == 0
        && tile.index_count == mapGlobeTileIndexCount(64)
        && tile.surfaceIndexCount() == mapGlobeTileGridIndexCount(64),
        "allocation fallback restores regular CPU topology");
}

void testFreeLookFollow()
{
    FakeTerrainSource source;
    MapModel model;
    model.setCenter(8.6821, 50.1109);
    model.setViewMode(MapViewMode::Globe, QSize(1280, 720));
    model.setViewGlobeDistanceM(5000.0);
    model.setViewGlobePitchDeg(30.0);

    MapGlobeTerrainNavigation navigation(&model);
    navigation.setTerrainRepository(&source);
    navigation.setViewportSize(QSize(1280, 720));
    navigation.syncCameraHeight(false);
    const double orbit_eye_height_m = eyeHeightM(model);

    model.beginView3dRotateInteraction();
    model.setViewGlobeLookDepressionDeg(-30.0);
    navigation.syncCameraHeight(false);
    model.endView3dRotateInteraction();
    expectTrue(model.viewGlobeCameraMode() == MapGlobeCameraMode::FreeLook
                   && model.viewGlobePitchDeg() < 0.0,
               "the look up put the target above the eye");
    expectTrue(std::abs(eyeHeightM(model) - orbit_eye_height_m) < 0.01, "the look keeps the eye in place");

    navigation.syncCameraHeight(false);
    expectTrue(std::abs(eyeHeightM(model) - orbit_eye_height_m) < 0.01,
               "ending the look keeps the eye's height (follow height captured)");
    expectTrue(!navigation.following(), "nothing left to follow on flat ground");

    model.setCenter(8.70, 50.12);
    navigation.syncCameraHeight(false);
    expectTrue(std::abs(eyeHeightM(model) - orbit_eye_height_m) < 0.01,
               "panning in free look keeps the eye's height above the ground");

    // Back to the orbit: its 0..90 lock, following from the DEM under the eye.
    model.beginView3dRotateInteraction();
    model.setViewGlobeCameraMode(MapGlobeCameraMode::Orbit);
    model.endView3dRotateInteraction();
    expectTrue(model.viewGlobePitchDeg() >= MapModel::MinViewGlobePitchDeg,
               "the orbit restores its tilt lock");
}
}

// Somebody on the ground who looks at hills far away.
void testDepthRanges()
{
    const QSize viewport(1600, 700);
    MapModel model;
    model.setViewMode(MapViewMode::Globe, viewport);
    const MapGlobeWalking walking(78.1, 11.2, 300.0, 0.0);
    model.setGlobeEyePose(walking.eyePose());
    MapGlobeCamera camera;
    camera.setViewportSize(viewport);
    camera.syncFromMapModel(model);
    camera.updateRenderOrigin();
    MapGlobeCameraBasis basis;
    const QMatrix4x4 whole = camera.viewProjectionMatrix(&basis);
    const QVector3D forward = QVector3D::crossProduct(basis.up, basis.right).normalized();
    const std::vector<MapGlobeCamera::DepthRange> ranges = camera.depthRanges();
    expectTrue(ranges.size() >= 2 && ranges.back().near_m < 0.11 && ranges.front().far_m > 50000.0, "from the eyes to the horizon");
    for (std::size_t i = 0; i + 1 < ranges.size(); ++i)
        expectTrue(ranges[i].near_m < ranges[i + 1].far_m && ranges[i].near_m > 0.99 * ranges[i + 1].far_m, "no gap between them");
    const std::function<double(const QMatrix4x4 &, double)> depth = [&](const QMatrix4x4 &matrix, double metres)
    {
        const QVector4D clip = matrix * QVector4D(basis.eye + forward * float(metres) + basis.right * float(0.2 * metres), 1.0f);
        return 0.5 + 0.5 * double(clip.z()) / double(clip.w());
    };
    constexpr double Step = 1.0 / 16777216.0; // 24 bits
    expectTrue(depth(whole, 10020.0) - depth(whole, 10000.0) < 2.0 * Step, "one range does not tell 20 m apart at 10 km");
    for (const double metres : {0.5, 20.0, 700.0, 10000.0, 60000.0})
    {
        bool told = false;
        for (const MapGlobeCamera::DepthRange &range : ranges)
        {
            if (metres < range.near_m || 1.002 * metres > range.far_m)
                continue;
            told = told || depth(range.view_projection, 1.002 * metres) - depth(range.view_projection, metres) > 50.0 * Step;
            const QVector4D a = range.view_projection * QVector4D(basis.eye + forward * float(metres) + basis.up, 1.0f);
            const QVector4D b = whole * QVector4D(basis.eye + forward * float(metres) + basis.up, 1.0f);
            expectTrue(std::abs(a.y() / a.w() - b.y() / b.w()) < 1e-5, "the same picture");
        }
        expectTrue(told, "with plenty of room in its range");
    }
}

int main()
{
    if (!MapGlobeTerrainPhysics::enabled())
    {
        MapModel model;
        MapGlobeSurfacePreparation surface(&model);
        MapGlobeTerrainPhysics physics;
        MapGlobeWalking walking(8.0, 50.0, 100.0, 0.0);
        expectTrue(physics.advanceWalking(surface, walking, 0, 1, 1, false)
                       == MapGlobeWalkingStep::Unavailable,
                   "physics-disabled host can retain its kinematic walking path");
        expectTrue(walking.latitudeDeg() == 50.0 && walking.groundHeightM() == 100.0,
                   "disabled physics leaves walking state untouched");
    }
    testFixedEyeCamera();
    testDepthRanges();
    testWalkCameraTransition();
    testTerrainLevels();
    testForeshorteningFloor();
    testTerrainErrorRefinesVisibleLeaf();
    testPreparationUsesSource();
    qputenv("AOWIS_GLOBE_NATIVE_DEM","1");
    testNativeSurfaceReplacement();
    testNativeSurfaceReplacement(true);
    testCollisionMeshWindow();
    testOverviewFallbackRequests();
    testNavigationTriangleInterpolation();
    testFreeLookFollow();
    testAdaptiveTerrainWorkerTopology();
    if (g_failures != 0)
    {
        std::fprintf(stderr, "%d of %d globe terrain checks failed\n", g_failures, g_checks);
        return 1;
    }
    std::printf("PASS: %d globe terrain checks\n", g_checks);
    return 0;
}
