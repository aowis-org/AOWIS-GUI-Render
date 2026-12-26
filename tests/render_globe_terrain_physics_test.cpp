#include "geo/geo_wgs84_ellipsoid.h"
#include "geo/geo_web_mercator.h"
#include "map/core/map_model.h"
#include "map/render/map_globe_picking.h"
#include "map/render/map_globe_surface_preparation.h"
#include "map/render/map_globe_terrain_body_cache.h"
#include "map/render/map_globe_terrain_physics.h"

#include <algorithm>
#include <iostream>
#include <cmath>
#include <numbers>
#include <unordered_map>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Terrain physics integration failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return 1; \
} } while (false)

namespace
{
bool leafCovers(const MapGlobeQuadtreeLeaf &leaf, double lon, double lat)
{
    const int count = 1 << leaf.zoom;
    const int x = GeoWebMercator::wrapTileX(int(std::floor(GeoWebMercator::lonToTileX(lon, leaf.zoom))), leaf.zoom);
    const int y = std::clamp(int(std::floor(GeoWebMercator::latToTileY(lat, leaf.zoom))), 0, count - 1);
    return leaf.tile_x == x && leaf.tile_y == y;
}

bool coversFootprint(const QVector<MapGlobeQuadtreeLeaf> &leaves, double lon, double lat)
{
    // Test the centre, inner circle and outer circle in all directions.
    for (double radius : {0.0, 125.0, 250.0})
        for (int i = 0; i < 32; ++i)
        {
            const double angle = i * (2.0 * std::numbers::pi / 32.0);
            double x = lon, y = lat;
            if (!GeoWgs84Ellipsoid::offsetGeodetic(lon, lat, radius * std::cos(angle),
                                                  radius * std::sin(angle), &x, &y))
                return false;
            if (std::none_of(leaves.begin(), leaves.end(), [&](const MapGlobeQuadtreeLeaf &leaf) {
                    return leaf.physics_coverage && leafCovers(leaf, x, y);
                }))
                return false;
        }
    return true;
}

bool overlaps(const MapGlobeQuadtreeLeaf &a, const MapGlobeQuadtreeLeaf &b)
{
    const int z = std::min(a.zoom, b.zoom);
    return (a.tile_x >> (a.zoom-z)) == (b.tile_x >> (b.zoom-z))
        && (a.tile_y >> (a.zoom-z)) == (b.tile_y >> (b.zoom-z));
}

std::unordered_map<quint64, quint64> protectedRevisions(const MapGlobeSurfacePreparation &surface)
{
    std::unordered_map<quint64, quint64> revisions;
    for (const MapGlobeSurfaceTile &tile : surface.windowTiles())
        if (tile.physics_coverage)
            revisions.emplace(MapGlobeSurfaceScene::positionKey(tile.zoom, tile.tile_x, tile.tile_y),
                              tile.collision_revision);
    return revisions;
}
}

int main()
{
    const QSize viewport(1280, 720);
    constexpr double lon = 8.6821, lat = 50.1109;
    MapModel model;
    model.setCenter(lon, lat);
    model.setViewMode(MapViewMode::Globe, viewport);
    model.setViewGlobeDistanceM(5000.0);

    const GeoWgs84Ellipsoid::EcefPositionD ecef =
        GeoWgs84Ellipsoid::geodeticToEcefD(lon, lat, 2.0);
    MapGlobeEyePose eye;
    eye.eye = ecef;
    eye.ground_walk = true;
    model.setGlobeEyePose(eye);
    MapGlobeSurfacePreparation surface(&model);
    surface.setRenderOriginEcef(ecef);
    MapGlobeTerrainPhysics physics;
    CHECK(!physics.sync(surface, eye));
    CHECK(physics.bodyCount() == 0);
    CHECK(surface.prepareVisibleWindow(viewport));

    // The full retained window may be far larger than the collision radius.
    // The real Jolt world must accept nearby flattened terrain meshes.
    const auto settle = [&]() {
        for (std::size_t i = 0; i <= MapGlobeTerrainBodyCache::MaximumBodies /
                                      MapGlobeTerrainBodyCache::BuildBudget; ++i)
            if (!physics.sync(surface, eye)) return true;
        return false;
    };
    CHECK(settle());
    const std::size_t count = physics.bodyCount();
    CHECK(count > 0 && count <= MapGlobeTerrainBodyCache::MaximumBodies);
    CHECK(physics.coverageReady());
    CHECK(!physics.sync(surface, eye) && physics.bodyCount() == count);

    const auto revisions = protectedRevisions(surface);
    CHECK(revisions.size() == count);
    // Compare the actual retained collision tile IDs and revisions while
    // looking in the opposite direction: no body replacement is needed.
    eye.orientation = QQuaternion::fromAxisAndAngle(0.0f, 1.0f, 0.0f, 180.0f);
    model.setGlobeEyePose(eye);
    surface.prepareVisibleWindow(viewport);
    CHECK(protectedRevisions(surface) == revisions);
    CHECK(!physics.sync(surface, eye) && physics.bodyCount() == count && physics.coverageReady());

    // Render-origin rebasing invalidates old retained positions, not the
    // fixed physics anchor. No bodies may survive an invalid window.
    CHECK(surface.setRenderOriginEcef({ecef.x + 10, ecef.y, ecef.z}));
    CHECK(!physics.sync(surface, eye) && physics.bodyCount() == 0);
    CHECK(surface.prepareVisibleWindow(viewport));
    CHECK(protectedRevisions(surface) != revisions);
    CHECK(settle() && physics.bodyCount() > 0 && physics.coverageReady());

    eye.ground_walk = false;
    CHECK(!physics.sync(surface, eye) && physics.bodyCount() == 0 && !physics.coverageReady());
    eye.ground_walk = true;
    CHECK(settle() && physics.bodyCount() > 0);
    physics.reset();
    CHECK(physics.bodyCount() == 0 && !physics.coverageReady());

    // A highly magnified, high-latitude view crossing the date line must
    // retain the whole footprint without overlapping ordinary leaves.
    constexpr double seam_lon = 179.9999, seam_lat = 80.0;
    eye.eye = GeoWgs84Ellipsoid::geodeticToEcefD(seam_lon, seam_lat, 2.0);
    eye.magnification = 8.0;
    model.setCenter(seam_lon, seam_lat);
    model.setGlobeEyePose(eye);
    MapGlobeSurfaceScene scene;
    const auto leaves = scene.selectVisibleLeaves(model, viewport, nullptr, {});
    CHECK(coversFootprint(leaves, seam_lon, seam_lat));
    std::size_t protected_count = 0;
    for (qsizetype i = 0; i < leaves.size(); ++i)
    {
        if (!leaves.at(i).physics_coverage) continue;
        ++protected_count;
        for (qsizetype j = 0; j < leaves.size(); ++j)
            if (i != j) CHECK(!overlaps(leaves.at(i), leaves.at(j)));
    }
    CHECK(protected_count > 0 && protected_count <= MapGlobeTerrainBodyCache::MaximumBodies);
    return 0;
}
