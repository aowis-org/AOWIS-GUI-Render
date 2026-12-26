#include "geo/geo_wgs84_ellipsoid.h"
#include "map/core/map_model.h"
#include "map/render/map_globe_picking.h"
#include "map/render/map_globe_surface_preparation.h"
#include "map/render/map_globe_terrain_body_cache.h"
#include "map/render/map_globe_terrain_physics.h"

#include <iostream>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Terrain physics integration failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return 1; \
} } while (false)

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
    MapGlobeSurfacePreparation surface(&model);
    surface.setRenderOriginEcef(ecef);
    MapGlobeTerrainPhysics physics;
    CHECK(!physics.sync(surface, eye));
    CHECK(physics.bodyCount() == 0);
    CHECK(surface.prepareVisibleWindow(viewport));

    // The full retained window may be far larger than the collision radius.
    // The real Jolt world must accept nearby flattened terrain meshes.
    const auto settle = [&]() {
        for (int i = 0; i < 10; ++i)
            if (!physics.sync(surface, eye)) return true;
        return false;
    };
    CHECK(settle());
    const std::size_t count = physics.bodyCount();
    CHECK(count > 0 && count <= MapGlobeTerrainBodyCache::MaximumBodies);
    CHECK(!physics.sync(surface, eye) && physics.bodyCount() == count);

    CHECK(!surface.windowTiles().isEmpty());
    const quint64 first_revision = surface.windowTiles().front().collision_revision;
    CHECK(first_revision != 0);
    CHECK(!surface.prepareVisibleWindow(viewport));
    CHECK(surface.windowTiles().front().collision_revision == first_revision);

    // Render-origin rebasing invalidates old retained positions, not the
    // fixed physics anchor. No bodies may survive an invalid window.
    CHECK(surface.setRenderOriginEcef({ecef.x + 10, ecef.y, ecef.z}));
    CHECK(!physics.sync(surface, eye) && physics.bodyCount() == 0);
    CHECK(surface.prepareVisibleWindow(viewport));
    CHECK(surface.windowTiles().front().collision_revision != first_revision);
    CHECK(settle() && physics.bodyCount() > 0);

    eye.ground_walk = false;
    CHECK(!physics.sync(surface, eye) && physics.bodyCount() == 0);
    eye.ground_walk = true;
    CHECK(settle() && physics.bodyCount() > 0);
    physics.reset();
    CHECK(physics.bodyCount() == 0);
    return 0;
}
