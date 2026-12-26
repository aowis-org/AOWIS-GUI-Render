#include "map/render/map_globe_terrain_physics.h"

#ifdef AOWIS_RENDER_HAS_PHYSICS
#include "geo/geo_web_mercator.h"
#include "map/render/map_globe_picking.h"
#include "map/render/map_globe_surface_preparation.h"
#include "map/render/map_globe_terrain_body_cache.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <QDebug>
#include <vector>

namespace
{
// A temporary terrain-only world can safely be rebuilt after a long walk
// or teleport. Dynamic bodies will need explicit migration in a later step.
constexpr double PhysicsFrameRadiusM = 2000.0;
}

struct MapGlobeTerrainPhysics::Impl
{
    explicit Impl(const MapGlobePhysicsFrame &local_frame) : frame(local_frame) {}
    MapGlobePhysicsFrame frame;
    aowis::physics::World world;
    MapGlobeTerrainBodyCache cache;
};
#else
struct MapGlobeTerrainPhysics::Impl {};
#endif

MapGlobeTerrainPhysics::MapGlobeTerrainPhysics() = default;
MapGlobeTerrainPhysics::~MapGlobeTerrainPhysics() = default;

bool MapGlobeTerrainPhysics::sync(const MapGlobeSurfacePreparation &surface, const MapGlobeEyePose &eye)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    this->coverage_ready = false;
    if (!eye.ground_walk)
    {
        reset();
        return false;
    }
    const aowis::physics::Vector ecef{eye.eye.x, eye.eye.y, eye.eye.z};
    double lon = 0.0, lat = 0.0;
    if (!std::isfinite(ecef.x) || !std::isfinite(ecef.y) || !std::isfinite(ecef.z)
        || !GeoWgs84Ellipsoid::ecefToGeodetic(eye.eye, &lon, &lat)
        || !std::isfinite(lon) || !std::isfinite(lat)
        || std::abs(lat) > GeoWebMercator::MaximumLatitude)
    {
        reset();
        return false;
    }
    if (this->initialization_failed)
        return false;
    if (this->impl)
    {
        const auto local = this->impl->frame.toLocal(ecef);
        if (std::hypot(local.x, local.y, local.z) > PhysicsFrameRadiusM)
            reset();
    }
    if (surface.windowDirty())
    {
        // Old render-origin geometry must never be exported. Retain the
        // physics frame but drop its terrain bodies until the window is valid.
        if (this->impl)
            this->impl->cache.clear(this->impl->world);
        return false;
    }

    const auto coverage = MapGlobeWalkCoverage::fromMercator(
        GeoWebMercator::lonToTileX(lon, 0), GeoWebMercator::latToTileY(lat, 0),
        GeoWebMercator::metersPerPixel(lat, 0) * GeoWebMercator::TileSize);
    if (!coverage)
    {
        reset();
        return false;
    }
    struct Candidate { MapGlobeTerrainBodyCache::Tile tile; double distance; };
    std::vector<Candidate> nearby;
    const QVector<MapGlobeSurfaceTile> &tiles = surface.windowTiles();
    bool terrain_ready = !surface.terrainRepository() || surface.terrainLevels().enabled();
    for (qsizetype i = 0; i < tiles.size(); ++i)
    {
        const MapGlobeSurfaceTile &tile = tiles.at(i);
        if (!tile.physics_coverage || tile.is_cap)
            continue;
        const double distance = coverage->distanceM(tile.zoom, tile.tile_x, tile.tile_y);
        if (tile.collision_revision == 0 || !std::isfinite(distance))
        {
            terrain_ready = false;
            continue;
        }
        // Coarse stand-ins and temporary flat patches may collide, but
        // dynamic motion should wait for the real DEM where one is expected.
        if (!tile.terrain_key.isEmpty() &&
            (!tile.terrain_mesh_applied || !tile.terrain_mesh_has_relief))
            terrain_ready = false;
        nearby.push_back({{MapGlobeSurfaceScene::positionKey(tile.zoom, tile.tile_x, tile.tile_y),
                           tile.collision_revision, std::size_t(i)}, distance});
    }
    std::sort(nearby.begin(), nearby.end(),
        [](const Candidate &a, const Candidate &b) {
            return a.distance != b.distance ? a.distance < b.distance : a.tile.key < b.tile.key;
        });
    if (nearby.size() > MapGlobeTerrainBodyCache::MaximumBodies)
        terrain_ready = false;
    std::vector<MapGlobeTerrainBodyCache::Tile> desired;
    desired.reserve(std::min(nearby.size(), MapGlobeTerrainBodyCache::MaximumBodies));
    for (const Candidate &candidate : nearby)
    {
        if (desired.size() == MapGlobeTerrainBodyCache::MaximumBodies)
            break;
        desired.push_back(candidate.tile);
    }

    if (!this->impl && !desired.empty())
    {
        const auto frame = MapGlobePhysicsFrame::fromEcefOrigin(ecef, lon, lat);
        if (!frame)
            return false;
        try
        {
            this->impl = std::make_unique<Impl>(*frame);
        }
        catch (const std::exception &error)
        {
            qWarning() << "Globe terrain physics initialization failed:" << error.what();
            this->initialization_failed = true;
            return false;
        }
    }
    if (!this->impl)
        return false;
    const bool pending = this->impl->cache.sync(this->impl->world, desired, [&](std::size_t index) {
        return surface.collisionMeshForWindowTile(qsizetype(index), this->impl->frame);
    });
    this->coverage_ready = !pending && terrain_ready && !desired.empty()
        && this->impl->cache.bodyCount() == desired.size();
    return pending;
#else
    (void)surface;
    (void)eye;
    return false;
#endif
}

void MapGlobeTerrainPhysics::reset()
{
    // World owns and destroys all remaining bodies, including cached terrain.
    this->impl.reset();
    this->initialization_failed = false;
    this->coverage_ready = false;
}

std::size_t MapGlobeTerrainPhysics::bodyCount() const
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    return this->impl ? this->impl->cache.bodyCount() : 0;
#else
    return 0;
#endif
}
