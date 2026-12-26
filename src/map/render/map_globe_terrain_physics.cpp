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
constexpr double CollisionRadiusM = 250.0;
// A temporary terrain-only world can safely be rebuilt after a long walk
// or teleport. Dynamic bodies will need explicit migration in a later step.
constexpr double PhysicsFrameRadiusM = 2000.0;

double tileDistanceM(const MapGlobeSurfaceTile &tile, double lon, double lat)
{
    const double x = GeoWebMercator::lonToTileX(lon, tile.zoom);
    const double y = GeoWebMercator::latToTileY(lat, tile.zoom);
    // Compare to the nearest wrapped tile rectangle, not its centre:
    // nearby ground may belong to a tile whose centre is much farther away.
    const double left = GeoWebMercator::nearestWrappedTileX(tile.tile_x + 0.5, x, tile.zoom) - 0.5;
    const double dx = std::max({left - x, 0.0, x - (left + 1.0)});
    const double dy = std::max({double(tile.tile_y) - y, 0.0, y - (tile.tile_y + 1.0)});
    const double scale = GeoWebMercator::metersPerPixel(lat, tile.zoom) * GeoWebMercator::TileSize;
    return std::hypot(dx, dy) * scale;
}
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

    struct Candidate { MapGlobeTerrainBodyCache::Tile tile; double distance; };
    std::vector<Candidate> nearby;
    const QVector<MapGlobeSurfaceTile> &tiles = surface.windowTiles();
    for (qsizetype i = 0; i < tiles.size(); ++i)
    {
        const MapGlobeSurfaceTile &tile = tiles.at(i);
        if (tile.is_cap || tile.collision_revision == 0)
            continue;
        const double distance = tileDistanceM(tile, lon, lat);
        if (std::isfinite(distance) && distance <= CollisionRadiusM)
            nearby.push_back({{MapGlobeSurfaceScene::positionKey(tile.zoom, tile.tile_x, tile.tile_y),
                               tile.collision_revision, std::size_t(i)}, distance});
    }
    std::sort(nearby.begin(), nearby.end(),
        [](const Candidate &a, const Candidate &b) {
            return a.distance != b.distance ? a.distance < b.distance : a.tile.key < b.tile.key;
        });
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
    return this->impl->cache.sync(this->impl->world, desired, [&](std::size_t index) {
        return surface.collisionMeshForWindowTile(qsizetype(index), this->impl->frame);
    });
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
}

std::size_t MapGlobeTerrainPhysics::bodyCount() const
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    return this->impl ? this->impl->cache.bodyCount() : 0;
#else
    return 0;
#endif
}
