#include "map/render/map_globe_terrain_physics.h"

#ifdef AOWIS_RENDER_HAS_PHYSICS
#include "geo/geo_web_mercator.h"
#include "map/core/map_model.h"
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
// Rebuild the local frame after a long walk, preserving the published feet.
// Other dynamic bodies will need explicit migration in a later step.
constexpr double PhysicsFrameRadiusM = 2000.0;
}

struct MapGlobeTerrainPhysics::Impl
{
    explicit Impl(const MapGlobePhysicsFrame &local_frame) : frame(local_frame) {}
    MapGlobePhysicsFrame frame;
    aowis::physics::World world;
    MapGlobeTerrainBodyCache cache;
    aowis::physics::World::Character character = 0;
    bool check_spawn_height = true;
};
#else
struct MapGlobeTerrainPhysics::Impl {};
#endif

MapGlobeTerrainPhysics::MapGlobeTerrainPhysics() = default;
MapGlobeTerrainPhysics::~MapGlobeTerrainPhysics() = default;

bool MapGlobeTerrainPhysics::sync(const MapGlobeSurfacePreparation &surface, const MapGlobeEyePose &eye)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    const bool previously_ready = this->coverage_ready;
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
            this->impl.reset();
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
    const auto body_generation = this->impl->cache.bodyGeneration();
    const bool pending = this->impl->cache.sync(this->impl->world, desired, [&](std::size_t index) {
        return surface.collisionMeshForWindowTile(qsizetype(index), this->impl->frame);
    });
    this->coverage_ready = !pending && terrain_ready && !desired.empty()
        && this->impl->cache.bodyCount() == desired.size();
    if (!previously_ready || !this->coverage_ready ||
        body_generation != this->impl->cache.bodyGeneration())
        this->impl->check_spawn_height = true;
    return pending;
#else
    (void)surface;
    (void)eye;
    return false;
#endif
}

bool MapGlobeTerrainPhysics::enabled()
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    return true;
#else
    return false;
#endif
}

MapGlobeWalkingStep MapGlobeTerrainPhysics::advanceWalking(
    const MapGlobeSurfacePreparation &surface, MapGlobeWalking &walking,
    double right, double forward, double seconds, bool running)
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    using Step = MapGlobeWalkingStep;
    using aowis::physics::CharacterState;
    using aowis::physics::Vector;
    if (!this->coverage_ready || !this->impl || surface.windowDirty())
        return Step::Waiting;
    if (!std::isfinite(seconds) || seconds < 0.0 ||
        !std::isfinite(right) || !std::isfinite(forward))
        return Step::Unchanged;

    // On first entry, sample the actual retained terrain rather than the
    // potentially coarse elevation used for the initial camera placement.
    // When coverage resumes, only lift a player buried by new geometry;
    // otherwise preserve their feet, including an airborne position.
    if (this->impl->check_spawn_height)
    {
        CoordinateWGS84 coordinate;
        coordinate.longitude_deg = walking.longitudeDeg();
        coordinate.latitude_deg = walking.latitudeDeg();
        double height = 0.0;
        constexpr double ray_start = 9000.0 * MapModel::MaxView3dVerticalExaggeration + 1000.0;
        const auto kind = surface.drawnSurfaceHeightAt(coordinate, ray_start, &height);
        if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Unknown || !std::isfinite(height))
            return Step::Waiting;
        // Flat terrain uses the ellipsoid; its tessellated collider may
        // sit slightly lower. Gravity will settle the capsule onto it.
        if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Flat)
            height = 0.0;
        const bool relocate = !this->walking_started || walking.groundHeightM() < height - 0.25;
        if (relocate || this->impl->character == 0)
        {
            const double feet_height = relocate ? height + 0.05 : walking.groundHeightM();
            const auto feet = GeoWgs84Ellipsoid::geodeticToEcefD(
                walking.longitudeDeg(), walking.latitudeDeg(), feet_height);
            if (this->impl->character != 0)
                this->impl->world.removeCharacter(this->impl->character);
            this->impl->character = this->impl->world.addCharacter(
                this->impl->frame.toLocal({feet.x, feet.y, feet.z}));
            if (this->impl->character == 0)
                return Step::Waiting;
        }
        this->impl->check_spawn_height = false;
        this->walking_started = true;
    }
    if (this->impl->character == 0)
        return Step::Waiting;

    Vector velocity;
    // Reuse the existing configurable controls' speed/heading convention.
    // Project the current geographic tangent onto the fixed Jolt frame,
    // which remains independent of the frequently rebased render origin.
    const auto motion = MapGlobeWalkingMotion::offset(walking.headingDeg(), right, forward, 1.0, running);
    if (motion)
    {
        const auto frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(
            walking.longitudeDeg(), walking.latitudeDeg(), walking.groundHeightM());
        velocity = this->impl->frame.projectDirection({
            motion->east_m * frame.east.x() + motion->north_m * frame.north.x(),
            motion->east_m * frame.east.y() + motion->north_m * frame.north.y(),
            motion->east_m * frame.east.z() + motion->north_m * frame.north.z()});
        velocity.y = 0.0;
    }
    if (!this->impl->world.setCharacterVelocity(this->impl->character, velocity) ||
        !this->impl->world.advance(seconds))
        return Step::Waiting;

    CharacterState state;
    if (!this->impl->world.characterState(this->impl->character, state))
        return Step::Waiting;
    const Vector ecef = this->impl->frame.toEcef(state.feet);
    return walking.setFeetPosition({ecef.x, ecef.y, ecef.z}) ? Step::Moved : Step::Unchanged;
#else
    (void)surface;
    (void)walking;
    (void)right;
    (void)forward;
    (void)seconds;
    (void)running;
    return MapGlobeWalkingStep::Unavailable;
#endif
}

void MapGlobeTerrainPhysics::reset()
{
    // World owns and destroys all remaining bodies, including cached terrain.
    this->impl.reset();
    this->initialization_failed = false;
    this->coverage_ready = false;
    this->walking_started = false;
}

std::size_t MapGlobeTerrainPhysics::bodyCount() const
{
#ifdef AOWIS_RENDER_HAS_PHYSICS
    return this->impl ? this->impl->cache.bodyCount() : 0;
#else
    return 0;
#endif
}
