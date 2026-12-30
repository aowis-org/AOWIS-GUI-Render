#ifndef MAP_BGFX_TERRAIN_LINE_MESH_H
#define MAP_BGFX_TERRAIN_LINE_MESH_H

#include "geo/geo_wgs84_ellipsoid.h"
#include "map/bgfx/map_bgfx_2d_projection.h"
#include "map/bgfx/map_bgfx_globe_height_cache.h"
#include "map/bgfx/map_bgfx_globe_icon_index.h"
#include "map/bgfx/map_bgfx_terrain_lines.h"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

// The vertices of MapBgfxTerrainLines, two for each point, and on the globe
// the heights of the terrain below them. No bgfx: MapBgfxTerrainLinesGpu
// uploads them.
class MapBgfxTerrainLineMesh
{
public:
    // vs_terrain_line.sc widens the line in screen pixels, along the angle
    // between the pieces before and after the point.
    struct Vertex
    {
        float position[3];
        float previous[3];
        float next[3];
        // Negative on the right side. 0: not to be drawn yet.
        float signed_width;
        float edge;
        // Of the position above the ellipsoid, in metres.
        float height;
    };
    // First and last point, the last one excluded.
    using Range = std::pair<std::size_t, std::size_t>;
    using Source = MapBgfxGlobeHeightCache::Source;

    // In Web Mercator world units.
    void buildFlat(const MapBgfxTerrainLines &lines);
    // In ECEF metres. Long pieces get more points, so that they follow the
    // terrain instead of cutting through it. Nothing is drawn before updateHeights().
    void buildGlobe(const MapBgfxTerrainLines &lines);

    // What the positions are relative to, so that floats are precise enough.
    MapBgfx2d::WorldPoint flatOrigin() const { return this->flat_origin; }
    GeoWgs84Ellipsoid::EcefPositionD globeOrigin() const { return this->globe_origin; }

    std::vector<Vertex> vertices() const { return vertices({0, this->points.size()}); }
    std::vector<Vertex> vertices(const Range &range) const;
    // Two triangles for each piece.
    std::vector<std::uint32_t> indices() const;
    std::size_t size() const { return this->points.size(); }

    // The terrain as it is drawn in this frame.
    struct Terrain
    {
        // Another one whenever something about it is different.
        std::uint64_t revision = 0;
        double vertical_exaggeration = 1.0;
        // The height the lines are drawn at, 0 where it is unknown, and the
        // tile it is from.
        std::function<double(double longitude, double latitude, Source *source)> height;
        std::function<bool(const Source &source)> unchanged;
    };
    struct Sight
    {
        MapBgfxGlobeIconIndex::Frustum frustum;
        GeoWgs84Ellipsoid::EcefPositionD eye;
    };
    enum class Heights
    {
        // Parts of the lines in sight are not drawn yet.
        Missing,
        // Some are still those of the former terrain.
        Outdated,
        Current
    };
    // For every frame. Only where the lines are in sight and the tile below
    // them is another one are heights looked up again: first those that are
    // missing. time_left(missing) is asked before each part of a line.
    Heights updateHeights(const Terrain &terrain, const Sight &sight,
                          const std::function<bool(bool missing)> &time_left);
    // The vertices that are different since the last call.
    std::vector<Range> takeChanges();

private:
    static constexpr std::size_t ChunkPoints = 64;
    struct Position
    {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
    };
    struct Point
    {
        double longitude = 0.0;
        double latitude = 0.0;
        // On the ellipsoid, relative to the origin; what is up there.
        Position ground;
        Position up;
        float position[3] = {0.0f, 0.0f, 0.0f};
        float width = 0.0f;
        float edge = 0.0f;
        float height = 0.0f;
        bool first = false;
        bool last = false;
        bool ready = false;
    };
    // Neighbouring points of one line whose heights are looked up together.
    struct Chunk
    {
        std::size_t begin = 0;
        std::size_t end = 0;
        // Around them and the points before and after them, in ECEF metres.
        Position middle;
        Position up;
        double radius = 0.0;
        // The tiles below them, and when they were last compared.
        std::vector<Source> sources;
        std::uint64_t revision = 0;
        Heights heights = Heights::Missing;
    };

    void addPoints(const MapBgfxTerrainLines &lines);
    void splitLongPieces();
    void addChunks();
    static bool inSight(const Chunk &chunk, const Sight &sight);
    void lookUp(Chunk *chunk, const Terrain &terrain);

    std::vector<Point> points;
    std::vector<Chunk> chunks;
    MapBgfx2d::WorldPoint flat_origin;
    GeoWgs84Ellipsoid::EcefPositionD globe_origin;
    double vertical_exaggeration = 0.0;
    // Where the last frame has stopped looking up outdated heights.
    std::size_t next_chunk = 0;
    std::vector<Range> changes;
};

#endif // MAP_BGFX_TERRAIN_LINE_MESH_H
