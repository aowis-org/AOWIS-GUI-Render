#include "map/bgfx/map_bgfx_terrain_line_mesh.h"

#include <algorithm>
#include <cmath>

namespace
{
constexpr double EarthRadiusM = 6356752.0;
// Unchanged vertices between two changes are uploaded with them.
constexpr std::size_t MaximumGap = 128;
// Longest piece of a line on the globe, about the terrain's finest cells;
// longer where that would be too many points.
constexpr double PieceM = 10.0;
constexpr double MaximumAddedPoints = 30000.0;
}

void MapBgfxTerrainLineMesh::addPoints(const MapBgfxTerrainLines &lines)
{
    this->points.clear();
    this->chunks.clear();
    this->changes.clear();
    this->next_chunk = 0;
    this->points.reserve(lines.points().size());
    for (const MapBgfxTerrainLines::Point &point : lines.points())
    {
        Point added;
        added.longitude = point.longitude;
        added.latitude = point.latitude;
        added.width = std::max(0.0f, point.width);
        added.edge = point.edge ? 1.0f : 0.0f;
        this->points.push_back(added);
    }
    std::size_t begin = 0;
    for (const std::size_t end : lines.ends())
    {
        this->points[begin].first = true;
        this->points[end - 1].last = true;
        begin = end;
    }
}

void MapBgfxTerrainLineMesh::buildFlat(const MapBgfxTerrainLines &lines)
{
    addPoints(lines);
    if (this->points.empty())
        return;
    this->flat_origin = MapBgfx2d::worldFromWgs84(this->points.front().longitude, this->points.front().latitude);
    for (Point &point : this->points)
    {
        const MapBgfx2d::WorldPoint world = MapBgfx2d::worldFromWgs84(point.longitude, point.latitude);
        // No jump at the date line.
        point.position[0] = float(MapBgfx2d::wrapNearest(world.x, this->flat_origin.x) - this->flat_origin.x);
        point.position[1] = float(world.y - this->flat_origin.y);
        point.ready = true;
    }
}

void MapBgfxTerrainLineMesh::splitLongPieces()
{
    constexpr double MetresPerDegree = 111320.0;
    // Enough for a decision; across the date line nothing is split.
    const std::function<double(const Point &, const Point &)> length = [](const Point &a, const Point &b)
    {
        const double east = (b.longitude - a.longitude) * std::cos(a.latitude * MapBgfx2d::DegreesToRadians);
        return std::abs(b.longitude - a.longitude) > 180.0 ? 0.0
            : MetresPerDegree * std::hypot(east, b.latitude - a.latitude);
    };
    double total = 0.0;
    for (std::size_t i = 0; i + 1 < this->points.size(); ++i)
        if (!this->points[i].last)
            total += length(this->points[i], this->points[i + 1]);
    const double longest = std::max(PieceM, total / MaximumAddedPoints);
    std::vector<Point> finer;
    finer.reserve(this->points.size());
    for (std::size_t i = 0; i < this->points.size(); ++i)
    {
        const Point &from = this->points[i];
        finer.push_back(from);
        if (from.last)
            continue;
        const Point &to = this->points[i + 1];
        const int pieces = int(std::ceil(length(from, to) / longest));
        for (int k = 1; k < pieces; ++k)
        {
            const double share = double(k) / pieces;
            Point between = from;
            between.first = false;
            between.longitude = std::lerp(from.longitude, to.longitude, share);
            between.latitude = std::lerp(from.latitude, to.latitude, share);
            between.width = std::lerp(from.width, to.width, float(share));
            between.edge = share < 0.5 ? from.edge : to.edge;
            finer.push_back(between);
        }
    }
    this->points = std::move(finer);
}

void MapBgfxTerrainLineMesh::buildGlobe(const MapBgfxTerrainLines &lines)
{
    addPoints(lines);
    splitLongPieces();
    if (this->points.empty())
        return;
    this->globe_origin = GeoWgs84Ellipsoid::geodeticToEcefD(
        this->points.front().longitude, this->points.front().latitude, 0.0);
    for (Point &point : this->points)
    {
        const double longitude = point.longitude * MapBgfx2d::DegreesToRadians;
        const double latitude = point.latitude * MapBgfx2d::DegreesToRadians;
        const GeoWgs84Ellipsoid::EcefPositionD ground =
            GeoWgs84Ellipsoid::geodeticToEcefD(point.longitude, point.latitude, 0.0);
        point.ground = {ground.x - this->globe_origin.x, ground.y - this->globe_origin.y,
                        ground.z - this->globe_origin.z};
        point.up = {std::cos(latitude) * std::cos(longitude), std::cos(latitude) * std::sin(longitude),
                    std::sin(latitude)};
        point.position[0] = float(point.ground.x);
        point.position[1] = float(point.ground.y);
        point.position[2] = float(point.ground.z);
    }
    addChunks();
}

void MapBgfxTerrainLineMesh::addChunks()
{
    for (std::size_t begin = 0; begin < this->points.size();)
    {
        std::size_t end = begin + 1;
        while (end < this->points.size() && !this->points[end - 1].last && end - begin < ChunkPoints)
            ++end;
        Chunk chunk;
        chunk.begin = begin;
        chunk.end = end;
        // The pieces to the neighbouring chunks need the heights of both.
        const std::size_t from = this->points[begin].first ? begin : begin - 1;
        const std::size_t to = this->points[end - 1].last ? end : end + 1;
        Position low = this->points[from].ground, high = low;
        for (std::size_t i = from; i < to; ++i)
        {
            const Position &ground = this->points[i].ground;
            low = {std::min(low.x, ground.x), std::min(low.y, ground.y), std::min(low.z, ground.z)};
            high = {std::max(high.x, ground.x), std::max(high.y, ground.y), std::max(high.z, ground.z)};
        }
        const Position middle{(low.x + high.x) * 0.5, (low.y + high.y) * 0.5, (low.z + high.z) * 0.5};
        chunk.radius = std::hypot(high.x - low.x, high.y - low.y, high.z - low.z) * 0.5;
        chunk.middle = {middle.x + this->globe_origin.x, middle.y + this->globe_origin.y,
                        middle.z + this->globe_origin.z};
        chunk.up = this->points[(begin + end) / 2].up;
        this->chunks.push_back(std::move(chunk));
        begin = end;
    }
}

bool MapBgfxTerrainLineMesh::inSight(const Chunk &chunk, const Sight &sight)
{
    // Up is not quite the same everywhere in the chunk.
    const double turn = chunk.radius / EarthRadiusM;
    const Position to_eye{sight.eye.x - chunk.middle.x, sight.eye.y - chunk.middle.y, sight.eye.z - chunk.middle.z};
    const double above = to_eye.x * chunk.up.x + to_eye.y * chunk.up.y + to_eye.z * chunk.up.z;
    if (above + chunk.radius + 2.0 * turn * std::hypot(to_eye.x, to_eye.y, to_eye.z) < 0.0)
        return false; // beyond the horizon
    if (!sight.frustum.valid)
        return true;
    const double highest = std::max(std::abs(sight.frustum.lowest_m), std::abs(sight.frustum.highest_m));
    for (const MapBgfxGlobeIconIndex::Plane &plane : sight.frustum.screen_sides)
    {
        const double at_middle = plane.x * chunk.middle.x + plane.y * chunk.middle.y
            + plane.z * chunk.middle.z + plane.offset;
        const double per_metre = plane.x * chunk.up.x + plane.y * chunk.up.y + plane.z * chunk.up.z;
        const double reach = (chunk.radius + 2.0 * turn * highest) * std::hypot(plane.x, plane.y, plane.z);
        if (at_middle + reach + std::max(per_metre * sight.frustum.lowest_m, per_metre * sight.frustum.highest_m) < 0.0)
            return false;
    }
    return true;
}

void MapBgfxTerrainLineMesh::lookUp(Chunk *chunk, const Terrain &terrain)
{
    chunk->sources.clear();
    bool changed = false;
    for (std::size_t i = chunk->begin; i < chunk->end; ++i)
    {
        Point &point = this->points[i];
        Source source;
        const double height = terrain.height(point.longitude, point.latitude, &source);
        const bool known = std::any_of(chunk->sources.cbegin(), chunk->sources.cend(), [&source](const Source &other)
            { return other.tile == source.tile && other.revision == source.revision; });
        if (!known)
            chunk->sources.push_back(source);
        if (point.ready && point.height == float(height))
            continue;
        point.height = float(height);
        point.position[0] = float(point.ground.x + point.up.x * height);
        point.position[1] = float(point.ground.y + point.up.y * height);
        point.position[2] = float(point.ground.z + point.up.z * height);
        point.ready = true;
        changed = true;
    }
    chunk->heights = Heights::Current;
    chunk->revision = terrain.revision;
    // The neighbours are drawn towards these points.
    if (changed)
        this->changes.push_back({chunk->begin - (chunk->begin > 0 ? 1 : 0),
                                 std::min(chunk->end + 1, this->points.size())});
}

MapBgfxTerrainLineMesh::Heights MapBgfxTerrainLineMesh::updateHeights(
    const Terrain &terrain, const Sight &sight, const std::function<bool(bool)> &time_left)
{
    const bool all_different = this->vertical_exaggeration != terrain.vertical_exaggeration;
    this->vertical_exaggeration = terrain.vertical_exaggeration;
    std::vector<std::size_t> missing, outdated;
    for (std::size_t i = 0; i < this->chunks.size(); ++i)
    {
        Chunk &chunk = this->chunks[i];
        if (all_different && chunk.heights == Heights::Current)
            chunk.heights = Heights::Outdated;
        if (!inSight(chunk, sight))
            continue;
        if (chunk.heights == Heights::Current && chunk.revision != terrain.revision)
        {
            // Without a tile there can be one now.
            const bool same = std::all_of(chunk.sources.cbegin(), chunk.sources.cend(), [&terrain](const Source &source)
                { return source.revision != 0 && terrain.unchanged(source); });
            chunk.heights = same ? Heights::Current : Heights::Outdated;
            chunk.revision = terrain.revision;
        }
        if (chunk.heights == Heights::Missing)
            missing.push_back(i);
        else if (chunk.heights == Heights::Outdated)
            outdated.push_back(i);
    }
    for (const std::size_t i : missing)
    {
        if (!time_left(true))
            return Heights::Missing;
        lookUp(&this->chunks[i], terrain);
    }
    // Each in turn, however often the terrain changes.
    std::rotate(outdated.begin(), std::lower_bound(outdated.begin(), outdated.end(), this->next_chunk), outdated.end());
    for (const std::size_t i : outdated)
    {
        this->next_chunk = i;
        if (!time_left(false))
            return Heights::Outdated;
        lookUp(&this->chunks[i], terrain);
        this->next_chunk = i + 1;
    }
    return Heights::Current;
}

std::vector<MapBgfxTerrainLineMesh::Range> MapBgfxTerrainLineMesh::takeChanges()
{
    std::sort(this->changes.begin(), this->changes.end());
    std::vector<Range> merged;
    for (const Range &change : this->changes)
    {
        if (!merged.empty() && change.first <= merged.back().second + MaximumGap)
            merged.back().second = std::max(merged.back().second, change.second);
        else
            merged.push_back(change);
    }
    this->changes.clear();
    return merged;
}

std::vector<MapBgfxTerrainLineMesh::Vertex> MapBgfxTerrainLineMesh::vertices(const Range &range) const
{
    std::vector<Vertex> result;
    result.reserve((range.second - range.first) * 2);
    for (std::size_t i = range.first; i < range.second; ++i)
    {
        const Point &point = this->points[i];
        const Point &previous = this->points[point.first ? i : i - 1];
        const Point &next = this->points[point.last ? i : i + 1];
        Vertex vertex;
        std::copy_n(point.position, 3, vertex.position);
        std::copy_n(previous.position, 3, vertex.previous);
        std::copy_n(next.position, 3, vertex.next);
        vertex.signed_width = point.ready ? point.width : 0.0f;
        vertex.edge = point.edge;
        vertex.height = point.height;
        result.push_back(vertex);
        vertex.signed_width = -vertex.signed_width;
        result.push_back(vertex);
    }
    return result;
}

std::vector<std::uint32_t> MapBgfxTerrainLineMesh::indices() const
{
    std::vector<std::uint32_t> result;
    result.reserve(this->points.size() * 6);
    for (std::size_t i = 0; i < this->points.size(); ++i)
    {
        if (this->points[i].last)
            continue;
        const std::uint32_t left = std::uint32_t(i * 2);
        for (const std::uint32_t corner : {0u, 1u, 2u, 2u, 1u, 3u})
            result.push_back(left + corner);
    }
    return result;
}
