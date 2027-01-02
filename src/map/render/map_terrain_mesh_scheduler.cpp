#include "map/render/map_terrain_mesh_scheduler.h"

#include "geo/geo_web_mercator.h"
#include "geo/geo_wgs84_ellipsoid.h"
#include "map/render/map_globe_vertical_transform.h"
#include "map/render/map_globe_adaptive_mesh.h"
#include "map/render/map_globe_adaptive_policy.h"
#include "map/render/map_render_diagnostics.h"
#include <QByteArray>

#include <QMutexLocker>
#include <QtMath>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <utility>
#include <vector>

namespace
{
float terrainSample(const MapTerrainTile &terrain_tile, int row, int column)
{
    const int bounded_row = qBound(0, row, MapTerrainTileGridSize - 1);
    const int bounded_column = qBound(0, column, MapTerrainTileGridSize - 1);
    return terrain_tile.elevations_m.at(
        bounded_row * MapTerrainTileGridSize + bounded_column);
}

float nearestFiniteTerrainSample(const MapTerrainTile &terrain_tile, int row, int column)
{
    const int bounded_row = qBound(0, row, MapTerrainTileGridSize - 1);
    const int bounded_column = qBound(0, column, MapTerrainTileGridSize - 1);
    const float direct = terrainSample(terrain_tile, bounded_row, bounded_column);
    if (std::isfinite(double(direct)))
        return direct;

    for (int ring = 1; ring < MapTerrainTileGridSize; ++ring)
    {
        const int row_minimum = qMax(0, bounded_row - ring);
        const int row_maximum = qMin(MapTerrainTileGridSize - 1, bounded_row + ring);
        const int column_minimum = qMax(0, bounded_column - ring);
        const int column_maximum = qMin(MapTerrainTileGridSize - 1, bounded_column + ring);

        for (int sample_column = column_minimum; sample_column <= column_maximum; ++sample_column)
        {
            const float top = terrainSample(terrain_tile, row_minimum, sample_column);
            if (std::isfinite(double(top)))
                return top;
            const float bottom = terrainSample(terrain_tile, row_maximum, sample_column);
            if (std::isfinite(double(bottom)))
                return bottom;
        }
        for (int sample_row = row_minimum + 1; sample_row < row_maximum; ++sample_row)
        {
            const float left = terrainSample(terrain_tile, sample_row, column_minimum);
            if (std::isfinite(double(left)))
                return left;
            const float right = terrainSample(terrain_tile, sample_row, column_maximum);
            if (std::isfinite(double(right)))
                return right;
        }
    }

    return 0.0f;
}

float bilinearTerrainSample(const MapTerrainTile &terrain_tile, double u, double v)
{
    const double sample_x = qBound(0.0, u, 1.0) * MapTerrainTileCellCount;
    const double sample_y = qBound(0.0, v, 1.0) * MapTerrainTileCellCount;
    const int x0 = qBound(0, int(std::floor(sample_x)), MapTerrainTileGridSize - 1);
    const int y0 = qBound(0, int(std::floor(sample_y)), MapTerrainTileGridSize - 1);
    const int x1 = qMin(x0 + 1, MapTerrainTileGridSize - 1);
    const int y1 = qMin(y0 + 1, MapTerrainTileGridSize - 1);
    const double tx = sample_x - x0;
    const double ty = sample_y - y0;

    const float samples[4] = {
        terrainSample(terrain_tile, y0, x0),
        terrainSample(terrain_tile, y0, x1),
        terrainSample(terrain_tile, y1, x0),
        terrainSample(terrain_tile, y1, x1)
    };
    const double weights[4] = {
        (1.0 - tx) * (1.0 - ty),
        tx * (1.0 - ty),
        (1.0 - tx) * ty,
        tx * ty
    };

    double weighted_sum = 0.0;
    double weight_sum = 0.0;
    for (int index = 0; index < 4; ++index)
    {
        if (!std::isfinite(double(samples[index])))
            continue;
        weighted_sum += double(samples[index]) * weights[index];
        weight_sum += weights[index];
    }
    if (weight_sum > 0.0)
        return float(weighted_sum / weight_sum);

    return nearestFiniteTerrainSample(
        terrain_tile, int(std::lround(sample_y)), int(std::lround(sample_x)));
}

float terrainElevationMetersAt(
    const MapTerrainMeshRequest &request, double terrain_u, double terrain_v)
{
    if (!request.terrain_available
        || request.terrain_tile.elevations_m.size() != MapTerrainTileSampleCount)
    {
        return 0.0f;
    }

    return bilinearTerrainSample(request.terrain_tile, terrain_u, terrain_v);
}

// Per-column / per-row parts of the WGS84 geodetic -> ECEF conversion of a
// tile grid: the longitude depends on the column only, the latitude on the
// row only, so the trigonometry (and the Web Mercator inverse, an atan of a
// sinh) is evaluated (cells + 1) times per axis instead of once per vertex.
// Per vertex only the height enters: X = (N + h) cos(lat) cos(lon),
// Y = (N + h) cos(lat) sin(lon), Z = (N (1 - e^2) + h) sin(lat), the
// closed form GeographicLib evaluates (sub-millimetre apart from its
// exact-degree trigonometry). A 64-cell tile cost 0.62 ms with a
// GeographicLib conversion and two Mercator inverses per vertex.
struct GridColumn
{
    double cos_lon = 0.0;
    double sin_lon = 0.0;
};

struct GridRow
{
    double cos_lat = 0.0;
    double sin_lat = 0.0;
    double prime_vertical_m = 0.0;
};

GridColumn gridColumn(double lon_deg)
{
    const double lon_rad = qDegreesToRadians(lon_deg);
    return GridColumn{std::cos(lon_rad), std::sin(lon_rad)};
}

GridRow gridRow(double lat_deg)
{
    constexpr double Flattening = 1.0 / GeoWgs84Ellipsoid::FlatteningInverse;
    constexpr double EccentricitySquared = Flattening * (2.0 - Flattening);
    const double lat_rad = qDegreesToRadians(lat_deg);
    const double sin_lat = std::sin(lat_rad);
    return GridRow{std::cos(lat_rad), sin_lat,
                   GeoWgs84Ellipsoid::EquatorialRadiusM
                       / std::sqrt(1.0 - EccentricitySquared * sin_lat * sin_lat)};
}

// Elevation (m, not exaggerated) at DEM coordinates (u, v) of the request's
// own DEM tile, where one of them may lie up to a cell beyond 0..1: then the
// matching neighbor tile is sampled. NaN where that neighbor is not carried.
double extendedTerrainElevationM(const MapTerrainMeshRequest &request, double terrain_u, double terrain_v,
                                 int *needed_neighbor)
{
    *needed_neighbor = -1;
    constexpr double Inside = 1e-9;
    int neighbor = -1;
    if (terrain_u < -Inside)
    {
        neighbor = MapTerrainMeshNeighborWest;
        terrain_u += 1.0;
    }
    else if (terrain_u > 1.0 + Inside)
    {
        neighbor = MapTerrainMeshNeighborEast;
        terrain_u -= 1.0;
    }
    else if (terrain_v < -Inside)
    {
        neighbor = MapTerrainMeshNeighborNorth;
        terrain_v += 1.0;
    }
    else if (terrain_v > 1.0 + Inside)
    {
        neighbor = MapTerrainMeshNeighborSouth;
        terrain_v -= 1.0;
    }
    if (neighbor < 0)
        return double(terrainElevationMetersAt(request, terrain_u, terrain_v));

    *needed_neighbor = neighbor;
    const MapTerrainTile &tile = request.terrain_neighbors[neighbor];
    if (tile.elevations_m.size() != MapTerrainTileSampleCount)
        return std::numeric_limits<double>::quiet_NaN();
    return double(bilinearTerrainSample(tile, terrain_u, terrain_v));
}

// DEM sample (column, row) counted from the request's own DEM tile, up to a
// tile beyond its edges. NaN where unknown; a neighbor tile that is not
// carried is added to missing_mask.
double terrainSampleAround(const MapTerrainMeshRequest &request, int column, int row, int *missing_mask)
{
    // By south (0..2, 1: same row of tiles) and east.
    constexpr int Neighbors[3][3] = {
        {MapTerrainMeshNeighborNorthWest, MapTerrainMeshNeighborNorth, MapTerrainMeshNeighborNorthEast},
        {MapTerrainMeshNeighborWest, -1, MapTerrainMeshNeighborEast},
        {MapTerrainMeshNeighborSouthWest, MapTerrainMeshNeighborSouth, MapTerrainMeshNeighborSouthEast}};
    const int east = column < 0 ? -1 : column > MapTerrainTileCellCount ? 1 : 0;
    const int south = row < 0 ? -1 : row > MapTerrainTileCellCount ? 1 : 0;
    const int neighbor = Neighbors[south + 1][east + 1];
    if (neighbor < 0)
        return double(terrainSample(request.terrain_tile, row, column));
    const MapTerrainTile &tile = request.terrain_neighbors[neighbor];
    if (tile.elevations_m.size() != MapTerrainTileSampleCount)
    {
        const qint64 y = qint64(request.terrain_tile.address.y) + south;
        if (y >= 0 && y < (qint64(1) << request.terrain_zoom))
            *missing_mask |= 1 << neighbor;
        return std::numeric_limits<double>::quiet_NaN();
    }
    return double(terrainSample(tile, row - south * MapTerrainTileCellCount, column - east * MapTerrainTileCellCount));
}

// The smooth curve through samples given by their number, at `position`.
// NaN unless both samples beside it are known; one further out may be missing.
template <typename Sample>
double smoothAlong(double position, Sample sample)
{
    constexpr double OnSample = 1e-6;
    const double nearest = std::round(position);
    if (std::abs(position - nearest) < OnSample)
        return sample(int(nearest));
    const int first = int(std::floor(position));
    // All four at once, so that every missing neighbor is known.
    const double p0 = sample(first - 1), p1 = sample(first), p2 = sample(first + 1), p3 = sample(first + 2);
    if (!std::isfinite(p1) || !std::isfinite(p2))
        return std::numeric_limits<double>::quiet_NaN();
    return mapGlobeSmoothTerrainHeight(std::isfinite(p0) ? p0 : 2.0 * p1 - p2, p1, p2,
                                       std::isfinite(p3) ? p3 : 2.0 * p2 - p1, position - first);
}

double smoothTerrainElevationM(const MapTerrainMeshRequest &request, double terrain_u, double terrain_v,
                               int *missing_mask)
{
    return smoothAlong(terrain_v * MapTerrainTileCellCount, [&](int row)
    {
        return smoothAlong(terrain_u * MapTerrainTileCellCount, [&](int column)
        {
            return terrainSampleAround(request, column, row, missing_mask);
        });
    });
}

MapTerrainMeshVertex gridVertex(const GridColumn &column, const GridRow &row, double height_m,
                                const MapTerrainMeshRequest &request, float u, float v)
{
    constexpr double Flattening = 1.0 / GeoWgs84Ellipsoid::FlatteningInverse;
    constexpr double EccentricitySquared = Flattening * (2.0 - Flattening);
    const double horizontal_m = (row.prime_vertical_m + height_m) * row.cos_lat;
    const double x = horizontal_m * column.cos_lon;
    const double y = horizontal_m * column.sin_lon;
    const double z = (row.prime_vertical_m * (1.0 - EccentricitySquared) + height_m) * row.sin_lat;
    // Relative to the render origin in double, then narrowed.
    return MapTerrainMeshVertex{float(x - request.globe_render_origin_x),
                                float(y - request.globe_render_origin_y),
                                float(z - request.globe_render_origin_z), u, v, MapGlobePackedNormal{}};
}

}

double mapGlobeAdaptiveTerrainToleranceM()
{
    static const double tolerance = []() -> double {
        bool ok = false;
        const double value = qgetenv("AOWIS_GLOBE_ADAPTIVE_TERRAIN_M").toDouble(&ok);
        return ok && std::isfinite(value) && value > 0.0 ? std::min(value, MapGlobeAdaptivePolicy::MaximumToleranceM) : 0.0;
    }();
    return tolerance;
}

int mapGlobeSmoothTerrainCellCount(int zoom, int tile_y, int terrain_zoom)
{
    constexpr double CellM = 4.0;
    constexpr int MostCells = 32;
    static_assert(MostCells <= MapGlobeTileMaximumCellCount);
    const int dem_cells = mapGlobeTerrainCellCount(zoom, terrain_zoom);
    const double latitude_deg = GeoWebMercator::tileYToLat(double(tile_y) + 0.5, zoom);
    const double tile_width_m = GeoWebMercator::metersPerPixel(latitude_deg, zoom) * GeoWebMercator::TileSize;
    const int halvings = std::max(0, int(std::lround(std::log2(tile_width_m / CellM))));
    return std::max(dem_cells, std::min(MostCells, 1 << std::min(halvings, 10)));
}

double mapGlobeSmoothTerrainHeight(double p0, double p1, double p2, double p3, double t)
{
    const std::function<double(double, double)> slope = [](double before, double after)
    {
        if (before * after <= 0.0)
            return 0.0;
        const double size = std::min(0.5 * std::abs(before + after), 3.0 * std::min(std::abs(before), std::abs(after)));
        return std::copysign(size, before);
    };
    const double rise = p2 - p1;
    const double start = slope(p1 - p0, rise), end = slope(rise, p3 - p2);
    const double t2 = t * t, t3 = t2 * t;
    return p1 + rise * (3.0 * t2 - 2.0 * t3) + start * (t3 - 2.0 * t2 + t) + end * (t3 - t2);
}

MapTerrainMeshResult buildTerrainMeshResult(const MapTerrainMeshRequest &request)
{
    // A stand-in carries its coarser ancestor DEM tile: resampled at the
    // tile's own DEM address first (here, on the mesh thread; 4225 bilinear
    // samples per tile cost the GUI thread frames while loading).
    if (request.terrain_tile.elevations_m.size() == MapTerrainTileSampleCount
        && request.terrain_tile.address.zoom < request.terrain_zoom
        && request.imagery_zoom >= request.terrain_zoom)
    {
        const int zoom_delta = request.imagery_zoom - request.terrain_zoom;
        MapTerrainTileAddress address;
        address.zoom = request.terrain_zoom;
        address.x = quint32(request.tile_x) >> zoom_delta;
        address.y = quint32(request.y) >> zoom_delta;
        MapTerrainMeshRequest resampled = request;
        resampled.terrain_tile = mapTerrainTileFromAncestor(request.terrain_tile, address);
        return buildTerrainMeshResult(resampled);
    }

    MapTerrainMeshResult result;
    result.request_id = request.request_id;
    result.adaptive_tolerance_m = request.adaptive_tolerance_m;
    result.terrain_key = request.terrain_key;
    result.stand_in_zoom = request.stand_in_zoom;
    result.virtual_x = request.virtual_x;
    result.y = request.y;
    result.terrain_available = request.terrain_available
        && request.terrain_tile.elevations_m.size() == MapTerrainTileSampleCount;

    if (request.imagery_zoom < request.terrain_zoom)
        return result;

    const int zoom_delta = request.imagery_zoom - request.terrain_zoom;
    const double subdivision_count = std::ldexp(1.0, zoom_delta);
    const quint32 terrain_x = result.terrain_available
        ? request.terrain_tile.address.x
        : (quint32(request.tile_x) >> zoom_delta);
    const quint32 terrain_y = result.terrain_available
        ? request.terrain_tile.address.y
        : (quint32(request.y) >> zoom_delta);
    const double local_tile_x =
        double(request.tile_x) - double(terrain_x) * subdivision_count;
    const double local_tile_y =
        double(request.y) - double(terrain_y) * subdivision_count;
    const double terrain_u_min = local_tile_x / subdivision_count;
    const double terrain_v_min = local_tile_y / subdivision_count;
    const double terrain_u_span = 1.0 / subdivision_count;
    const double terrain_v_span = 1.0 / subdivision_count;

    // One mesh cell per DEM cell: with 2^zoom_delta imagery tiles across the
    // DEM tile, 64 / 2^zoom_delta cells each, so the vertex (row, column)
    // lies exactly on DEM sample (local_tile_y * cells + row, local_tile_x *
    // cells + column) and the bilinear lookup returns that sample unchanged:
    // the surface is the provider's heightfield, never a thinned copy.
    // Except for smoothed walking terrain, whose cells are finer.
    const int dem_cell_count = mapGlobeTerrainCellCount(request.imagery_zoom, request.terrain_zoom);
    const bool smooth = request.smooth_cell_count > 0 && request.smooth_cell_count <= MapGlobeTileMaximumCellCount;
    const int cell_count = smooth ? request.smooth_cell_count : dem_cell_count;
    result.cell_count = cell_count;

    const MapGlobeVerticalTransform vertical_transform(request.globe_vertical_exaggeration);
    const int width = cell_count + 1;
    std::vector<GridColumn> columns(static_cast<std::size_t>(width));
    for (int column = 0; column < width; ++column)
    {
        columns[std::size_t(column)] = gridColumn(GeoWebMercator::tileXToLon(
            double(request.virtual_x) + double(column) / double(cell_count), request.imagery_zoom));
    }
    // Web Mercator imagery/DEM coverage ends at +-85.051 degrees, while the
    // Globe renderer closes the last few degrees with static polar fans. Keep
    // the shared ring exactly on the ellipsoid to avoid a vertical crack.
    const int imagery_tile_span = 1 << request.imagery_zoom;
    const bool polar_top = request.y == 0;
    const bool polar_bottom = request.y == imagery_tile_span - 1;

    // Heights of the grid plus a one-cell ring around it (exaggerated, NaN
    // where unknown): the ring gives the edge vertices central differences
    // too (from this DEM tile where the imagery tile lies inside it, else
    // from the neighbor DEM tiles), so normals agree across tile edges.
    const int ring_width = width + 2;
    std::vector<double> heights(static_cast<std::size_t>(ring_width) * static_cast<std::size_t>(ring_width),
                                std::numeric_limits<double>::quiet_NaN());
    const double cell_u = terrain_u_span / double(cell_count);
    const double cell_v = terrain_v_span / double(cell_count);
    const bool has_north_neighbor = terrain_y > 0;
    const bool has_south_neighbor = qint64(terrain_y) < (qint64(1) << request.terrain_zoom) - 1;
    for (int ring_row = 0; ring_row < ring_width; ++ring_row)
    {
        const int row = ring_row - 1;
        for (int ring_column = 0; ring_column < ring_width; ++ring_column)
        {
            const int column = ring_column - 1;
            const bool outside_row = row < 0 || row > cell_count;
            const bool outside_column = column < 0 || column > cell_count;
            // Corners of the ring are never used (no diagonal differences).
            if (outside_row && outside_column)
                continue;
            int needed_neighbor = -1;
            const double terrain_u = terrain_u_min + double(column) * cell_u;
            const double terrain_v = terrain_v_min + double(row) * cell_v;
            double elevation_m = smooth && result.terrain_available
                ? smoothTerrainElevationM(request, terrain_u, terrain_v, &result.missing_neighbor_mask)
                : std::numeric_limits<double>::quiet_NaN();
            if (std::isnan(elevation_m))
                elevation_m = extendedTerrainElevationM(request, terrain_u, terrain_v, &needed_neighbor);
            if (std::isnan(elevation_m) && needed_neighbor >= 0 && result.terrain_available
                && (needed_neighbor != MapTerrainMeshNeighborNorth || has_north_neighbor)
                && (needed_neighbor != MapTerrainMeshNeighborSouth || has_south_neighbor))
            {
                result.missing_neighbor_mask |= 1 << needed_neighbor;
            }
            heights[std::size_t(ring_row * ring_width + ring_column)] =
                std::isnan(elevation_m) ? elevation_m : vertical_transform.terrainHeightM(elevation_m);
        }
    }

    // Ground length of one cell: Web Mercator is conformal, so east and
    // north spacing are equal at a point, the parallel's arc per cell.
    const double cell_longitude_rad = 2.0 * M_PI / (std::ldexp(1.0, request.imagery_zoom) * double(cell_count));

    result.vertices.resize(mapGlobeTileGridVertexCount(cell_count));
    MapTerrainMeshVertex *target = result.vertices.data();
    for (int row = 0; row < width; ++row)
    {
        const double v = double(row) / double(cell_count);
        const GridRow grid_row = gridRow(GeoWebMercator::tileYToLat(double(request.y) + v, request.imagery_zoom));
        const bool on_ellipsoid = (polar_top && row == 0) || (polar_bottom && row == cell_count);
        const double cell_length_m = qMax(1e-3, grid_row.prime_vertical_m * grid_row.cos_lat * cell_longitude_rad);
        for (int column = 0; column < width; ++column)
        {
            const double u = double(column) / double(cell_count);
            const std::size_t center = std::size_t((row + 1) * ring_width + (column + 1));
            const double height_m = on_ellipsoid || std::isnan(heights[center]) ? 0.0 : heights[center];
            const GridColumn &grid_column = columns[std::size_t(column)];
            MapTerrainMeshVertex vertex = gridVertex(grid_column, grid_row, height_m, request, float(u), float(v));

            // Slopes by central differences (one-sided where a side is
            // unknown); v grows southwards.
            double slope_east = 0.0;
            double slope_north = 0.0;
            if (!on_ellipsoid)
            {
                const double west = heights[center - 1];
                const double east = heights[center + 1];
                const double north = heights[center - std::size_t(ring_width)];
                const double south = heights[center + std::size_t(ring_width)];
                if (!std::isnan(west) && !std::isnan(east))
                    slope_east = (east - west) / (2.0 * cell_length_m);
                else if (!std::isnan(east))
                    slope_east = (east - height_m) / cell_length_m;
                else if (!std::isnan(west))
                    slope_east = (height_m - west) / cell_length_m;
                if (!std::isnan(north) && !std::isnan(south))
                    slope_north = (north - south) / (2.0 * cell_length_m);
                else if (!std::isnan(north))
                    slope_north = (north - height_m) / cell_length_m;
                else if (!std::isnan(south))
                    slope_north = (height_m - south) / cell_length_m;
            }
            // Local normal (-slope_east, -slope_north, 1) in east/north/up,
            // turned into ECEF with the row's and column's trigonometry.
            const double east_x = -grid_column.sin_lon;
            const double east_y = grid_column.cos_lon;
            const double north_x = -grid_row.sin_lat * grid_column.cos_lon;
            const double north_y = -grid_row.sin_lat * grid_column.sin_lon;
            const double north_z = grid_row.cos_lat;
            const double up_x = grid_row.cos_lat * grid_column.cos_lon;
            const double up_y = grid_row.cos_lat * grid_column.sin_lon;
            const double up_z = grid_row.sin_lat;
            vertex.normal = mapGlobePackNormal(-slope_east * east_x - slope_north * north_x + up_x,
                                               -slope_east * east_y - slope_north * north_y + up_y,
                                               -slope_north * north_z + up_z);
            *target++ = vertex;
        }
    }
    // A DEM tile whose samples are all missing has no finite range.
    const double minimum_m = request.terrain_tile.minimum_elevation_m;
    const double maximum_m = request.terrain_tile.maximum_elevation_m;
    const double elevation_range_m =
        std::isfinite(minimum_m) && std::isfinite(maximum_m) && maximum_m > minimum_m
        ? maximum_m - minimum_m
        : 0.0;
    mapGlobeAppendTileSkirt(&result.vertices, 0, cell_count,
                            mapGlobeTileSkirtDepthM(request.imagery_zoom, request.y, cell_count,
                                                    request.globe_vertical_exaggeration,
                                                    elevation_range_m),
                            request.globe_render_origin_x, request.globe_render_origin_y,
                            request.globe_render_origin_z);

    // Only simplify the own DEM, not temporary or flat stand-ins.
    if (result.terrain_available && request.stand_in_zoom < 0
        && request.adaptive_tolerance_m > 0.0 && cell_count >= 4)
    {
        const MapRenderDiagnostics::Scope timing(MapRenderDiagnostics::Counter::GlobeAdaptiveMeshBuild);
        const int grid_vertices = mapGlobeTileGridVertexCount(cell_count);
        std::vector<MapGlobeAdaptiveMesh::Point> points;
        points.reserve(std::size_t(grid_vertices));
        for (int i = 0; i < grid_vertices; ++i)
        {
            const MapTerrainMeshVertex &vertex = result.vertices.at(i);
            points.push_back({vertex.x, vertex.y, vertex.z});
        }
        const MapGlobeAdaptiveMesh::Result adaptive = MapGlobeAdaptiveMesh::build(
            cell_count, points, request.adaptive_tolerance_m);
        const int regular_surface_count = mapGlobeTileGridIndexCount(cell_count);
        if (adaptive.valid && !adaptive.indices.empty()
            && adaptive.indices.size() < std::size_t(regular_surface_count))
        {
            const QVector<quint16> &regular = mapGlobeTileIndices(cell_count);
            result.adaptive_surface_index_count = int(adaptive.indices.size());
            result.adaptive_indices.reserve(result.adaptive_surface_index_count
                                            + regular.size() - regular_surface_count);
            for (std::uint16_t index : adaptive.indices)
                result.adaptive_indices.append(index);
            for (qsizetype i = regular_surface_count; i < regular.size(); ++i)
                result.adaptive_indices.append(regular.at(i));
        }
    }
    return result;
}

MapTerrainTile mapTerrainTileFromAncestor(
    const MapTerrainTile &ancestor, const MapTerrainTileAddress &address)
{
    MapTerrainTile result;
    result.address = address;
    result.dataset = ancestor.dataset;
    result.nominal_resolution_m = ancestor.nominal_resolution_m;
    result.vertical_datum = ancestor.vertical_datum;

    // The address's extent inside the ancestor in its normalised 0..1 grid
    // coordinates: 1 / 2^delta wide, offset by the address's index among the
    // ancestor's descendants at that zoom.
    const int zoom_delta = address.zoom - ancestor.address.zoom;
    const double extent = std::ldexp(1.0, -zoom_delta);
    const double u_min =
        (double(address.x) - std::ldexp(double(ancestor.address.x), zoom_delta)) * extent;
    const double v_min =
        (double(address.y) - std::ldexp(double(ancestor.address.y), zoom_delta)) * extent;

    result.elevations_m.resize(MapTerrainTileSampleCount);
    double minimum_m = std::numeric_limits<double>::infinity();
    double maximum_m = -std::numeric_limits<double>::infinity();
    for (int row = 0; row < MapTerrainTileGridSize; ++row)
    {
        const double v = v_min + extent * double(row) / double(MapTerrainTileCellCount);
        for (int column = 0; column < MapTerrainTileGridSize; ++column)
        {
            const double u = u_min + extent * double(column) / double(MapTerrainTileCellCount);
            const float elevation_m = bilinearTerrainSample(ancestor, u, v);
            result.elevations_m[row * MapTerrainTileGridSize + column] = elevation_m;
            minimum_m = std::min(minimum_m, double(elevation_m));
            maximum_m = std::max(maximum_m, double(elevation_m));
        }
    }
    result.minimum_elevation_m = minimum_m;
    result.maximum_elevation_m = maximum_m;
    return result;
}

MapTerrainMeshScheduler::MapTerrainMeshScheduler()
{
    start();
}

MapTerrainMeshScheduler::~MapTerrainMeshScheduler()
{
    {
        QMutexLocker locker(&this->mutex);
        this->shutting_down = true;
    }
    this->wait_condition.wakeAll();
    wait();
}

void MapTerrainMeshScheduler::submit(const MapTerrainMeshRequest &request)
{
    {
        QMutexLocker locker(&this->mutex);
        if (this->shutting_down)
            return;
        this->pending_requests.push_back(request);
    }
    this->wait_condition.wakeOne();
}

void MapTerrainMeshScheduler::collectReady(QVector<MapTerrainMeshResult> *results)
{
    if (results == nullptr)
        return;

    QMutexLocker locker(&this->mutex);
    if (this->completed_results.empty())
        return;

    results->reserve(results->size() + qsizetype(this->completed_results.size()));
    for (MapTerrainMeshResult &result : this->completed_results)
        results->append(std::move(result));
    this->completed_results.clear();
}

void MapTerrainMeshScheduler::run()
{
    for (;;)
    {
        MapTerrainMeshRequest request;
        {
            QMutexLocker locker(&this->mutex);
            while (this->pending_requests.empty() && !this->shutting_down)
                this->wait_condition.wait(&this->mutex);

            if (this->pending_requests.empty())
                return;

            request = std::move(this->pending_requests.front());
            this->pending_requests.pop_front();
        }

        MapTerrainMeshResult result;
        {
            const MapRenderDiagnostics::Scope timing(MapRenderDiagnostics::Counter::GlobeTerrainMeshWorker);
            result = buildTerrainMeshResult(request);
        }

        {
            QMutexLocker locker(&this->mutex);
            this->completed_results.push_back(std::move(result));
        }
    }
}
