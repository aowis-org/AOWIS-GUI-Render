#ifndef MAP_GLOBE_WALK_COVERAGE_H
#define MAP_GLOBE_WALK_COVERAGE_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <limits>

// A local circular footprint expressed in normalized Web Mercator tile
// coordinates. At walking distances the local Mercator scale is sufficient
// for selecting conservatively nearby tiles. Longitude wraps, latitude
// does not. No dependency on the view direction, Qt or Jolt.
class MapGlobeWalkCoverage
{
public:
    static constexpr double RadiusM = 250.0;
    static constexpr std::size_t MaximumLeaves = 256;
    static constexpr double MaximumTileWidthM = 2000.0;

    static std::optional<MapGlobeWalkCoverage> fromMercator(
        double x, double y, double world_width_m)
    {
        if (!std::isfinite(x) || !std::isfinite(y) || y < 0.0 || y > 1.0 ||
            !std::isfinite(world_width_m) || world_width_m <= 0.0)
            return std::nullopt;
        MapGlobeWalkCoverage result;
        result.x = x - std::floor(x);
        result.y = y;
        result.world_width_m = world_width_m;
        return result;
    }

    double distanceM(int zoom, int tile_x, int tile_y) const
    {
        if (zoom < 0 || zoom > 30)
            return std::numeric_limits<double>::infinity();
        const double count = std::ldexp(1.0, zoom);
        if (tile_x < 0 || tile_x >= count || tile_y < 0 || tile_y >= count)
            return std::numeric_limits<double>::infinity();
        const double px = this->x * count, py = this->y * count;
        const double middle = tile_x + 0.5;
        const double left = middle + std::round((px - middle) / count) * count - 0.5;
        const double dx = std::max({left - px, 0.0, px - left - 1.0});
        const double dy = std::max({double(tile_y) - py, 0.0, py - tile_y - 1.0});
        return std::hypot(dx, dy) * (this->world_width_m / count);
    }

    bool intersects(int zoom, int tile_x, int tile_y) const
    {
        // Small conservative margin for local scale variation and roundoff.
        return distanceM(zoom, tile_x, tile_y) <= RadiusM * 1.01;
    }

    int minimumZoom(int maximum_zoom) const
    {
        if (this->world_width_m <= MaximumTileWidthM || maximum_zoom <= 0)
            return 0;
        return std::clamp(int(std::ceil(std::log2(this->world_width_m / MaximumTileWidthM))),
                          0, maximum_zoom);
    }

private:
    MapGlobeWalkCoverage() = default;
    double x = 0.0;
    double y = 0.0;
    double world_width_m = 0.0;
};

#endif // MAP_GLOBE_WALK_COVERAGE_H
