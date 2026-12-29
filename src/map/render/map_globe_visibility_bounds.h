#ifndef MAP_GLOBE_VISIBILITY_BOUNDS_H
#define MAP_GLOBE_VISIBILITY_BOUNDS_H

#include "map/data/terrain_lod_metadata.h"
#include <algorithm>
#include <cmath>
#include <optional>

// Visibility policy for the current land DEM (Copernicus GLO-30). These
// deliberately loose physical limits are not a claim about arbitrary future
// datasets (e.g. bathymetry). Keep them shared by culling and camera clipping.
namespace MapGlobeVisibility
{
inline constexpr double MinimumLandElevationM = -1000.0;
inline constexpr double MaximumLandElevationM = 10000.0;
inline constexpr double EcefPaddingM = 8.0;

struct ElevationRange
{
    double minimum = 0.0;
    double maximum = 0.0;

    void include(double low, double high)
    {
        if (std::isfinite(low) && std::isfinite(high) && low <= high)
        {
            minimum = std::min(minimum, low);
            maximum = std::max(maximum, high);
        }
    }
};

// Native raster statistics are observations, not certified bounds on all
// finer tiles, especially around the edges of the bilinear sampling footprint.
// Only tighten to a decoded grid when every descendant uses that SAME grid.
// Otherwise retain the physical land envelope and expand with any observations.
inline ElevationRange terrainRange(
    bool all_descendants_use_grid, double grid_min, double grid_max,
    const std::optional<Aowis::TerrainWire::TerrainSourceStatistics> &source)
{
    ElevationRange range;
    if (!all_descendants_use_grid || !std::isfinite(grid_min) ||
        !std::isfinite(grid_max) || grid_min > grid_max)
        range.include(MinimumLandElevationM, MaximumLandElevationM);
    range.include(grid_min, grid_max);
    if (source && Aowis::TerrainWire::valid(*source))
        range.include(source->minimum_elevation_m, source->maximum_elevation_m);
    return range;
}

struct Vec3 { double x, y, z; };
inline double dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline double length(Vec3 a) { return std::sqrt(dot(a,a)); }
inline Vec3 scaled(Vec3 p, double a, double b) { return {p.x/a,p.y/a,p.z/b}; }

// In ellipsoid-scaled space the WGS84 ellipsoid is a unit sphere. Use an
// inner homothetic sphere to leave room for negative land elevations. A
// world-space bounding sphere maps inside a scaled sphere of radius r/b.
// Cull only if the ENTIRE sphere is inside the tangent cone AND beyond its
// tangent plane. Testing just the centre ray is not sufficient at the limb.
inline bool sphereOccluded(Vec3 eye, Vec3 center, double radius_m,
                           double a, double b, double occluder_depth_m)
{
    const double s = 1.0 - std::max(0.0, occluder_depth_m) / b;
    if (s <= 0 || !std::isfinite(radius_m) || radius_m < 0) return false;
    const Vec3 e = scaled(eye,a,b);
    const Vec3 c = scaled(center,a,b);
    const double d = length(e);
    if (!(d > s)) return false;
    const Vec3 axis{-e.x/d,-e.y/d,-e.z/d};
    const Vec3 v{c.x-e.x,c.y-e.y,c.z-e.z};
    const double t = dot(v,axis);
    const double r = (radius_m + EcefPaddingM) / b;
    const double sin_alpha = s/d;
    const double cos_alpha = std::sqrt(std::max(0.0,1.0-sin_alpha*sin_alpha));
    const double tangent_plane = d - s*s/d;
    if (!(t-r > tangent_plane)) return false;
    const Vec3 perpendicular{v.x-t*axis.x,v.y-t*axis.y,v.z-t*axis.z};
    return t*sin_alpha - length(perpendicular)*cos_alpha > r;
}

// Distance to the farthest potentially visible point in the outer relief
// envelope, using the same inner occluder. The tangent segments from eye and
// summit add; converting back with the major axis overbounds their length.
inline double farVisibleDistanceM(Vec3 eye, double a, double b,
                                  double min_height_m, double max_height_m)
{
    const double d = length(scaled(eye,a,b));
    const double inner = std::max(0.0,1.0+std::min(0.0,min_height_m)/b);
    const double outer = 1.0+std::max(0.0,max_height_m)/b;
    if (d <= inner) return a*(d+outer);
    return a*(std::sqrt(std::max(0.0,d*d-inner*inner)) +
              std::sqrt(std::max(0.0,outer*outer-inner*inner)));
}

// Angle from the patch midpoint to a point at lat, half_lon to its side.
inline double cornerAngle(double lat, double mid, double half_lon)
{
    const double p = std::sin((lat-mid)*0.5);
    const double q = std::sin(half_lon*0.5);
    return 2.0*std::asin(std::sqrt(std::clamp(p*p+std::cos(mid)*std::cos(lat)*q*q,0.0,1.0)));
}

// For z>=2 the longitude half-width is at most 45 degrees. The farthest
// direction from the lat/lon midpoint is at a corner: the dot product along
// either latitude edge is minimized at the longitude extremes, then along
// latitude at one endpoint. Use a stable haversine for deep quadtree levels.
inline double patchAngularRadius(double lat0, double lat1, double half_lon)
{
    const double mid = (lat0+lat1)*0.5;
    return std::max(cornerAngle(lat0,mid,half_lon),cornerAngle(lat1,mid,half_lon));
}
} // namespace MapGlobeVisibility
#endif
