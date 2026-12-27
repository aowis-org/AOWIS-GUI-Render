#ifndef MAP_NATIVE_DEM_GEOMETRY_H
#define MAP_NATIVE_DEM_GEOMETRY_H

#include <cmath>
#include <cstddef>

// Source sample centres from /terrain/v1/native/grid, not pixel corners.
// The 512 limit belongs to the Map server's current window endpoint, not
// the size of the DEM or the maximum area the renderer may eventually show.
struct MapNativeDemGeometry
{
    static constexpr int MaximumWindowSamplesPerAxis = 512;
    double first_longitude_deg = 0;
    double first_latitude_deg = 0;
    double step_lon_deg = 0;
    double step_lat_deg = 0;
    int columns = 0;
    int rows = 0;

    double longitude(int col) const { return first_longitude_deg + col * step_lon_deg; }
    double latitude(int row) const { return first_latitude_deg - row * step_lat_deg; }
    double westEdge() const { return longitude(0) - step_lon_deg / 2; }
    double eastEdge() const { return longitude(columns - 1) + step_lon_deg / 2; }
    double northEdge() const { return latitude(0) + step_lat_deg / 2; }
    double southEdge() const { return latitude(rows - 1) - step_lat_deg / 2; }
    std::size_t sampleCount() const { return std::size_t(columns) * std::size_t(rows); }

    bool valid() const
    {
        return columns >= 1 && columns <= MaximumWindowSamplesPerAxis
            && rows >= 1 && rows <= MaximumWindowSamplesPerAxis
            && std::isfinite(first_longitude_deg) && std::isfinite(first_latitude_deg)
            && std::isfinite(step_lon_deg) && step_lon_deg > 0 && step_lon_deg <= 360
            && std::isfinite(step_lat_deg) && step_lat_deg > 0 && step_lat_deg <= 180
            && first_longitude_deg >= -180 && longitude(columns - 1) <= 180
            && first_latitude_deg <= 90 && latitude(rows - 1) >= -90;
    }
};

#endif
