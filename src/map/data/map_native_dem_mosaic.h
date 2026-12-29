#ifndef MAP_NATIVE_DEM_MOSAIC_H
#define MAP_NATIVE_DEM_MOSAIC_H

#include "map/data/map_native_dem_window.h"
#include <limits>
#include <span>
#include <cstdint>

// An original provider lattice and its unmodified float samples. No Qt or
// render dependency; also used by the CPU seam tests.
struct MapNativeDemWindowView
{
    MapNativeDemGeometry geometry;
    std::span<const float> elevations;
};
struct MapNativeDemMosaic
{
    MapNativeDemGeometry geometry;
    std::vector<float> elevations;
};

// Fold overlapping windows into one lattice cropped to the geometry tile,
// plus one surrounding source sample for normal calculation. A seam sample
// is copied exactly once; conflicting values or a different lattice reject
// the whole mosaic. Missing halo is allowed, missing core coverage is not.
inline std::optional<MapNativeDemMosaic> mapNativeDemMosaic(
    std::span<const MapNativeDemWindowView> windows,MapNativeDemBounds bounds)
{
    if(windows.empty() || !windows.front().geometry.valid()) return std::nullopt;
    const MapNativeDemGeometry &anchor=windows.front().geometry;
    if(!std::isfinite(bounds.west)||!std::isfinite(bounds.east)
        ||!std::isfinite(bounds.south)||!std::isfinite(bounds.north)
        ||bounds.west>=bounds.east||bounds.south>=bounds.north) return std::nullopt;
    const double west=(bounds.west-anchor.first_longitude_deg)/anchor.step_lon_deg;
    const double east=(bounds.east-anchor.first_longitude_deg)/anchor.step_lon_deg;
    const double north=(anchor.first_latitude_deg-bounds.north)/anchor.step_lat_deg;
    const double south=(anchor.first_latitude_deg-bounds.south)/anchor.step_lat_deg;
    // All participating windows are nearby bounded source tiles. Reject
    // extreme or invalid offsets before converting floating point to int.
    bool (*const bounded)(double)=[](double n){return std::isfinite(n)&&std::abs(n)<=4096;};
    if(!bounded(west)||!bounded(east)||!bounded(north)||!bounded(south)) return std::nullopt;
    const int c0=int(std::floor(west)),c1=int(std::ceil(east));
    const int r0=int(std::floor(north)),r1=int(std::ceil(south));
    const int left=c0-1,top=r0-1;
    MapNativeDemMosaic merged;
    merged.geometry={anchor.longitude(left),anchor.latitude(top),
                     anchor.step_lon_deg,anchor.step_lat_deg,c1-c0+3,r1-r0+3};
    if(!merged.geometry.valid()) return std::nullopt;
    const int cols=merged.geometry.columns,rows=merged.geometry.rows;
    merged.elevations.assign(merged.geometry.sampleCount(),std::numeric_limits<float>::quiet_NaN());
    std::vector<std::uint8_t> present(merged.geometry.sampleCount(),0);
    for(const MapNativeDemWindowView &window:windows)
    {
        const MapNativeDemGeometry &g=window.geometry;
        // Exact step identity is the Map server's native lattice contract.
        if(!g.valid()||g.step_lon_deg!=anchor.step_lon_deg||g.step_lat_deg!=anchor.step_lat_deg
            ||window.elevations.size()!=g.sampleCount()) return std::nullopt;
        const double x=(g.first_longitude_deg-anchor.first_longitude_deg)/anchor.step_lon_deg;
        const double y=(anchor.first_latitude_deg-g.first_latitude_deg)/anchor.step_lat_deg;
        if(!bounded(x)||!bounded(y)) return std::nullopt;
        const int ix=int(std::round(x)),iy=int(std::round(y));
        if(std::abs(x-ix)>1e-6||std::abs(y-iy)>1e-6) return std::nullopt;
        const int ox=ix-left,oy=iy-top;
        for(int r=std::max(0,-oy);r<std::min(g.rows,rows-oy);++r)
            for(int c=std::max(0,-ox);c<std::min(g.columns,cols-ox);++c)
            {
                const std::size_t dst=std::size_t(r+oy)*cols+c+ox;
                const float value=window.elevations[std::size_t(r)*g.columns+c];
                if(std::isinf(value)) return std::nullopt;
                if(present[dst])
                {
                    const float old=merged.elevations[dst];
                    if(old!=value && !(std::isnan(old)&&std::isnan(value))) return std::nullopt;
                }
                else
                {
                    merged.elevations[dst]=value;
                    present[dst]=1;
                }
            }
    }
    // A real no-data sample is not a missing acquisition; the triangle
    // builder will omit it and the clipped-area check decides fallback.
    for(int r=1;r<rows-1;++r)
        for(int c=1;c<cols-1;++c)
            if(!present[std::size_t(r)*cols+c]) return std::nullopt;
    return merged;
}
#endif
