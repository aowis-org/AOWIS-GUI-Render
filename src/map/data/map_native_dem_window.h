#ifndef MAP_NATIVE_DEM_WINDOW_H
#define MAP_NATIVE_DEM_WINDOW_H

#include "map/data/map_native_dem_geometry.h"
#include <algorithm>
#include <functional>
#include <optional>
#include <vector>

// Stable geographic request/cache address, not a resampling grid. Map server
// snaps the padded bounds to the provider's actual native sample lattice.
struct MapNativeDemWindowAddress
{
    static constexpr int WindowsPerDegree = 32;
    static constexpr int Columns = 360 * WindowsPerDegree;
    static constexpr int Rows = 170 * WindowsPerDegree;
    int x = -1;
    int y = -1; // north to south, from 85 N
    bool valid() const { return x >= 0 && x < Columns && y >= 0 && y < Rows; }
};

struct MapNativeDemBounds { double west, south, east, north; };

inline std::optional<MapNativeDemWindowAddress> mapNativeDemWindowAt(double lon, double lat)
{
    if (!std::isfinite(lon) || !std::isfinite(lat) || lon < -180 || lon >= 180
        || lat < -85 || lat > 85)
        return std::nullopt;
    using A = MapNativeDemWindowAddress;
    return A{std::min(A::Columns-1,int((lon+180)*A::WindowsPerDegree)),
             std::min(A::Rows-1,int((85-lat)*A::WindowsPerDegree))};
}

// The core defines unique future triangle ownership. The halo is for shared
// vertices and normals, not another layer to draw. About 7 arcseconds covers
// the widest Copernicus GLO30 sample spacing (6 arcseconds). At the service
// coverage edge or a source spacing change, server rejection is a normal
// native-unavailable case: the existing normalized mesh remains the fallback.
inline MapNativeDemBounds mapNativeDemWindowBounds(MapNativeDemWindowAddress address, bool halo = true)
{
    constexpr double span = 1.0 / MapNativeDemWindowAddress::WindowsPerDegree;
    const double padding = halo ? 1.0 / 512 : 0;
    const double west = -180 + address.x * span;
    const double north = 85 - address.y * span;
    return {std::max(-180.0,west-padding),std::max(-85.0,north-span-padding),
            std::min(180.0,west+span+padding),std::min(85.0,north+padding)};
}

// Enumerate core windows intersecting a geometry tile. No resampling:
// the fixed addresses are only acquisition keys. The halo in each request
// provides the samples just across the core boundaries.
inline std::vector<MapNativeDemWindowAddress> mapNativeDemWindowsForBounds(MapNativeDemBounds b)
{
    if (!std::isfinite(b.west)||!std::isfinite(b.east)||!std::isfinite(b.south)||!std::isfinite(b.north)
        || b.west>=b.east || b.south>=b.north || b.west< -180 || b.east>180
        || b.south< -85 || b.north>85) return {};
    const std::optional<MapNativeDemWindowAddress> first=mapNativeDemWindowAt(b.west,b.north);
    const std::optional<MapNativeDemWindowAddress> last=mapNativeDemWindowAt(std::nextafter(b.east,b.west),std::nextafter(b.south,b.north));
    if (!first||!last) return {};
    // Native engineering tiles cover a few core windows, not continents.
    if(last->x-first->x>3||last->y-first->y>3) return {};
    std::vector<MapNativeDemWindowAddress> windows;
    for(int y=first->y;y<=last->y;++y)
        for(int x=first->x;x<=last->x;++x) windows.push_back({x,y});
    return windows;
}

inline bool mapNativeDemCoversWindow(const MapNativeDemGeometry &geometry, MapNativeDemWindowAddress address)
{
    if (!geometry.valid() || !address.valid()) return false;
    const MapNativeDemBounds bounds = mapNativeDemWindowBounds(address);
    constexpr double tolerance = 1e-8;
    // The returned footprint must cover the requested bounds, with at most
    // one source cell of extra coverage per side (source snapping).
    const std::function<bool(double, double)> aligned = [tolerance](double excess, double step) {
        return excess >= -tolerance && excess <= step + tolerance;
    };
    return aligned(bounds.west-geometry.westEdge(),geometry.step_lon_deg)
        && aligned(geometry.eastEdge()-bounds.east,geometry.step_lon_deg)
        && aligned(bounds.south-geometry.southEdge(),geometry.step_lat_deg)
        && aligned(geometry.northEdge()-bounds.north,geometry.step_lat_deg);
}
#endif
