#include "map/render/map_globe_native_dem.h"

#include "geo/geo_web_mercator.h"
#include "map/render/map_globe_vertical_transform.h"

std::optional<MapNativeDemMesh> buildMapGlobeNativeDemMesh(
    const MapNativeDemGrid &grid, const MapNativeDemPatch &patch,
    const MapTerrainTileAddress &imagery,
    const GeoWgs84Ellipsoid::EcefPositionD &render_origin,
    double vertical_exaggeration)
{
    if (!isValidMapTerrainTileAddress(imagery)
        || !std::isfinite(render_origin.x) || !std::isfinite(render_origin.y)
        || !std::isfinite(render_origin.z))
        return std::nullopt;

    // Same datum treatment as the existing globe renderer. The native
    // vertical datum is retained in grid metadata; this is not a geoid
    // conversion.
    const MapGlobeVerticalTransform vertical(vertical_exaggeration);
    const auto project = [&](double longitude, double latitude, double elevation) {
        const auto ecef = GeoWgs84Ellipsoid::geodeticToEcefD(
            longitude, latitude, vertical.terrainHeightM(elevation));
        return MapNativeDemPosition{ecef.x-render_origin.x, ecef.y-render_origin.y,
                                    ecef.z-render_origin.z};
    };
    const auto texture = [&](double longitude, double latitude) {
        return MapNativeDemUv{float(GeoWebMercator::lonToTileX(longitude,imagery.zoom)-imagery.x),
                              float(GeoWebMercator::latToTileY(latitude,imagery.zoom)-imagery.y)};
    };
    return buildMapNativeDemMesh(grid.geometry, grid.elevations_m, patch, project, texture);
}
