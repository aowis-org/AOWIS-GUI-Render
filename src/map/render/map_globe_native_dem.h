#ifndef MAP_GLOBE_NATIVE_DEM_H
#define MAP_GLOBE_NATIVE_DEM_H

#include "geo/geo_wgs84_ellipsoid.h"
#include "map/data/map_native_dem_grid.h"
#include "map/render/map_native_dem_mesh.h"

// CPU geometry only. Imagery UVs refer to the supplied XYZ image tile;
// where a patch crosses its boundary UVs extend outside [0,1]. The
// geometry-tile wrapper below clips these triangles before submission.
std::optional<MapNativeDemMesh> buildMapGlobeNativeDemMesh(
    const MapNativeDemGrid &grid, const MapNativeDemPatch &patch,
    const MapTerrainTileAddress &imagery,
    const GeoWgs84Ellipsoid::EcefPositionD &render_origin,
    double vertical_exaggeration = 1.0);


// Native source mesh clipped to the geometry tile (its UVs remain local
// to this XYZ tile, just like the normal terrain path).
struct MapGlobeNativeDemTileMesh
{
    MapNativeDemMesh mesh;
    int surface_vertex_count = 0;
    int surface_index_count = 0;
};
std::optional<MapGlobeNativeDemTileMesh> buildMapGlobeNativeDemTile(
    const MapNativeDemGrid &grid, const MapTerrainTileAddress &tile,
    const GeoWgs84Ellipsoid::EcefPositionD &render_origin, double vertical_exaggeration);

#endif
