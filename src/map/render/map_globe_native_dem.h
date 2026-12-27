#ifndef MAP_GLOBE_NATIVE_DEM_H
#define MAP_GLOBE_NATIVE_DEM_H

#include "geo/geo_wgs84_ellipsoid.h"
#include "map/data/map_native_dem_grid.h"
#include "map/render/map_native_dem_mesh.h"

// CPU geometry only. Imagery UVs refer to the supplied XYZ image tile;
// where a patch crosses its boundary UVs extend outside [0,1]. The future
// surface integration must clip/split those triangles or use a texture
// covering the entire patch. No change to existing quadtree meshes yet.
std::optional<MapNativeDemMesh> buildMapGlobeNativeDemMesh(
    const MapNativeDemGrid &grid, const MapNativeDemPatch &patch,
    const MapTerrainTileAddress &imagery,
    const GeoWgs84Ellipsoid::EcefPositionD &render_origin,
    double vertical_exaggeration = 1.0);

#endif
