#ifndef MAP_NATIVE_DEM_GRID_H
#define MAP_NATIVE_DEM_GRID_H

#include "map/data/map_native_dem_geometry.h"
#include "map/data/map_native_dem_window.h"
#include "map/data/map_terrain_tile.h"

#include <vector>

// Unquantized provider-native elevations; unlike MapTerrainTile this has
// no Web Mercator address and does not guarantee square dimensions.
struct MapNativeDemGrid
{
    MapNativeDemGeometry geometry;
    QString dataset;
    MapTerrainVerticalDatum vertical_datum = MapTerrainVerticalDatum::Unknown;
    std::vector<float> elevations_m;
};

QString mapNativeDemWindowKey(const QString &dataset, MapNativeDemWindowAddress address);
QString mapNativeDemWindowEndpoint(const QString &dataset, MapNativeDemWindowAddress address);

std::optional<MapNativeDemGrid> decodeMapNativeDemGrid(
    const QByteArray &data, const QString &expected_dataset, QString *error_message = nullptr);

#endif
