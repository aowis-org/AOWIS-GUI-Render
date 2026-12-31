#ifndef MAP_GLOBE_FIGURE_PREVIEW_H
#define MAP_GLOBE_FIGURE_PREVIEW_H

#include "map/render/map_globe_vehicle_asset.h"

#include <QImage>

// A small picture of a figure for a menu, drawn without a GPU, so also from
// another thread: standing as in its clip "idle", from the front, transparent
// around it. Null if there is nothing to draw.
QImage mapGlobeFigurePreview(const MapGlobeVehicleAsset &asset, const QSize &size);

#endif // MAP_GLOBE_FIGURE_PREVIEW_H
