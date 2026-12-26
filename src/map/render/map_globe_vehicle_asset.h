#ifndef MAP_GLOBE_VEHICLE_ASSET_H
#define MAP_GLOBE_VEHICLE_ASSET_H

#include "map/render/map_globe_vehicle_collision.h"

#include <QImage>
#include <QMatrix4x4>
#include <QString>
#include <QVector>
#include <QVector2D>
#include <QVector3D>
#include <QVector4D>

struct MapGlobeVehicleVertex {
    QVector3D position;
    QVector3D normal;
    QVector2D uv;
};
struct MapGlobeVehiclePrimitive {
    QVector<MapGlobeVehicleVertex> vertices;
    QVector<quint32> indices;
    int material = -1;
};
struct MapGlobeVehicleMaterial {
    QVector4D baseColor{1,1,1,1};
    int baseColorImage = -1;
    QString alphaMode = QStringLiteral("OPAQUE");
    float alphaCutoff = 0.5f;
    bool doubleSided = false;
};
struct MapGlobeVehicleNode {
    QString name;
    int mesh = -1;
    QMatrix4x4 transform;
};
struct MapGlobeVehicleAsset {
    QVector<QVector<MapGlobeVehiclePrimitive>> meshes;
    QVector<MapGlobeVehicleNode> nodes;
    QVector<MapGlobeVehicleMaterial> materials;
    QVector<QImage> images;
};
// Loads embedded, uncompressed GLB 2.0 triangle meshes. Node transforms are
// accumulated in asset space; mesh data is shared between node instances.
bool mapGlobeLoadVehicleAsset(const QString &path, MapGlobeVehicleAsset &asset, QString &error);
// Exact bounds of the indexed, node-transformed model vertices; unreferenced
// vertices and non-mesh scene nodes cannot enlarge the collider.
std::optional<MapGlobeVehicleBounds> mapGlobeVehicleBounds(const MapGlobeVehicleAsset &asset);
#endif
