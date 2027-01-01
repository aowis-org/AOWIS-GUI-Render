#ifndef MAP_GLOBE_FIGURE_VARIANT_H
#define MAP_GLOBE_FIGURE_VARIANT_H

#include "map/render/map_globe_vehicle_asset.h"

#include <QByteArray>
#include <QImage>
#include <QString>
#include <QStringList>
#include <QVector3D>

#include <map>
#include <set>
#include <utility>
#include <vector>

// The same figure in other clothes: "variants" in its figure.json, described in
// docs/host-integration.md. Parts are named like their materials in the GLB.
struct MapGlobeFigureVariant
{
    QString id; // letters, digits, - and _ only
    QString name; // as it is offered
    QStringList without; // parts that are not there
    std::vector<std::pair<QString, QVector3D>> colors; // parts of another colour, linear light
};
// None if the figure only comes as it is. What cannot be used is left out and told in `problems`.
std::vector<MapGlobeFigureVariant> mapGlobeReadFigureVariants(const QByteArray &json, QStringList &problems);
// The one of this id, otherwise the first one; null without any.
const MapGlobeFigureVariant *mapGlobeFigureVariant(const std::vector<MapGlobeFigureVariant> &variants, const QString &id);

// The same by index into the materials of a figure.
struct MapGlobeFigureOutfit
{
    std::set<int> without;
    std::map<int, QVector3D> colors;
};
// Names that no material has are told in `problems`.
MapGlobeFigureOutfit mapGlobeFigureOutfit(const MapGlobeVehicleAsset &asset, const MapGlobeFigureVariant &variant, QStringList *problems = nullptr);
void mapGlobeLeaveOut(MapGlobeVehicleAsset &asset, const std::set<int> &materials);

// Another colour replaces the one of the picture: light and dark places stay, and the
// part is as bright as the colour on average. fs_globe_vehicle.sc does the same.
float mapGlobeMeanLuminance(const QImage &image); // linear light
QImage mapGlobeRecolored(const QImage &image, const QVector3D &color);

#endif // MAP_GLOBE_FIGURE_VARIANT_H
