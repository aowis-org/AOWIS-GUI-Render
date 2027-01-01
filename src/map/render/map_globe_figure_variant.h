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

// The same figure in other clothes: "variants" and "options" in its figure.json,
// described in docs/host-integration.md. Parts are named like their materials in the GLB.
struct MapGlobeFigureVariant
{
    // Letters, digits, - and _ only. Of a variant without some of the options it is
    // followed by .no-<option> for each.
    QString id;
    QString base; // the id without that
    QStringList without; // parts that are not there
    std::vector<std::pair<QString, QVector3D>> colors; // parts of another colour, linear light
};
struct MapGlobeFigureVariants
{
    // Every variant with every choice of options, in this order; none if the figure only
    // comes as it is.
    std::vector<MapGlobeFigureVariant> all;
    QStringList names; // of the variants, as they are offered; one without a name if there is none
    QStringList options; // what may be taken off, as it is offered
    // `off`: one bit for each option, set if it is taken off.
    int index(int variant, unsigned off) const { return (variant << this->options.size()) + int(off); }
    int variantOf(int index) const { return index >> this->options.size(); }
    unsigned offOf(int index) const { return unsigned(index) & ((1u << this->options.size()) - 1u); }
    bool choice() const { return this->all.size() > 1; }
};
// What cannot be used is left out and told in `problems`.
MapGlobeFigureVariants mapGlobeReadFigureVariants(const QByteArray &json, QStringList &problems);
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
