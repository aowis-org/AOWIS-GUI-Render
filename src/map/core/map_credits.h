#ifndef MAP_CREDITS_H
#define MAP_CREDITS_H

#include <QString>
#include <QVector>

// A credit that a source of map data asks for, shown on the map.
struct MapCredit
{
    QString text;    // short, for the corner of the map
    QString notice;  // the source's full wording, empty if text says it all
    QString url;     // its licence or terms

    bool operator==(const MapCredit &other) const = default;
};

namespace MapCredits
{
// Credits of an imagery source by its provider id or, for providers the user
// has added, by the address of its tiles. Empty for unknown sources.
QVector<MapCredit> imagery(const QString &provider_id, const QString &tile_url);
// Credits of a terrain dataset (MapTerrainDatasetInfo::dataset).
QVector<MapCredit> terrain(const QString &dataset);
// Appends those that are not yet in the list.
void merge(QVector<MapCredit> *credits, const QVector<MapCredit> &more);
}

#endif // MAP_CREDITS_H
