#include "map/core/map_credits.h"

#include <QCoreApplication>
#include <QUrl>

namespace
{
QString translated(const char *text)
{
    return QCoreApplication::translate("MapCredits", text);
}

MapCredit openStreetMap()
{
    return {translated(QT_TRANSLATE_NOOP("MapCredits", "© OpenStreetMap contributors")), {},
            QStringLiteral("https://www.openstreetmap.org/copyright")};
}

bool below(const QString &host, const char *domain)
{
    const QString wanted = QString::fromLatin1(domain);
    return host == wanted || host.endsWith(QLatin1Char('.') + wanted);
}
}

QVector<MapCredit> MapCredits::imagery(const QString &provider_id, const QString &tile_url)
{
    // {s} and the like are no part of a valid host name.
    QString address = tile_url;
    address.remove(QLatin1Char('{')).remove(QLatin1Char('}'));
    const QString host = QUrl(address).host().toLower();
    if (provider_id == QStringLiteral("178a60e6-178a-507b-af86-f45427150986") || below(host, "opentopomap.org"))
        return {openStreetMap(),
                {QStringLiteral("SRTM"), {}, QStringLiteral("https://viewfinderpanoramas.org")},
                {translated(QT_TRANSLATE_NOOP("MapCredits", "Map style © OpenTopoMap (CC-BY-SA)")), {},
                 QStringLiteral("https://opentopomap.org/about")}};
    if (provider_id == QStringLiteral("49bda1b9-15aa-55e6-8933-2172c785e775")
        || (below(host, "openstreetmap.fr") && tile_url.contains(QStringLiteral("cyclosm"), Qt::CaseInsensitive)))
        return {openStreetMap(),
                {translated(QT_TRANSLATE_NOOP("MapCredits", "Map style CyclOSM")), {},
                 QStringLiteral("https://www.cyclosm.org")}};
    if (provider_id == QStringLiteral("0381bc44-67e9-5af9-aeb0-023ccba36658") || below(host, "openstreetmap.org")
        || below(host, "openstreetmap.fr") || below(host, "openstreetmap.de"))
        return {openStreetMap()};
    if (provider_id == QStringLiteral("a0d790c2-f231-55fd-b95e-23c9bd6cb3fc") || below(host, "arcgisonline.com")
        || below(host, "arcgis.com"))
        return {{QStringLiteral("© Esri, Vantor, Earthstar Geographics"),
                 QStringLiteral("Source: Esri, Vantor, Earthstar Geographics, and the GIS User Community"),
                 QStringLiteral("https://goto.arcgisonline.com/maps/World_Imagery")}};
    if (provider_id == QStringLiteral("c84ccc10-ff57-54d7-babf-e2e68a4dc7d2") || below(host, "google.com")
        || below(host, "googleapis.com"))
        return {{translated(QT_TRANSLATE_NOOP("MapCredits", "Imagery © Google")), {},
                 QStringLiteral("https://www.google.com/help/terms_maps/")}};
    return {};
}

QVector<MapCredit> MapCredits::terrain(const QString &dataset)
{
    if (!dataset.startsWith(QStringLiteral("copernicus"), Qt::CaseInsensitive))
        return {};
    // The wording that the licence asks for where the data have been adapted.
    return {{translated(QT_TRANSLATE_NOOP("MapCredits", "Terrain © DLR, Airbus (Copernicus)")),
             QStringLiteral("Produced using Copernicus WorldDEM-30 © DLR e.V. 2010-2014 and © Airbus Defence "
                            "and Space GmbH 2014-2018\nprovided under COPERNICUS by the European Union and ESA; "
                            "all rights reserved"),
             QStringLiteral("https://dataspace.copernicus.eu/explore-data/data-collections/"
                            "copernicus-contributing-missions/collections-description/COP-DEM")}};
}

void MapCredits::merge(QVector<MapCredit> *credits, const QVector<MapCredit> &more)
{
    for (const MapCredit &credit : more)
        if (!credits->contains(credit))
            credits->append(credit);
}
