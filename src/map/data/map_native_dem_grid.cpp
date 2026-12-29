#include "map/data/map_native_dem_grid.h"
#include "map/data/map_terrain_dataset.h"

#include <QJsonDocument>
#include <QJsonObject>
#include <QtEndian>
#include <QUrl>
#include <QUrlQuery>

#include <bit>
#include <functional>
#include <limits>

std::optional<MapNativeDemGrid> decodeMapNativeDemGrid(
    const QByteArray &data, const QString &expected_dataset, QString *error_message)
{
    const std::function<std::optional<MapNativeDemGrid>(const char *)> fail = [&](const char *message) -> std::optional<MapNativeDemGrid> {
        if (error_message) *error_message = QString::fromLatin1(message);
        return std::nullopt;
    };
    if (error_message) error_message->clear();
    if (data.size() < 4) return fail("Truncated native DEM header");

    const quint32 metadata_bytes = qFromLittleEndian<quint32>(data.constData());
    // Map server reserves 4096 bytes for its metadata; reject oversized
    // documents before parsing or trusting any dimensions.
    if (metadata_bytes == 0 || metadata_bytes > 4096 || metadata_bytes > data.size() - 4)
        return fail("Invalid native DEM metadata size");
    QJsonParseError json_error;
    const QJsonDocument document = QJsonDocument::fromJson(data.mid(4, metadata_bytes), &json_error);
    if (json_error.error != QJsonParseError::NoError || !document.isObject())
        return fail("Invalid native DEM metadata");
    const QJsonObject metadata = document.object();
    const std::function<double(const char *)> real = [&](const char *key) {
        return metadata.value(QString::fromLatin1(key)).toDouble(std::numeric_limits<double>::quiet_NaN());
    };
    const std::function<int(const char *)> dimension = [&](const char *key) {
        const double n = real(key);
        return n >= 1 && n <= MapNativeDemGeometry::MaximumWindowSamplesPerAxis
            && std::floor(n) == n ? int(n) : 0;
    };
    MapNativeDemGrid result;
    result.dataset = metadata.value(QStringLiteral("dataset")).toString();
    if (!isValidMapTerrainDatasetId(result.dataset) || result.dataset != expected_dataset)
        return fail("Unexpected native DEM dataset");
    if (metadata.value(QStringLiteral("horizontal_crs")).toString() != QStringLiteral("EPSG:4326")
        || metadata.value(QStringLiteral("nodata")).toString() != QStringLiteral("NaN"))
        return fail("Unsupported native DEM CRS or no-data encoding");
    const std::optional<MapTerrainVerticalDatum> datum = mapTerrainVerticalDatumFromId(metadata.value(QStringLiteral("vertical_datum")).toString());
    if (!datum) return fail("Invalid native DEM vertical datum");
    result.vertical_datum = *datum;
    result.geometry = {real("first_longitude_deg"), real("first_latitude_deg"),
                       real("step_lon_deg"), real("step_lat_deg"),
                       dimension("columns"), dimension("rows")};
    if (!result.geometry.valid()) return fail("Invalid native DEM geometry");

    const qsizetype start = 4 + qsizetype(metadata_bytes);
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
    const std::size_t count = result.geometry.sampleCount();
    if (data.size() - start != qsizetype(count * sizeof(float)))
        return fail("Invalid native DEM sample payload size");
    result.elevations_m.resize(count);
    for (std::size_t i = 0; i < count; ++i)
    {
        const std::uint32_t bits = qFromLittleEndian<quint32>(data.constData() + start + i * sizeof(float));
        const float elevation = std::bit_cast<float>(bits);
        if (std::isinf(elevation)) return fail("Invalid infinite native DEM elevation");
        result.elevations_m[i] = elevation;
    }
    return result;
}

QString mapNativeDemWindowKey(const QString &dataset, MapNativeDemWindowAddress address)
{
    if (!isValidMapTerrainDatasetId(dataset) || !address.valid()) return {};
    return QStringLiteral("native-dem/v1/%1/%2/%3").arg(dataset).arg(address.x).arg(address.y);
}

QString mapNativeDemWindowEndpoint(const QString &dataset, MapNativeDemWindowAddress address)
{
    if (mapNativeDemWindowKey(dataset,address).isEmpty()) return {};
    const MapNativeDemBounds bounds = mapNativeDemWindowBounds(address);
    QUrlQuery query;
    query.addQueryItem(QStringLiteral("dataset"),dataset);
    query.addQueryItem(QStringLiteral("west"),QString::number(bounds.west,'g',17));
    query.addQueryItem(QStringLiteral("south"),QString::number(bounds.south,'g',17));
    query.addQueryItem(QStringLiteral("east"),QString::number(bounds.east,'g',17));
    query.addQueryItem(QStringLiteral("north"),QString::number(bounds.north,'g',17));
    return QStringLiteral("/terrain/v1/native/grid?") + query.toString(QUrl::FullyEncoded);
}
