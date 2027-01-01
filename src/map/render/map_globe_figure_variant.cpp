#include "map/render/map_globe_figure_variant.h"

#include <QColor>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>

#include <algorithm>
#include <array>
#include <cmath>

namespace
{
float linear(float value)
{
    return value <= 0.04045f ? value / 12.92f : std::pow((value + 0.055f) / 1.055f, 2.4f);
}

int srgb(float value)
{
    const float clamped = std::clamp(value, 0.0f, 1.0f);
    return int(std::lround(255.0f * (clamped <= 0.0031308f ? 12.92f * clamped : 1.055f * std::pow(clamped, 1.0f / 2.4f) - 0.055f)));
}

const std::array<float, 256> &linearBytes()
{
    static const std::array<float, 256> table = []()
    {
        std::array<float, 256> result{};
        for (std::size_t i = 0; i < result.size(); ++i)
            result[i] = linear(float(i) / 255.0f);
        return result;
    }();
    return table;
}

float luminance(QRgb pixel)
{
    const std::array<float, 256> &bytes = linearBytes();
    return 0.2126f * bytes[std::size_t(qRed(pixel))] + 0.7152f * bytes[std::size_t(qGreen(pixel))] + 0.0722f * bytes[std::size_t(qBlue(pixel))];
}
}

MapGlobeFigureVariants mapGlobeReadFigureVariants(const QByteArray &json, QStringList &problems)
{
    MapGlobeFigureVariants result;
    std::vector<MapGlobeFigureVariant> variants;
    // mapGlobeReadFigureConfig() tells what is wrong with the whole.
    const QJsonObject root = QJsonDocument::fromJson(json).object();
    if (root.value(QStringLiteral("version")).toInt(1) != 1)
        return result;
    const QJsonValue list = root.value(QStringLiteral("variants"));
    if (!list.isUndefined() && !list.isArray())
        problems.append(QStringLiteral("\"variants\" is not a list"));
    static const QRegularExpression Id(QStringLiteral("^[A-Za-z0-9_-]{1,40}$"));
    for (const QJsonValue &item : list.toArray())
    {
        const QJsonObject object = item.toObject();
        MapGlobeFigureVariant variant;
        variant.id = object.value(QStringLiteral("id")).toString();
        if (!Id.match(variant.id).hasMatch()
            || std::any_of(variants.begin(), variants.end(), [&variant](const MapGlobeFigureVariant &one) { return one.id == variant.id; }))
        {
            problems.append(QStringLiteral("a variant needs an \"id\" of its own of letters, digits, - and _, not \"%1\"").arg(variant.id));
            continue;
        }
        variant.base = variant.id;
        for (const QJsonValue &part : object.value(QStringLiteral("without")).toArray())
            variant.without.append(part.toString());
        const QJsonObject colors = object.value(QStringLiteral("colors")).toObject();
        for (const QString &part : colors.keys())
        {
            const QColor color = QColor::fromString(colors.value(part).toString());
            if (color.isValid())
                variant.colors.push_back({part, {linear(color.redF()), linear(color.greenF()), linear(color.blueF())}});
            else
                problems.append(QStringLiteral("the colour of \"%1\" is not like \"#802030\"").arg(part));
        }
        variants.push_back(variant);
        result.names.append(object.value(QStringLiteral("name")).toString(variant.id));
    }
    struct Option
    {
        QString id;
        QStringList parts;
    };
    std::vector<Option> options;
    constexpr std::size_t MostOptions = 3; // each doubles the number of looks
    for (const QJsonValue &item : root.value(QStringLiteral("options")).toArray())
    {
        const QJsonObject object = item.toObject();
        Option option;
        option.id = object.value(QStringLiteral("id")).toString();
        for (const QJsonValue &part : object.value(QStringLiteral("parts")).toArray())
            option.parts.append(part.toString());
        if (!Id.match(option.id).hasMatch() || option.parts.isEmpty() || options.size() == MostOptions
            || std::any_of(options.begin(), options.end(), [&option](const Option &one) { return one.id == option.id; }))
        {
            problems.append(QStringLiteral("the option \"%1\" needs an \"id\" of its own and \"parts\", and there can be three").arg(option.id));
            continue;
        }
        options.push_back(option);
        result.options.append(object.value(QStringLiteral("name")).toString(option.id));
    }
    if (variants.empty() && !options.empty())
    {
        variants.emplace_back();
        result.names.append(QString());
    }
    for (const MapGlobeFigureVariant &variant : variants)
        for (unsigned off = 0; off < (1u << options.size()); ++off)
        {
            MapGlobeFigureVariant one = variant;
            for (std::size_t i = 0; i < options.size(); ++i)
                if (off & (1u << i))
                {
                    one.id += QStringLiteral(".no-") + options[i].id;
                    one.without += options[i].parts;
                }
            result.all.push_back(one);
        }
    return result;
}

const MapGlobeFigureVariant *mapGlobeFigureVariant(const std::vector<MapGlobeFigureVariant> &variants, const QString &id)
{
    for (const MapGlobeFigureVariant &one : variants)
        if (one.id == id)
            return &one;
    return variants.empty() ? nullptr : &variants.front();
}

MapGlobeFigureOutfit mapGlobeFigureOutfit(const MapGlobeVehicleAsset &asset, const MapGlobeFigureVariant &variant, QStringList *problems)
{
    MapGlobeFigureOutfit result;
    const std::function<std::vector<int>(const QString &)> named = [&asset, problems](const QString &part)
    {
        std::vector<int> found;
        for (int i = 0; i < int(asset.materials.size()); ++i)
            if (asset.materials.at(i).name == part)
                found.push_back(i);
        if (found.empty() && problems)
            problems->append(QStringLiteral("there is no part \"%1\"").arg(part));
        return found;
    };
    for (const QString &part : variant.without)
        for (const int material : named(part))
            result.without.insert(material);
    for (const std::pair<QString, QVector3D> &one : variant.colors)
        for (const int material : named(one.first))
            result.colors[material] = one.second;
    return result;
}

void mapGlobeLeaveOut(MapGlobeVehicleAsset &asset, const std::set<int> &materials)
{
    if (materials.empty())
        return;
    for (QVector<MapGlobeVehiclePrimitive> &mesh : asset.meshes)
        mesh.removeIf([&materials](const MapGlobeVehiclePrimitive &one) { return materials.contains(one.material); });
}

float mapGlobeMeanLuminance(const QImage &image)
{
    const QImage pixels = image.convertToFormat(QImage::Format_ARGB32);
    // A few thousand of them are enough.
    const int step = std::max(1, std::max(pixels.width(), pixels.height()) / 128);
    double sum = 0.0;
    int count = 0;
    for (int y = 0; y < pixels.height(); y += step)
    {
        const QRgb *const line = reinterpret_cast<const QRgb *>(pixels.constScanLine(y));
        for (int x = 0; x < pixels.width(); x += step, ++count)
            sum += double(luminance(line[x]));
    }
    return count > 0 ? std::max(0.001f, float(sum / count)) : 1.0f;
}

QImage mapGlobeRecolored(const QImage &image, const QVector3D &color)
{
    QImage result = image.convertToFormat(QImage::Format_ARGB32);
    const QVector3D scaled = color / mapGlobeMeanLuminance(result);
    for (int y = 0; y < result.height(); ++y)
    {
        QRgb *const line = reinterpret_cast<QRgb *>(result.scanLine(y));
        for (int x = 0; x < result.width(); ++x)
        {
            const QVector3D light = scaled * luminance(line[x]);
            line[x] = qRgba(srgb(light.x()), srgb(light.y()), srgb(light.z()), qAlpha(line[x]));
        }
    }
    return result;
}
