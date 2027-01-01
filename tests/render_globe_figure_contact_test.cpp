#include "map/render/map_globe_character.h"
#include "map/render/map_globe_figure_contact.h"

#include <QFile>

#include <chrono>
#include <cmath>
#include <cstdio>

namespace
{
int failures = 0;
void check(bool ok, const char *what)
{
    if (ok)
        return;
    std::fprintf(stderr, "FAIL: %s\n", what);
    ++failures;
}

bool near(double a, double b, double tolerance)
{
    return std::abs(a - b) <= tolerance;
}

// Two triangles; corner, then the two sides.
void wall(MapGlobeVehiclePrimitive &primitive, const QVector3D &corner, const QVector3D &side, const QVector3D &up)
{
    const quint32 first = quint32(primitive.vertices.size());
    for (const QVector3D &place : {corner, corner + side, corner + side + up, corner + up})
    {
        primitive.vertices.append({place, QVector3D(0, 0, 1), QVector2D()});
        primitive.joints.push_back({0, 0, 0, 0});
        primitive.weights.push_back({1, 0, 0, 0});
    }
    for (const quint32 corner_index : {0u, 1u, 2u, 0u, 2u, 3u})
        primitive.indices.append(first + corner_index);
}

// A slab 0.6 m wide, 1.6 m tall and 0.2 m thick, with an arm stretched forwards
// (+z) at a height of 1.2 m on the right, and perhaps a loose flap in front.
MapGlobeVehicleAsset slab(bool arm, bool flap)
{
    MapGlobeVehicleAsset asset;
    MapGlobeVehicleNode root;
    root.mesh = 0;
    asset.nodes = {root};
    asset.skin.nodes = {0};
    asset.skin.inverseBind = {QMatrix4x4()};
    MapGlobeVehiclePrimitive body;
    wall(body, {-0.3f, 0, 0.1f}, {0.6f, 0, 0}, {0, 1.6f, 0});
    wall(body, {-0.3f, 0, -0.1f}, {0.6f, 0, 0}, {0, 1.6f, 0});
    wall(body, {-0.3f, 0, -0.1f}, {0, 0, 0.2f}, {0, 1.6f, 0});
    wall(body, {0.3f, 0, -0.1f}, {0, 0, 0.2f}, {0, 1.6f, 0});
    if (arm)
        wall(body, {0.2f, 1.2f, 0.1f}, {0, 0, 0.5f}, {0, 0.08f, 0});
    asset.meshes.append({body});
    if (flap)
    {
        MapGlobeVehiclePrimitive cloth;
        wall(cloth, {-0.2f, 0.4f, 0.15f}, {0.4f, 0, 0}, {0, 0.4f, 0});
        cloth.clothFreedom.assign(4, 0.1f);
        asset.meshes[0].append(cloth);
    }
    return asset;
}
}

int main(int argc, char **argv)
{
    const std::vector<QMatrix4x4> still(1);
    const QVector2D north(0, 1);
    const std::span<const MapGlobeCharacterCloth::Vertex> no_cloth;
    MapGlobeFigureSurface plain, reaching, flapped;
    plain.build(slab(false, false));
    reaching.build(slab(true, false));
    flapped.build(slab(false, true));
    check(!plain.empty() && plain.bodyPlaces() == plain.size(), "a body without cloth");
    check(flapped.bodyPlaces() == plain.size() && flapped.size() > plain.size(), "cloth comes last");

    const std::vector<QVector3D> player = plain.places(still, no_cloth, 0.0);
    check(near(mapGlobeFigureContactM(player, plain.places(still, no_cloth, 180.0), north), 0.22, 0.03), "chest to chest");
    check(near(mapGlobeFigureContactM(player, plain.places(still, no_cloth, 90.0), north), 0.42, 0.03), "chest to shoulder");
    check(near(mapGlobeFigureContactM(player, reaching.places(still, no_cloth, 180.0), north), 0.72, 0.03), "the arm touches first");
    check(near(mapGlobeFigureContactM(player, reaching.places(still, no_cloth, 0.0), north), 0.22, 0.03), "the arm points away");
    check(near(mapGlobeFigureContactM(player, reaching.places(still, no_cloth, 180.0), north, 0.6), 0.22, 0.03), "the arm is above the head");
    check(mapGlobeFigureContactM(player, reaching.places(still, no_cloth, 180.0), north, 2.0) == 0.0, "one above the other");
    const QVector2D aside = QVector2D(1, 0);
    check(near(mapGlobeFigureContactM(player, plain.places(still, no_cloth, 0.0), aside), 0.62, 0.03), "side by side");

    // The flap as the skeleton carries it, and blown out.
    check(near(mapGlobeFigureContactM(player, flapped.places(still, no_cloth, 180.0), north), 0.27, 0.03), "the flap at rest");
    std::vector<MapGlobeCharacterCloth::Vertex> blown;
    for (const QVector3D &place : {QVector3D(-0.2f, 0.4f, 0.4f), QVector3D(0.2f, 0.4f, 0.4f), QVector3D(0.2f, 0.8f, 0.4f), QVector3D(-0.2f, 0.8f, 0.4f)})
        blown.push_back({place, QVector3D(0, 0, 1)});
    check(near(mapGlobeFigureContactM(player, flapped.places(still, blown, 180.0), north), 0.52, 0.03), "the flap in the wind");

    // Aiming down at 45 degrees from 1.7 m, over flat ground and up a slope.
    const std::function<std::optional<double>(double)> flat = [](double way) { return std::optional(1.7 - way * std::sqrt(0.5)); };
    std::optional<double> way = mapGlobeAimAboveGround(flat, 0.9, 30.0);
    check(way && near(*way, 0.8 / std::sqrt(0.5), 0.01), "hips over flat ground");
    way = mapGlobeAimAboveGround([](double along) { return std::optional(1.7 - 0.2 * along); }, 0.9, 30.0);
    check(way && near(*way, 4.0, 0.01), "level view uphill");
    check(!mapGlobeAimAboveGround([](double along) { return std::optional(1.7 + 0.2 * along); }, 0.9, 30.0), "into the sky");
    check(!mapGlobeAimAboveGround([](double) { return std::optional<double>(); }, 0.9, 30.0), "ground unknown");
    way = mapGlobeAimAboveGround([](double along) { return std::optional(0.5 - along); }, 0.9, 30.0);
    check(way && *way > 0.1 && *way < 0.5, "from below the hips");

    // A jump of the hand is felt as a breeze, a slow way as it is.
    QVector3D wind;
    float fastest = 0.0f, hardest = 0.0f;
    for (int i = 0; i < 60; ++i)
    {
        const QVector3D before = wind;
        wind = mapGlobeCarriedWind(wind, QVector3D(300, 0, 40), 2.5, 1.0 / 60);
        fastest = std::max(fastest, wind.length());
        hardest = std::max(hardest, (wind - before).length() * 60.0f);
    }
    check(fastest > 2.4f && fastest <= 2.5f && hardest < 20.0f, "a throw stays within limits");
    for (int i = 0; i < 120; ++i)
        wind = mapGlobeCarriedWind(wind, QVector3D(0.5f, 0, 0), 2.5, 1.0 / 60);
    check(near(wind.x(), 0.5, 0.02) && near(wind.z(), 0.0, 0.01), "a slow way is felt as it is");

    // By hand: figures to measure, in metres and milliseconds.
    for (int i = 1; i < argc; ++i)
    {
        QFile file(QString::fromLocal8Bit(argv[i]));
        MapGlobeVehicleAsset asset;
        QString error;
        if (!file.open(QIODevice::ReadOnly) || !mapGlobeLoadVehicleAsset(file.readAll(), asset, error, {}))
            continue;
        using Clock = std::chrono::steady_clock;
        const Clock::time_point start = Clock::now();
        MapGlobeFigureSurface figure;
        figure.build(asset);
        const Clock::time_point built = Clock::now();
        MapGlobeCharacterAnimator animator;
        animator.useStridesOf(asset);
        animator.reset(0.0);
        const std::vector<QMatrix4x4> skin = animator.skinMatrices(asset);
        const std::vector<QVector3D> first = figure.places(skin, no_cloth, 0.0), second = figure.places(skin, no_cloth, 180.0);
        const double facing = mapGlobeFigureContactM(first, second, north);
        const Clock::time_point done = Clock::now();
        std::printf("%zu places (%zu body), built in %.0f ms, measured in %.2f ms; face to face %.2f, behind %.2f, beside %.2f\n",
                    figure.size(), figure.bodyPlaces(), std::chrono::duration<double, std::milli>(built - start).count(),
                    std::chrono::duration<double, std::milli>(done - built).count(), facing,
                    mapGlobeFigureContactM(first, figure.places(skin, no_cloth, 0.0), north),
                    mapGlobeFigureContactM(first, second, aside));
    }
    if (failures == 0)
        std::puts("figure contact: ok");
    return failures == 0 ? 0 : 1;
}
