#include "map/bgfx/map_bgfx_globe_vehicle_shadow_gpu.h"
#include <cmath>
#include <cstdio>

// The shadow map lookup of a model must hit the same atlas point as the
// ground's (MapGlobeVehicleShadowSampling), and depth must grow away from the
// sun. No graphics device needed.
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
}

int main()
{
    using Vector = aowis::physics::Vector;
    using Frame = MapGlobeVehicleShadowFrame;
    const GeoWgs84Ellipsoid::EcefPositionD first = GeoWgs84Ellipsoid::geodeticToEcefD(8.0, 50.0, 200.0);
    const GeoWgs84Ellipsoid::LocalFrame local = GeoWgs84Ellipsoid::localFrameAtGeodetic(8.0, 50.0, 200.0);
    const QVector3D sun = (local.up + local.north * 0.5f - local.east * 0.5f).normalized();
    const std::optional<Frame> light = Frame::make({sun.x(), sun.y(), sun.z()}, {local.up.x(), local.up.y(), local.up.z()});
    check(light.has_value(), "light frame");
    if (!light)
        return 1;
    const MapGlobeVehicleBounds bounds{{-1, 0, -2}, {1, 2, 2}};
    // Two models three metres apart, the second turned by 40 degrees.
    std::array<MapBgfxGlobeVehicleDrawPose, 3> poses;
    MapBgfxGlobeVehicleShadowFrame frame;
    MapGlobeVehicleShadowSampling ground;
    ground.setAnchor({});
    for (std::size_t i = 0; i < poses.size(); ++i)
    {
        const double east = i == 2 ? 100.0 : 3.0 * double(i);
        poses[i].origin = {first.x + east * local.east.x(), first.y + east * local.east.y(), first.z + east * local.east.z()};
        poses[i].basis.setColumn(0, QVector4D(local.east, 0));
        poses[i].basis.setColumn(1, QVector4D(local.north, 0));
        poses[i].basis.setColumn(2, QVector4D(local.up, 0));
        poses[i].basis.rotate(-40.0f * float(i), 0, 0, 1);
        poses[i].bounds = &bounds;
        frame.casters.push_back({i, poses[i].origin, *light, 3.5});
        ground.append({poses[i].origin.x - first.x, poses[i].origin.y - first.y, poses[i].origin.z - first.z}, *light, 3.5, 3.0, -24.0);
    }
    MapBgfxGlobeVehicleLighting::Scene unlit;
    frame.applyTo(1, poses[1], unlit);
    check(unlit.shadow_count == 0, "no shadows without a depth atlas");
    frame.depth = {7};
    frame.cell_size = 1024;
    MapBgfxGlobeVehicleLighting::Scene scene;
    frame.applyTo(1, poses[1], scene);
    check(scene.shadow_count == 2, "itself and its neighbour, not the distant one");
    check(scene.shadow_depth.idx == 7 && std::abs(scene.shadow_texel_m - 7.0f / 1024) < 1e-6f, "atlas and texel size");
    const QVector3D point(0.4f, -0.7f, 1.1f);
    const QVector3D world = poses[1].basis.mapVector(point);
    const Vector relative{poses[1].origin.x - first.x + world.x(), poses[1].origin.y - first.y + world.y(),
                          poses[1].origin.z - first.z + world.z()};
    const std::array<int, 2> caster_slots{1, 0}; // itself comes first
    for (int i = 0; i < scene.shadow_count; ++i)
    {
        const QVector3D seen = scene.shadow_matrices[std::size_t(i)].map(point);
        const std::optional<std::array<double, 2>> expected = ground.sampleUv(caster_slots[std::size_t(i)], relative);
        check(expected && std::abs(seen.x() - (*expected)[0]) < 1e-4 && std::abs(seen.y() - (*expected)[1]) < 1e-4,
              "same atlas point as the ground's shadow");
        const std::array<float, 4> &cell = scene.shadow_cells[std::size_t(i)];
        check(seen.x() > cell[0] && seen.x() < cell[2] && seen.y() > cell[1] && seen.y() < cell[3], "inside the caster's cell");
        const QVector3D sun_local = poses[1].basis.inverted().mapVector(sun);
        check(scene.shadow_matrices[std::size_t(i)].map(point + sun_local).z() < seen.z() - 0.1f, "nearer to the sun is less deep");
    }
    const QVector3D centre = scene.shadow_matrices[0].map(QVector3D());
    check(std::abs(centre.z() - 0.5f) < 1e-5f, "own origin at half depth, as in the caster pass");
    if (failures == 0)
        std::puts("Globe vehicle lighting tests passed");
    return failures == 0 ? 0 : 1;
}
