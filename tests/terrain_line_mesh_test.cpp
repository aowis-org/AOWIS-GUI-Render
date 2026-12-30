#include "map/bgfx/map_bgfx_terrain_line_mesh.h"

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace
{
using Mesh = MapBgfxTerrainLineMesh;

void check(bool condition, const char *what)
{
    if (condition)
        return;
    std::cerr << "FAILED: " << what << '\n';
    std::exit(EXIT_FAILURE);
}

std::vector<MapBgfxTerrainLines::Point> line(double longitude, double latitude, int count)
{
    std::vector<MapBgfxTerrainLines::Point> points;
    for (int i = 0; i < count; ++i)
        points.push_back({longitude + 0.0001 * i, latitude, 2.0f, i % 2 == 0});
    return points;
}

double distance(const float (&a)[3], const float (&b)[3])
{
    return std::hypot(double(a[0]) - b[0], double(a[1]) - b[1], double(a[2]) - b[2]);
}
}

int main()
{
    MapBgfxTerrainLines lines;
    lines.add(line(8.0, 50.0, 200));
    lines.add(line(8.0, 50.0, 1));
    lines.add(line(8.1, 50.1, 3));
    check(lines.points().size() == 203 && lines.ends() == std::vector<std::size_t>({200, 203}), "a point is no line");

    // --- 2D ---------------------------------------------------------------------
    Mesh flat;
    flat.buildFlat(lines);
    const std::vector<Mesh::Vertex> vertices = flat.vertices();
    check(vertices.size() == 406 && flat.indices().size() == (199 + 2) * 6, "no piece between two lines");
    check(vertices[0].signed_width == 2.0f && vertices[1].signed_width == -2.0f && vertices[0].edge == 1.0f
              && vertices[2].edge == 0.0f, "two sides, width and edge");
    check(distance(vertices[0].position, vertices[0].previous) == 0.0
              && distance(vertices[0].next, vertices[2].position) == 0.0
              && distance(vertices[2].previous, vertices[0].position) == 0.0
              && distance(vertices[398].next, vertices[398].position) == 0.0
              && distance(vertices[400].previous, vertices[400].position) == 0.0, "neighbours only in the same line");
    check(std::abs(flat.flatOrigin().x + vertices[400].position[0] - MapBgfx2d::worldFromWgs84(8.1, 50.1).x) < 1e-9
              && std::abs(flat.flatOrigin().y + vertices[400].position[1] - MapBgfx2d::worldFromWgs84(8.1, 50.1).y) < 1e-9,
          "world position");
    {
        MapBgfxTerrainLines date_line;
        date_line.add({{179.9, 10.0}, {-179.9, 10.0}});
        Mesh across;
        across.buildFlat(date_line);
        check(std::abs(across.vertices()[2].position[0] - 0.2 / 360.0) < 1e-8, "no jump at the date line");
    }

    // --- Globe --------------------------------------------------------------------
    Mesh globe;
    globe.buildGlobe(lines);
    check(globe.vertices()[0].signed_width == 0.0f, "nothing is drawn without heights");
    int samples = 0;
    std::uint64_t tile_revision = 1;
    double ground = 100.0;
    Mesh::Terrain terrain;
    terrain.revision = 1;
    terrain.height = [&](double longitude, double, Mesh::Source *source)
    {
        ++samples;
        // Two tiles; beside them there is none.
        *source = longitude < 8.01 ? Mesh::Source{1, 1} : longitude < 8.05 ? Mesh::Source{2, tile_revision} : Mesh::Source{};
        return ground;
    };
    terrain.unchanged = [&](const Mesh::Source &source) { return source.tile == 1 || source.revision == tile_revision; };
    Mesh::Sight sight;
    sight.eye = GeoWgs84Ellipsoid::geodeticToEcefD(8.0, 50.0, 5000.0);
    const std::function<bool(bool)> always = [](bool) { return true; };
    int parts = 2;
    const std::function<bool(bool)> some = [&parts](bool) { return parts-- > 0; };
    check(globe.updateHeights(terrain, sight, some) == Mesh::Heights::Missing && samples == 128, "within the frame's time");
    std::vector<Mesh::Range> changes = globe.takeChanges();
    check(changes.size() == 1 && changes[0] == Mesh::Range(0, 129) && globe.takeChanges().empty(), "and the point after them");
    check(globe.updateHeights(terrain, sight, always) == Mesh::Heights::Current && samples == 203, "the rest later");
    const std::vector<Mesh::Vertex> raised = globe.vertices();
    const GeoWgs84Ellipsoid::EcefPositionD expected = GeoWgs84Ellipsoid::geodeticToEcefD(8.1, 50.1, 100.0);
    const GeoWgs84Ellipsoid::EcefPositionD origin = globe.globeOrigin();
    check(std::hypot(origin.x + raised[400].position[0] - expected.x, origin.y + raised[400].position[1] - expected.y,
                     origin.z + raised[400].position[2] - expected.z) < 0.01
              && raised[400].signed_width == 2.0f && raised[400].height == 100.0f, "on the terrain");

    globe.takeChanges();
    samples = 0;
    globe.updateHeights(terrain, sight, always);
    check(samples == 0, "nothing changed, nothing looked up");
    terrain.revision = 2;
    globe.updateHeights(terrain, sight, always);
    check(samples == 3 && globe.takeChanges().empty(), "only where no tile was, and nothing to upload");
    // Tile 2 is below points 100 to 199, that is in three parts of the line.
    terrain.revision = 3;
    tile_revision = 2;
    ground = 130.0;
    samples = 0;
    parts = 1;
    check(globe.updateHeights(terrain, sight, some) == Mesh::Heights::Outdated && samples == 64, "changed tiles, a part");
    parts = 1;
    globe.updateHeights(terrain, sight, some);
    parts = 9;
    check(globe.updateHeights(terrain, sight, some) == Mesh::Heights::Current && samples == 64 + 64 + 8 + 3,
          "each part once, although time ran out");
    check(globe.vertices()[0].height == 100.0f && globe.vertices()[399].height == 130.0f, "the other tile stays");
    terrain.vertical_exaggeration = 2.0;
    samples = 0;
    globe.updateHeights(terrain, sight, always);
    check(samples == 203, "another exaggeration changes all");

    // --- Out of sight ---------------------------------------------------------------
    Mesh hidden;
    hidden.buildGlobe(lines);
    samples = 0;
    sight.eye = GeoWgs84Ellipsoid::geodeticToEcefD(-120.0, -30.0, 5000.0);
    check(hidden.updateHeights(terrain, sight, always) == Mesh::Heights::Current && samples == 0, "beyond the horizon");
    // One edge of the screen between the two lines.
    sight.eye = GeoWgs84Ellipsoid::geodeticToEcefD(8.0, 50.0, 5000.0);
    sight.frustum.valid = true;
    const double meridian = 8.05 * MapBgfx2d::DegreesToRadians;
    sight.frustum.screen_sides[0] = {std::sin(meridian), -std::cos(meridian), 0.0, 0.0};
    check(hidden.updateHeights(terrain, sight, always) == Mesh::Heights::Current && samples == 200, "beside the screen");
    sight.frustum.screen_sides[0] = {-std::sin(meridian), std::cos(meridian), 0.0, 0.0};
    check(hidden.updateHeights(terrain, sight, always) == Mesh::Heights::Current && samples == 203, "until it moves there");

    // --- Long pieces follow the terrain -------------------------------------------------
    MapBgfxTerrainLines straight;
    straight.add({{8.0, 0.0, 2.0f, true}, {8.0009, 0.0, 4.0f, false}});
    Mesh finer;
    finer.buildGlobe(straight);
    check(finer.size() == 12, "a point every 10 m");
    terrain.height = [](double longitude, double, Mesh::Source *source)
    {
        *source = {1, 1};
        return longitude > 8.0002 && longitude < 8.0007 ? 50.0 : 0.0;
    };
    sight = Mesh::Sight();
    sight.eye = GeoWgs84Ellipsoid::geodeticToEcefD(8.0, 0.0, 5000.0);
    check(finer.updateHeights(terrain, sight, always) == Mesh::Heights::Current, "heights of the new points");
    const std::vector<Mesh::Vertex> bent = finer.vertices();
    check(bent[0].height == 0.0f && bent[10].height == 50.0f && bent[22].height == 0.0f, "over the hill between its ends");
    check(bent[0].signed_width == 2.0f && bent[22].signed_width == 4.0f && bent[10].signed_width > 2.5f
              && bent[10].signed_width < 3.5f, "width in between");
    MapBgfxTerrainLines wide;
    wide.add({{0.0, 10.0}, {100.0, 10.0}, {-170.0, 10.0}});
    Mesh coarse;
    coarse.buildGlobe(wide);
    check(coarse.size() > 3 && coarse.size() < 35000, "not too many");

    Mesh empty;
    empty.buildFlat(MapBgfxTerrainLines());
    empty.buildGlobe(MapBgfxTerrainLines());
    check(empty.vertices().empty() && empty.indices().empty()
              && empty.updateHeights(terrain, sight, always) == Mesh::Heights::Current, "no lines");
    std::cout << "terrain line mesh: ok\n";
    return EXIT_SUCCESS;
}
