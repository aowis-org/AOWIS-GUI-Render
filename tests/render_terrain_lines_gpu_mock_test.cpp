#include "map/bgfx/map_bgfx_terrain_lines_gpu.h"

#include <iostream>
#include <string>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Terrain lines GPU mock failed at line " << __LINE__ \
              << ": " << #condition << '\n'; return 1; \
} } while (false)

namespace
{
bgfx::ProgramHandle loadProgram(const char *vertex, const char *fragment)
{
    if (std::string(vertex) != "vs_terrain_line" || std::string(fragment) != "fs_terrain_line")
        return BGFX_INVALID_HANDLE;
    return {bgfx::mock::next_handle++};
}

MapBgfxTerrainLinesGpu::Lines lines(double longitude, int points)
{
    std::vector<MapBgfxTerrainLines::Point> line;
    for (int i = 0; i < points; ++i)
        line.push_back({longitude + 0.0001 * i, 50.0});
    MapBgfxTerrainLines result;
    result.add(line);
    return std::make_shared<const MapBgfxTerrainLines>(result);
}
}

int main()
{
    using namespace bgfx::mock;
    reset();
    MapBgfxTerrainLinesGpu gpu;
    MapBgfxTerrainLinesGpu::Screen screen;
    screen.width = 800.0;
    screen.height = 600.0;
    MapBgfx2d::Camera camera;
    camera.center = MapBgfx2d::worldFromWgs84(8.0, 50.0);
    MapBgfxTerrainLineStyle style;
    style.edge_width = 1.4;
    style.edge_color = 0x90ffffff;
    const MapBgfxTerrainLinesGpu::Lines first = lines(8.0, 200);
    gpu.drawFlat(screen, first, style, camera);
    CHECK(submissions.empty());
    CHECK(gpu.initialize(&loadProgram));

    // --- 2D: uploaded once ---
    gpu.drawFlat(screen, first, style, camera);
    CHECK(submissions.size() == 2 && submissions[0].indexed);
    CHECK((submissions[0].state & (BGFX_STATE_WRITE_Z | BGFX_STATE_DEPTH_TEST_LEQUAL)) == 0);
    camera.world_pixels *= 3.0;
    style.width_scale = 5.0;
    gpu.drawFlat(screen, first, style, camera);
    CHECK(created_vertex_buffers == 1 && created_index_buffers == 1 && vertex_updates == 0);
    style.edge_width = 0.0;
    gpu.drawFlat(screen, first, style, camera);
    CHECK(submissions.size() == 5);
    gpu.drawFlat(screen, lines(9.0, 5), style, camera);
    CHECK(created_vertex_buffers == 2 && destroyed_vertex_buffers == 1);
    gpu.drawFlat(screen, nullptr, style, camera);
    CHECK(destroyed_vertex_buffers == 2 && submissions.size() == 6);

    // --- Globe ---
    reset();
    double ground = 10.0;
    MapBgfxTerrainLineMesh::Terrain terrain;
    terrain.revision = 1;
    terrain.height = [&ground](double, double, MapBgfxTerrainLineMesh::Source *source)
    {
        *source = {1, std::uint64_t(ground)};
        return ground;
    };
    terrain.unchanged = [&ground](const MapBgfxTerrainLineMesh::Source &source)
    { return source.revision == std::uint64_t(ground); };
    MapBgfxTerrainLineMesh::Sight sight;
    sight.eye = GeoWgs84Ellipsoid::geodeticToEcefD(8.0, 50.0, 3000.0);
    int parts = 1;
    const std::function<bool(bool)> some = [&parts](bool) { return parts-- > 0; };
    CHECK(!gpu.prepareGlobe(first, terrain, sight, some));
    gpu.drawGlobe(screen, style, {}, sight.eye);
    CHECK(submissions.empty() && created_vertex_buffers == 0);
    parts = 100;
    CHECK(!gpu.prepareGlobe(first, terrain, sight, some));
    CHECK(gpu.prepareGlobe(first, terrain, sight, some));
    gpu.drawGlobe(screen, style, {}, sight.eye);
    CHECK(submissions.size() == 1 && created_vertex_buffers == 1 && vertex_updates == 0);
    // Hidden by mountains and vehicles, but hides nothing itself.
    CHECK((submissions[0].state & BGFX_STATE_DEPTH_TEST_LEQUAL) != 0 && (submissions[0].state & BGFX_STATE_WRITE_Z) == 0);
    // Other terrain below: updated in place.
    ground = 20.0;
    terrain.revision = 2;
    parts = 1;
    CHECK(!gpu.prepareGlobe(first, terrain, sight, some));
    CHECK(vertex_updates == 1 && vertex_update_history[0].first_element == 0
          && vertex_update_history[0].bytes.size() == 65 * 2 * sizeof(MapBgfxTerrainLineMesh::Vertex));
    parts = 100;
    CHECK(gpu.prepareGlobe(first, terrain, sight, some) && created_vertex_buffers == 1);
    // New lines replace the former ones when they have heights.
    const MapBgfxTerrainLinesGpu::Lines second = lines(8.01, 100);
    parts = 1;
    CHECK(!gpu.prepareGlobe(second, terrain, sight, some));
    gpu.drawGlobe(screen, style, {}, sight.eye);
    CHECK(submissions.size() == 2 && submissions[1].vertex == submissions[0].vertex);
    parts = 100;
    gpu.prepareGlobe(second, terrain, sight, some);
    gpu.drawGlobe(screen, style, {}, sight.eye);
    CHECK(submissions.size() == 3 && submissions[2].vertex != submissions[0].vertex && destroyed_vertex_buffers == 1);
    CHECK(gpu.prepareGlobe(nullptr, terrain, sight, some));
    gpu.drawGlobe(screen, style, {}, sight.eye);
    CHECK(submissions.size() == 3 && destroyed_vertex_buffers == 2 && destroyed_index_buffers == 2);

    // --- A new device ---
    parts = 100;
    gpu.prepareGlobe(first, terrain, sight, some);
    gpu.release();
    gpu.release();
    CHECK(!gpu.ready() && destroyed_vertex_buffers == created_vertex_buffers && destroyed_programs == 1);
    CHECK(gpu.initialize(&loadProgram));
    gpu.prepareGlobe(first, terrain, sight, some);
    gpu.drawGlobe(screen, style, {}, sight.eye);
    CHECK(submissions.size() == 4);
    reset();
    fail_uniform_after = 3;
    MapBgfxTerrainLinesGpu broken;
    CHECK(!broken.initialize(&loadProgram) && !broken.ready() && destroyed_uniforms == 3 && destroyed_programs == 1);
    std::cout << "terrain lines gpu mock: ok\n";
    return 0;
}
