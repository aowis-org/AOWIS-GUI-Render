#ifndef MAP_BGFX_TERRAIN_LINES_GPU_H
#define MAP_BGFX_TERRAIN_LINES_GPU_H

#include "map/bgfx/map_bgfx_terrain_line_mesh.h"
#include "map/bgfx/map_bgfx_terrain_lines.h"

#include <bgfx/bgfx.h>

#include <array>
#include <cstdint>
#include <memory>

// Draws MapBgfxTerrainLines from buffers on the graphics card, two draw calls
// for all of them. On the globe new lines appear once their parts in sight
// have heights; until then the former ones stay.
class MapBgfxTerrainLinesGpu
{
public:
    using Lines = std::shared_ptr<const MapBgfxTerrainLines>;
    using ProgramLoader = bgfx::ProgramHandle (*)(const char *vertex, const char *fragment);

    MapBgfxTerrainLinesGpu() = default;
    MapBgfxTerrainLinesGpu(const MapBgfxTerrainLinesGpu &) = delete;
    MapBgfxTerrainLinesGpu &operator=(const MapBgfxTerrainLinesGpu &) = delete;

    bool initialize(ProgramLoader load_program);
    // Before the device is shut down. The lines are uploaded again after the
    // next initialize().
    void release();
    bool ready() const;

    struct Screen
    {
        bgfx::ViewId view = 0;
        // In logical pixels.
        double width = 1.0;
        double height = 1.0;
        double device_pixel_ratio = 1.0;
    };

    void drawFlat(const Screen &screen, const Lines &lines, const MapBgfxTerrainLineStyle &style,
                  const MapBgfx2d::Camera &camera);

    // Looks up heights within the frame's time and uploads what is different.
    // False: call it again in another frame, something is still to be done.
    bool prepareGlobe(const Lines &lines, const MapBgfxTerrainLineMesh::Terrain &terrain,
                      const MapBgfxTerrainLineMesh::Sight &sight,
                      const std::function<bool(bool missing)> &time_left);
    // What the matrix of drawGlobe() is relative to.
    GeoWgs84Ellipsoid::EcefPositionD globeOrigin() const { return this->globe.mesh.globeOrigin(); }
    // Hidden by whatever the view has drawn in front of them.
    // view_projection: column by column, with the device's depth range.
    void drawGlobe(const Screen &screen, const MapBgfxTerrainLineStyle &style,
                   const std::array<float, 16> &view_projection,
                   const GeoWgs84Ellipsoid::EcefPositionD &eye);
    // Forgets the lines of the globe, e.g. because none are shown.
    void clearGlobe();

private:
    struct Drawing
    {
        Lines lines;
        MapBgfxTerrainLineMesh mesh;
        bgfx::DynamicVertexBufferHandle vertices = BGFX_INVALID_HANDLE;
        bgfx::DynamicIndexBufferHandle indices = BGFX_INVALID_HANDLE;
        std::uint32_t index_count = 0;
    };

    bool upload(Drawing *drawing);
    static void discard(Drawing *drawing);
    void submit(const Screen &screen, const Drawing &drawing, const MapBgfxTerrainLineStyle &style,
                const std::array<float, 16> &view_projection, const float (&eye)[4],
                const float (&origin)[4], bool on_globe);

    bgfx::VertexLayout layout;
    bgfx::ProgramHandle program = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle view_projection_uniform = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle viewport_uniform = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle style_uniform = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle color_uniform = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle eye_uniform = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle origin_uniform = BGFX_INVALID_HANDLE;
    Drawing flat;
    Drawing globe;
    // Newer lines of the globe that do not have their heights yet.
    Drawing next_globe;
};

#endif // MAP_BGFX_TERRAIN_LINES_GPU_H
