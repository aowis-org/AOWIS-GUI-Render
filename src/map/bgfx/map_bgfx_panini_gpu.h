#ifndef MAP_BGFX_PANINI_GPU_H
#define MAP_BGFX_PANINI_GPU_H

#include "map/render/map_panini_projection.h"

#include <bgfx/bgfx.h>

#include <cstdint>

// The picture of the scene in ordinary perspective, larger than the screen, and its
// way onto the screen (MapPaniniProjection). The bending is a fine grid drawn with the
// imagery program: no shader of its own. Calls on the bgfx thread, before shutdown.
class MapBgfxPaniniGpu final
{
public:
    using ProgramLoader = bgfx::ProgramHandle (*)(const char *, const char *);

    MapBgfxPaniniGpu() = default;
    MapBgfxPaniniGpu(const MapBgfxPaniniGpu &) = delete;
    MapBgfxPaniniGpu &operator=(const MapBgfxPaniniGpu &) = delete;

    // The target for the scene on a screen of that many pixels, set up for `view`.
    // False: not available here, the scene has to go to the screen directly.
    bool begin(bgfx::ViewId view, int screen_width, int screen_height, int samples, std::uint32_t clear_rgba,
               ProgramLoader load_program);
    int width() const { return this->target_width; }
    int height() const { return this->target_height; }
    // Onto the screen: opaque, without depth.
    bool draw(bgfx::ViewId screen_view, const MapPaniniProjection &projection) const;
    void releaseTarget();
    void release();

private:
    bool initialize(ProgramLoader load_program);
    bool resize(int width, int height, int samples);

    bgfx::VertexLayout layout;
    bgfx::ProgramHandle program = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle sampler = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle background_uniform = BGFX_INVALID_HANDLE;
    bgfx::TextureHandle color = BGFX_INVALID_HANDLE;
    bgfx::TextureHandle depth = BGFX_INVALID_HANDLE;
    bgfx::FrameBufferHandle target = BGFX_INVALID_HANDLE;
    int target_width = 0;
    int target_height = 0;
    int target_samples = -1;
};

#endif // MAP_BGFX_PANINI_GPU_H
