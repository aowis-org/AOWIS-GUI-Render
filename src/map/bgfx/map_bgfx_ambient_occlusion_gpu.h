#ifndef MAP_BGFX_AMBIENT_OCCLUSION_GPU_H
#define MAP_BGFX_AMBIENT_OCCLUSION_GPU_H

#include "map/bgfx/map_bgfx_ambient_occlusion_camera.h"

#include <bgfx/bgfx.h>

// Ambient occlusion around vehicles and people: soft darkening where surfaces
// meet or cover each other, which the sun's shadow does not give.
//
// The map draws straight into the window's multisampled back buffer, whose
// depth cannot be read. So the host first draws what is near once more, only
// its depth, into depthView(); occlude() derives the occlusion from it at half
// the resolution, and apply() multiplies it onto the map view after the models.
// Nothing of the map view itself changes, and without a readable depth texture
// there is simply no occlusion. Render thread only, release() before shutdown.
class MapBgfxAmbientOcclusionGpu final
{
public:
    using ProgramLoader = bgfx::ProgramHandle (*)(const char *, const char *);

    // Farther models are too small to show it; the ground and they fade out.
    static constexpr double ReachM = 70.0;

    MapBgfxAmbientOcclusionGpu() = default;
    ~MapBgfxAmbientOcclusionGpu();
    MapBgfxAmbientOcclusionGpu(const MapBgfxAmbientOcclusionGpu &) = delete;
    MapBgfxAmbientOcclusionGpu &operator=(const MapBgfxAmbientOcclusionGpu &) = delete;

    // Prepares both views for a frame of this size [pixels]. false: leave the
    // occlusion out. Tries a failed device or size only once.
    bool begin(bgfx::ViewId depth_view, bgfx::ViewId occlusion_view, int width, int height,
               ProgramLoader load_program);
    void occlude(bgfx::ViewId occlusion_view, const MapBgfxAmbientOcclusionCamera &camera) const;
    void apply(bgfx::ViewId map_view, const MapBgfxAmbientOcclusionCamera &camera) const;
    void release();
    // Texture for drawing models without their own (they need one).
    bgfx::TextureHandle opaquePixel() const { return this->opaque_pixel; }

private:
    bool initialize(ProgramLoader load_program);
    bool resize(int width, int height);
    void releaseTargets();
    void bind(const MapBgfxAmbientOcclusionCamera &camera) const;

    bgfx::ProgramHandle occlusion_program = BGFX_INVALID_HANDLE;
    bgfx::ProgramHandle apply_program = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle projection_uniform = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle size_uniform = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle look_uniform = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle scene_uniform = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle depth_sampler = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle light_sampler = BGFX_INVALID_HANDLE;
    bgfx::VertexBufferHandle triangle = BGFX_INVALID_HANDLE;
    bgfx::TextureHandle opaque_pixel = BGFX_INVALID_HANDLE;
    bgfx::TextureHandle depth_texture = BGFX_INVALID_HANDLE;
    bgfx::TextureHandle light_texture = BGFX_INVALID_HANDLE;
    bgfx::FrameBufferHandle depth_target = BGFX_INVALID_HANDLE;
    bgfx::FrameBufferHandle light_target = BGFX_INVALID_HANDLE;
    int target_width = 0;
    int target_height = 0;
    bool attempted = false;
};

#endif // MAP_BGFX_AMBIENT_OCCLUSION_GPU_H
