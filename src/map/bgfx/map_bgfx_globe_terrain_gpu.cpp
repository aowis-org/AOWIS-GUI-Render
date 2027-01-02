#include "map/bgfx/map_bgfx_globe_terrain_gpu.h"

namespace
{
constexpr std::uint64_t kTileSamplerFlags = BGFX_SAMPLER_U_CLAMP | BGFX_SAMPLER_V_CLAMP;
constexpr std::uint64_t kSurfaceState = BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A
    | BGFX_STATE_WRITE_Z | BGFX_STATE_DEPTH_TEST_LEQUAL | BGFX_STATE_MSAA;
constexpr std::uint64_t kWireframeState = BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A
    | BGFX_STATE_DEPTH_TEST_LEQUAL | BGFX_STATE_PT_LINES | BGFX_STATE_MSAA;
constexpr float kWholeTexture[4] = {0.0f, 0.0f, 1.0f, 1.0f};

template <typename Handle>
void destroyHandle(Handle *handle)
{
    if (bgfx::isValid(*handle))
    {
        bgfx::destroy(*handle);
        *handle = BGFX_INVALID_HANDLE;
    }
}

bgfx::TextureHandle solidTexture(const std::array<std::uint8_t, 4> &rgba)
{
    return bgfx::createTexture2D(1, 1, false, 1, bgfx::TextureFormat::RGBA8,
                                 kTileSamplerFlags, bgfx::copy(rgba.data(), 4));
}
}

bool MapBgfxGlobeTerrainGpu::initialize(ProgramLoader load_program,
                                       const std::array<std::uint8_t, 4> &missing_rgba,
                                       const std::array<std::uint8_t, 4> &cap_rgba)
{
    this->release();
    if (load_program == nullptr)
        return false;
    this->surface_program = load_program("vs_globe_surface", "fs_globe_surface");
    this->wireframe_program = load_program("vs_globe_wireframe", "fs_globe_wireframe");
    this->view_projection_uniform = bgfx::createUniform("u_globe_view_proj", bgfx::UniformType::Mat4);
    this->tile_uniform = bgfx::createUniform("u_globe_tile", bgfx::UniformType::Vec4);
    this->background_uniform = bgfx::createUniform("u_globe_background", bgfx::UniformType::Vec4);
    this->origin_uniform = bgfx::createUniform("u_globe_origin", bgfx::UniformType::Vec4);
    this->light_uniform = bgfx::createUniform("u_globe_light", bgfx::UniformType::Vec4);
    this->shading_uniform = bgfx::createUniform("u_globe_shading", bgfx::UniformType::Vec4);
    this->tile_sampler = bgfx::createUniform("s_globe_tile", bgfx::UniformType::Sampler);
    this->missing_texture = solidTexture(missing_rgba);
    this->cap_texture = solidTexture(cap_rgba);
    bgfx::VertexLayout layout;
    layout.begin()
        .add(bgfx::Attrib::Position, 3, bgfx::AttribType::Float)
        .add(bgfx::Attrib::TexCoord0, 2, bgfx::AttribType::Float)
        .add(bgfx::Attrib::Normal, 3, bgfx::AttribType::Float)
        .end();
    constexpr std::array<float, 24> whole_view_triangle{-1, -1, 1, 0, 0, 0, 0, 1, 3, -1, 1, 0, 0, 0, 0, 1,
                                                        -1, 3, 1, 0, 0, 0, 0, 1};
    this->whole_view = bgfx::createVertexBuffer(
        bgfx::copy(whole_view_triangle.data(), std::uint32_t(sizeof(whole_view_triangle))), layout);
    if (!this->ready())
    {
        this->release();
        return false;
    }
    // Optional material: base terrain remains available even if these
    // extra shader resources cannot be created on this device.
    this->shadow_program = load_program("vs_globe_surface_shadow", "fs_globe_surface_shadow");
    if (bgfx::isValid(this->shadow_program))
    {
        this->shadow_anchor = bgfx::createUniform("u_globe_shadow_anchor", bgfx::UniformType::Vec4);
        this->shadow_casters = bgfx::createUniform("u_globe_shadow_casters",
            bgfx::UniformType::Vec4, MapGlobeVehicleShadowSampling::VectorCount);
        this->shadow_sampler = bgfx::createUniform("s_globe_shadow_atlas", bgfx::UniformType::Sampler);
        this->shadow_heat_sampler = bgfx::createUniform("s_globe_shadow_heatmap", bgfx::UniformType::Sampler);
        this->shadow_heat_rect = bgfx::createUniform("u_globe_shadow_heat_rect", bgfx::UniformType::Vec4);
        this->shadow_heat_style = bgfx::createUniform("u_globe_shadow_heat_style", bgfx::UniformType::Vec4);
        if (!shadowReady())
            releaseShadow();
    }
    return true;
}

bool MapBgfxGlobeTerrainGpu::ready() const
{
    return bgfx::isValid(this->surface_program) && bgfx::isValid(this->wireframe_program)
        && bgfx::isValid(this->view_projection_uniform) && bgfx::isValid(this->tile_uniform)
        && bgfx::isValid(this->background_uniform) && bgfx::isValid(this->origin_uniform)
        && bgfx::isValid(this->light_uniform) && bgfx::isValid(this->shading_uniform)
        && bgfx::isValid(this->tile_sampler) && bgfx::isValid(this->missing_texture)
        && bgfx::isValid(this->cap_texture) && bgfx::isValid(this->whole_view);
}

bool MapBgfxGlobeTerrainGpu::shadowReady() const
{
    return bgfx::isValid(this->shadow_program) && bgfx::isValid(this->shadow_anchor)
        && bgfx::isValid(this->shadow_casters) && bgfx::isValid(this->shadow_sampler)
        && bgfx::isValid(this->shadow_heat_sampler) && bgfx::isValid(this->shadow_heat_rect)
        && bgfx::isValid(this->shadow_heat_style);
}

void MapBgfxGlobeTerrainGpu::releaseShadow()
{
    destroyHandle(&this->shadow_heat_style);
    destroyHandle(&this->shadow_heat_rect);
    destroyHandle(&this->shadow_heat_sampler);
    destroyHandle(&this->shadow_sampler);
    destroyHandle(&this->shadow_casters);
    destroyHandle(&this->shadow_anchor);
    destroyHandle(&this->shadow_program);
}

void MapBgfxGlobeTerrainGpu::release()
{
    releaseShadow();
    destroyHandle(&this->whole_view);
    destroyHandle(&this->missing_texture);
    destroyHandle(&this->cap_texture);
    destroyHandle(&this->tile_sampler);
    destroyHandle(&this->shading_uniform);
    destroyHandle(&this->light_uniform);
    destroyHandle(&this->origin_uniform);
    destroyHandle(&this->background_uniform);
    destroyHandle(&this->tile_uniform);
    destroyHandle(&this->view_projection_uniform);
    destroyHandle(&this->wireframe_program);
    destroyHandle(&this->surface_program);
}

void MapBgfxGlobeTerrainGpu::bindSurface(const Frame &frame, const float *tile_rect) const
{
    bgfx::setUniform(this->view_projection_uniform, frame.view_projection.data());
    bgfx::setUniform(this->tile_uniform, tile_rect);
    bgfx::setUniform(this->background_uniform, frame.background.data());
    bgfx::setUniform(this->origin_uniform, frame.origin.data());
    bgfx::setUniform(this->light_uniform, frame.light.data());
    bgfx::setUniform(this->shading_uniform, frame.shading.data());
}

bool MapBgfxGlobeTerrainGpu::drawCap(bgfx::ViewId view,
                                     bgfx::DynamicVertexBufferHandle vertices,
                                     bgfx::DynamicIndexBufferHandle indices,
                                     std::uint32_t first_index, std::uint32_t index_count,
                                     const Frame &frame) const
{
    if (!this->ready() || !bgfx::isValid(vertices) || !bgfx::isValid(indices) || index_count == 0)
        return false;
    bgfx::setVertexBuffer(0, vertices);
    bgfx::setIndexBuffer(indices, first_index, index_count);
    bgfx::setTexture(0, this->tile_sampler, this->cap_texture, std::uint32_t(kTileSamplerFlags));
    bindSurface(frame, kWholeTexture);
    bgfx::setState(kSurfaceState);
    bgfx::submit(view, this->surface_program);
    return true;
}

bool MapBgfxGlobeTerrainGpu::drawTile(bgfx::ViewId view,
                                      bgfx::DynamicVertexBufferHandle vertices,
                                      std::uint32_t first_vertex, std::uint32_t vertex_count,
                                      bgfx::IndexBufferHandle indices,
                                      bgfx::TextureHandle imagery, const float *tile_rect,
                                      const Frame &frame, const Heatmap *heatmap, const Shadow *shadow) const
{
    if (!this->ready() || !bgfx::isValid(vertices) || !bgfx::isValid(indices)
        || !bgfx::isValid(imagery) || tile_rect == nullptr || vertex_count == 0)
        return false;
    if (heatmap != nullptr
        && (!bgfx::isValid(heatmap->program) || !bgfx::isValid(heatmap->sampler)
            || !bgfx::isValid(heatmap->tile_uniform) || !bgfx::isValid(heatmap->style_uniform)
            || !bgfx::isValid(heatmap->texture) || heatmap->tile_rect == nullptr
            || heatmap->style == nullptr))
        return false;
    bgfx::setVertexBuffer(0, vertices, first_vertex, vertex_count);
    bgfx::setIndexBuffer(indices);
    bgfx::setTexture(0, this->tile_sampler, imagery, std::uint32_t(kTileSamplerFlags));
    bindSurface(frame, tile_rect);
    bgfx::setState(kSurfaceState);
    const std::uint32_t heatmap_sampler_flags = std::uint32_t(kTileSamplerFlags |
        ((heatmap && heatmap->point_sampling) ? BGFX_SAMPLER_MIN_POINT | BGFX_SAMPLER_MAG_POINT : 0));
    if (shadow != nullptr && shadowReady() && bgfx::isValid(shadow->atlas)
        && shadow->sampling.count() > 0 && shadow->sampling.count() <= MapGlobeVehicleShadowAtlas::Slots)
    {
        // One indexed terrain draw, normal depth test AND depth write.
        // Heatmap still composites after terrain shading and shadowing.
        constexpr float noHeatmap[4] = {0,0,0,0};
        bgfx::setUniform(this->shadow_anchor, shadow->sampling.anchor_count.data());
        bgfx::setUniform(this->shadow_casters, shadow->sampling.casters.data(),
                         MapGlobeVehicleShadowSampling::VectorCount);
        bgfx::setTexture(2, this->shadow_sampler, shadow->atlas, std::uint32_t(kTileSamplerFlags));
        bgfx::setTexture(1, this->shadow_heat_sampler,
                         heatmap != nullptr ? heatmap->texture : this->missing_texture,
                         heatmap_sampler_flags);
        bgfx::setUniform(this->shadow_heat_rect, heatmap != nullptr ? heatmap->tile_rect : kWholeTexture);
        bgfx::setUniform(this->shadow_heat_style, heatmap != nullptr ? heatmap->style : noHeatmap);
        bgfx::submit(view, this->shadow_program);
    }
    else if (heatmap != nullptr)
    {
        bgfx::setTexture(1, heatmap->sampler, heatmap->texture, heatmap_sampler_flags);
        bgfx::setUniform(heatmap->tile_uniform, heatmap->tile_rect);
        bgfx::setUniform(heatmap->style_uniform, heatmap->style);
        bgfx::submit(view, heatmap->program);
    }
    else
    {
        bgfx::submit(view, this->surface_program);
    }
    return true;
}

bool MapBgfxGlobeTerrainGpu::drawTileDepth(bgfx::ViewId view,
                                           bgfx::DynamicVertexBufferHandle vertices,
                                           std::uint32_t first_vertex, std::uint32_t vertex_count,
                                           bgfx::IndexBufferHandle indices, const Frame &frame) const
{
    if (!this->ready() || !bgfx::isValid(vertices) || !bgfx::isValid(indices) || vertex_count == 0)
        return false;
    bgfx::setVertexBuffer(0, vertices, first_vertex, vertex_count);
    bgfx::setIndexBuffer(indices);
    bgfx::setTexture(0, this->tile_sampler, this->missing_texture, std::uint32_t(kTileSamplerFlags));
    bindSurface(frame, kWholeTexture);
    bgfx::setState(BGFX_STATE_WRITE_Z | BGFX_STATE_DEPTH_TEST_LEQUAL | BGFX_STATE_MSAA);
    bgfx::submit(view, this->surface_program);
    return true;
}

bool MapBgfxGlobeTerrainGpu::resetDepth(bgfx::ViewId view) const
{
    if (!ready())
        return false;
    Frame frame;
    frame.view_projection = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    bgfx::setVertexBuffer(0, this->whole_view);
    bgfx::setTexture(0, this->tile_sampler, this->missing_texture, std::uint32_t(kTileSamplerFlags));
    bindSurface(frame, kWholeTexture);
    bgfx::setState(BGFX_STATE_WRITE_Z | BGFX_STATE_DEPTH_TEST_ALWAYS | BGFX_STATE_MSAA);
    bgfx::submit(view, this->surface_program);
    return true;
}

bool MapBgfxGlobeTerrainGpu::drawWireframe(bgfx::ViewId view,
                                           bgfx::DynamicVertexBufferHandle vertices,
                                           std::uint32_t vertex_count, const Frame &frame) const
{
    if (!this->ready() || !bgfx::isValid(vertices) || vertex_count == 0)
        return false;
    bgfx::setVertexBuffer(0, vertices, 0, vertex_count);
    bgfx::setUniform(this->view_projection_uniform, frame.view_projection.data());
    bgfx::setState(kWireframeState);
    bgfx::submit(view, this->wireframe_program);
    return true;
}
