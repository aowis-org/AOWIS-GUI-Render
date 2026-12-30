#include "map/bgfx/map_bgfx_hud_gpu.h"

#include "map/bgfx/map_bgfx_backend.h"

#include <QDebug>
#include <QImage>
#include <QRect>

#include <algorithm>
#include <cstring>

namespace
{
// Premultiplied "over"; the HUD needs no depth and no MSAA resolve tricks.
constexpr uint64_t kHudState = BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A
    | BGFX_STATE_BLEND_FUNC(BGFX_STATE_BLEND_ONE, BGFX_STATE_BLEND_INV_SRC_ALPHA)
    | BGFX_STATE_MSAA;
// Text runs and images are rasterized at the device pixel ratio and placed
// on the physical pixel grid: sample texels exactly, never blur them.
constexpr uint64_t kAtlasSamplerFlags = BGFX_SAMPLER_U_CLAMP | BGFX_SAMPLER_V_CLAMP
    | BGFX_SAMPLER_MIN_POINT | BGFX_SAMPLER_MAG_POINT | BGFX_SAMPLER_MIP_POINT;

template <typename Handle>
void destroyHandle(Handle *handle)
{
    if (bgfx::isValid(*handle))
    {
        bgfx::destroy(*handle);
        *handle = BGFX_INVALID_HANDLE;
    }
}
}

bool MapBgfxHudGpu::initialize()
{
    this->layout.begin()
        .add(bgfx::Attrib::Position, 2, bgfx::AttribType::Float)
        .add(bgfx::Attrib::TexCoord0, 2, bgfx::AttribType::Float)
        .add(bgfx::Attrib::Color0, 4, bgfx::AttribType::Uint8, true)
        .end();
    this->depth_layout.begin().add(bgfx::Attrib::TexCoord1, 2, bgfx::AttribType::Float).end();
    this->program = MapBgfxBackend::loadProgram("vs_hud", "fs_hud");
    this->ground_program = MapBgfxBackend::loadProgram("vs_hud_ground", "fs_hud");
    this->viewport_uniform = bgfx::createUniform("u_hud_viewport", bgfx::UniformType::Vec4);
    this->atlas_sampler = bgfx::createUniform("s_hud_atlas", bgfx::UniformType::Sampler);
    this->atlas_generation = 0;
    if (!ready())
    {
        qWarning() << "bgfx HUD: program" << bgfx::isValid(this->program)
                   << "uniforms" << bgfx::isValid(this->viewport_uniform)
                   << bgfx::isValid(this->atlas_sampler);
        return false;
    }
    return true;
}

bool MapBgfxHudGpu::ready() const
{
    return bgfx::isValid(this->program) && bgfx::isValid(this->ground_program)
        && bgfx::isValid(this->viewport_uniform) && bgfx::isValid(this->atlas_sampler);
}

void MapBgfxHudGpu::release()
{
    destroyHandle(&this->atlas_texture);
    destroyHandle(&this->atlas_sampler);
    destroyHandle(&this->viewport_uniform);
    destroyHandle(&this->ground_program);
    destroyHandle(&this->program);
    this->atlas_width = 0;
    this->atlas_height = 0;
}

void MapBgfxHudGpu::uploadAtlas(MapBgfxHudTextCache *cache)
{
    const QImage &atlas = cache->atlas();
    if (atlas.isNull())
        return;
    if (!bgfx::isValid(this->atlas_texture) || this->atlas_width != atlas.width()
        || this->atlas_height != atlas.height())
    {
        destroyHandle(&this->atlas_texture);
        this->atlas_texture = bgfx::createTexture2D(
            uint16_t(atlas.width()), uint16_t(atlas.height()), false, 1,
            bgfx::TextureFormat::RGBA8, kAtlasSamplerFlags, nullptr);
        this->atlas_width = atlas.width();
        this->atlas_height = atlas.height();
        // A fresh texture has undefined content: upload everything.
        const QRect full = atlas.rect();
        const uint32_t row_bytes = uint32_t(full.width()) * 4u;
        const bgfx::Memory *memory = bgfx::alloc(row_bytes * uint32_t(full.height()));
        for (int row = 0; row < full.height(); ++row)
            std::memcpy(memory->data + row_bytes * uint32_t(row), atlas.constScanLine(row), row_bytes);
        bgfx::updateTexture2D(this->atlas_texture, 0, 0, 0, 0, uint16_t(full.width()),
                              uint16_t(full.height()), memory);
        cache->markUploaded();
        return;
    }
    if (!cache->dirty())
        return;
    // Only the rows/columns that changed (new text runs).
    const QRect region = cache->dirtyRect().intersected(atlas.rect());
    if (region.isEmpty())
    {
        cache->markUploaded();
        return;
    }
    const uint32_t row_bytes = uint32_t(region.width()) * 4u;
    const bgfx::Memory *memory = bgfx::alloc(row_bytes * uint32_t(region.height()));
    for (int row = 0; row < region.height(); ++row)
    {
        const uchar *source = atlas.constScanLine(region.y() + row) + region.x() * 4;
        std::memcpy(memory->data + row_bytes * uint32_t(row), source, row_bytes);
    }
    bgfx::updateTexture2D(this->atlas_texture, 0, 0, uint16_t(region.x()), uint16_t(region.y()),
                          uint16_t(region.width()), uint16_t(region.height()), memory);
    cache->markUploaded();
}

bool MapBgfxHudGpu::copyToTransient(const MapBgfxHudCanvas &canvas, const QPointF &offset,
                                    bgfx::TransientVertexBuffer *vertices, bgfx::TransientIndexBuffer *indices)
{
    if (!ready() || !bgfx::isValid(this->atlas_texture) || canvas.indices().isEmpty()
        || canvas.overflowed())
        return false;
    const uint32_t vertex_count = uint32_t(canvas.vertices().size());
    const uint32_t index_count = uint32_t(canvas.indices().size());
    // 32-bit indices (MapBgfxHudCanvas): the editor overlay exceeds 65535
    // vertices on large networks. Skip the frame's draw (with one warning)
    // rather than drawing a truncated list when the transient budget is out.
    if (bgfx::getAvailTransientVertexBuffer(vertex_count, this->layout) < vertex_count
        || bgfx::getAvailTransientIndexBuffer(index_count, true) < index_count
        || !bgfx::allocTransientBuffers(vertices, this->layout, vertex_count,
                                        indices, index_count, true))
    {
        if (!this->budget_warning_shown)
        {
            qWarning() << "bgfx HUD/overlay draw list exceeds the transient buffers:"
                       << vertex_count << "vertices" << index_count << "indices";
            this->budget_warning_shown = true;
        }
        return false;
    }
    if (offset.isNull())
    {
        std::memcpy(vertices->data, canvas.vertices().constData(),
                    vertex_count * sizeof(MapBgfxHudVertex));
    }
    else
    {
        // Translated copy: same cost class as the memcpy, instead of
        // rebuilding the list for a panned camera.
        const float offset_x = float(offset.x());
        const float offset_y = float(offset.y());
        const MapBgfxHudVertex *source = canvas.vertices().constData();
        MapBgfxHudVertex *target = reinterpret_cast<MapBgfxHudVertex *>(vertices->data);
        for (uint32_t index = 0; index < vertex_count; ++index)
        {
            target[index] = source[index];
            target[index].x += offset_x;
            target[index].y += offset_y;
        }
    }
    std::memcpy(indices->data, canvas.indices().constData(), index_count * sizeof(quint32));
    return true;
}

bool MapBgfxHudGpu::groundDepths(const MapBgfxHudCanvas &canvas, const GroundDepth &ground_depth,
                                 bgfx::TransientVertexBuffer *depths)
{
    const uint32_t count = uint32_t(canvas.vertices().size());
    if (bgfx::getAvailTransientVertexBuffer(count, this->depth_layout) < count)
        return false;
    bgfx::allocTransientVertexBuffer(depths, count, this->depth_layout);
    float *target = reinterpret_cast<float *>(depths->data);
    std::fill_n(target, std::size_t(count) * 2, 0.0f);
    for (const MapBgfxHudCanvas::GroundMark &mark : canvas.groundMarks())
        for (qsizetype i = mark.first_vertex; i < mark.end_vertex; ++i)
        {
            const MapBgfxHudVertex &vertex = canvas.vertices().at(i);
            target[2 * i] = ground_depth(mark, double(vertex.x), double(vertex.y));
        }
    return true;
}

void MapBgfxHudGpu::draw(bgfx::ViewId view, const MapBgfxHudCanvas &canvas,
                         const QSizeF &logical_viewport, const QPointF &offset,
                         const std::function<void()> &draw_terrain_lines, const GroundDepth &ground_depth)
{
    bgfx::TransientVertexBuffer vertices;
    bgfx::TransientIndexBuffer indices;
    const bool drawable = copyToTransient(canvas, offset, &vertices, &indices);
    const float viewport[4] = {float(logical_viewport.width()), float(logical_viewport.height()),
                               0.0f, 0.0f};
    bgfx::TransientVertexBuffer depths;
    const bool grounded = drawable && ground_depth && !canvas.groundMarks().isEmpty()
        && groundDepths(canvas, ground_depth, &depths);
    const std::function<void(qsizetype, qsizetype, bool)> submit_part = [&](qsizetype from, qsizetype to, bool on_ground)
    {
        if (!drawable || from >= to)
            return;
        bgfx::setUniform(this->viewport_uniform, viewport);
        bgfx::setVertexBuffer(0, &vertices);
        if (on_ground)
            bgfx::setVertexBuffer(1, &depths);
        bgfx::setIndexBuffer(&indices, uint32_t(from), uint32_t(to - from));
        bgfx::setTexture(0, this->atlas_sampler, this->atlas_texture, uint32_t(kAtlasSamplerFlags));
        bgfx::setState(on_ground ? kHudState | BGFX_STATE_DEPTH_TEST_LEQUAL : kHudState);
        bgfx::submit(view, on_ground ? this->ground_program : this->program);
    };
    // Marks that follow each other are one draw call.
    const std::function<void(qsizetype, qsizetype)> submit = [&](qsizetype from, qsizetype to)
    {
        qsizetype ground_from = from, ground_to = from;
        if (grounded)
            for (const MapBgfxHudCanvas::GroundMark &mark : canvas.groundMarks())
            {
                if (mark.first_index < from || mark.end_index > to || mark.first_index == mark.end_index)
                    continue;
                if (mark.first_index != ground_to)
                {
                    submit_part(ground_from, ground_to, true);
                    submit_part(ground_to, mark.first_index, false);
                    ground_from = mark.first_index;
                }
                ground_to = mark.end_index;
            }
        submit_part(ground_from, ground_to, true);
        submit_part(ground_to, to, false);
    };
    const qsizetype below = draw_terrain_lines ? canvas.terrainLines().below : 0;
    submit(0, below);
    if (draw_terrain_lines)
        draw_terrain_lines();
    submit(below, canvas.indices().size());
}
