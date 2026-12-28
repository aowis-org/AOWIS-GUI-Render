#include "map/bgfx/map_bgfx_terrain_lines_gpu.h"

#include <algorithm>
#include <utility>
#include <vector>

namespace
{
constexpr std::uint64_t LineState = BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A | BGFX_STATE_MSAA
    | BGFX_STATE_BLEND_FUNC(BGFX_STATE_BLEND_ONE, BGFX_STATE_BLEND_INV_SRC_ALPHA);
static_assert(sizeof(MapBgfxTerrainLineMesh::Vertex) == 48, "Vertex layout of vs_terrain_line.sc");

template <typename Handle>
void releaseHandle(Handle *handle)
{
    if (bgfx::isValid(*handle))
        bgfx::destroy(*handle);
    *handle = BGFX_INVALID_HANDLE;
}

template <typename Element>
const bgfx::Memory *copied(const std::vector<Element> &elements)
{
    return bgfx::copy(elements.data(), std::uint32_t(elements.size() * sizeof(Element)));
}

std::array<float, 4> rgba(std::uint32_t argb)
{
    return {float((argb >> 16) & 0xffu) / 255.0f, float((argb >> 8) & 0xffu) / 255.0f,
            float(argb & 0xffu) / 255.0f, float((argb >> 24) & 0xffu) / 255.0f};
}
}

bool MapBgfxTerrainLinesGpu::initialize(ProgramLoader load_program)
{
    release();
    this->layout.begin()
        .add(bgfx::Attrib::Position, 3, bgfx::AttribType::Float)
        .add(bgfx::Attrib::TexCoord0, 3, bgfx::AttribType::Float)
        .add(bgfx::Attrib::TexCoord1, 3, bgfx::AttribType::Float)
        .add(bgfx::Attrib::TexCoord2, 3, bgfx::AttribType::Float)
        .end();
    this->program = load_program("vs_terrain_line", "fs_terrain_line");
    if (!bgfx::isValid(this->program))
        return false;
    this->view_projection_uniform = bgfx::createUniform("u_line_view_proj", bgfx::UniformType::Mat4);
    this->viewport_uniform = bgfx::createUniform("u_line_viewport", bgfx::UniformType::Vec4);
    this->style_uniform = bgfx::createUniform("u_line_style", bgfx::UniformType::Vec4);
    this->color_uniform = bgfx::createUniform("u_line_color", bgfx::UniformType::Vec4);
    this->eye_uniform = bgfx::createUniform("u_line_eye", bgfx::UniformType::Vec4);
    this->origin_uniform = bgfx::createUniform("u_line_origin", bgfx::UniformType::Vec4);
    if (!ready())
    {
        release();
        return false;
    }
    return true;
}

bool MapBgfxTerrainLinesGpu::ready() const
{
    return bgfx::isValid(this->program) && bgfx::isValid(this->view_projection_uniform)
        && bgfx::isValid(this->viewport_uniform) && bgfx::isValid(this->style_uniform)
        && bgfx::isValid(this->color_uniform) && bgfx::isValid(this->eye_uniform)
        && bgfx::isValid(this->origin_uniform);
}

void MapBgfxTerrainLinesGpu::release()
{
    discard(&this->flat);
    clearGlobe();
    releaseHandle(&this->origin_uniform);
    releaseHandle(&this->eye_uniform);
    releaseHandle(&this->color_uniform);
    releaseHandle(&this->style_uniform);
    releaseHandle(&this->viewport_uniform);
    releaseHandle(&this->view_projection_uniform);
    releaseHandle(&this->program);
}

void MapBgfxTerrainLinesGpu::discard(Drawing *drawing)
{
    releaseHandle(&drawing->vertices);
    releaseHandle(&drawing->indices);
    *drawing = Drawing();
}

void MapBgfxTerrainLinesGpu::clearGlobe()
{
    discard(&this->globe);
    discard(&this->next_globe);
}

bool MapBgfxTerrainLinesGpu::upload(Drawing *drawing)
{
    if (drawing->mesh.size() == 0)
        return false;
    const std::vector<std::uint32_t> indices = drawing->mesh.indices();
    drawing->vertices = bgfx::createDynamicVertexBuffer(copied(drawing->mesh.vertices()), this->layout);
    drawing->indices = bgfx::createDynamicIndexBuffer(copied(indices), BGFX_BUFFER_INDEX32);
    drawing->index_count = std::uint32_t(indices.size());
    // They contain everything so far.
    drawing->mesh.takeChanges();
    return bgfx::isValid(drawing->vertices) && bgfx::isValid(drawing->indices);
}

void MapBgfxTerrainLinesGpu::drawFlat(const Screen &screen, const Lines &lines,
                                      const MapBgfxTerrainLineStyle &style, const MapBgfx2d::Camera &camera)
{
    if (!ready())
        return;
    if (!lines)
    {
        discard(&this->flat);
        return;
    }
    if (this->flat.lines != lines)
    {
        discard(&this->flat);
        this->flat.lines = lines;
        this->flat.mesh.buildFlat(*lines);
        upload(&this->flat);
    }
    const MapBgfx2d::WorldPoint origin = this->flat.mesh.flatOrigin();
    const double across = 2.0 * camera.world_pixels / std::max(1.0, screen.width);
    const double along = -2.0 * camera.world_pixels / std::max(1.0, screen.height);
    std::array<float, 16> projection{};
    projection[0] = float(across);
    projection[5] = float(along);
    projection[12] = float((MapBgfx2d::wrapNearest(origin.x, camera.center.x) - camera.center.x) * across);
    projection[13] = float((origin.y - camera.center.y) * along);
    projection[15] = 1.0f;
    submit(screen, this->flat, style, projection, {}, {}, false);
}

bool MapBgfxTerrainLinesGpu::prepareGlobe(const Lines &lines, const MapBgfxTerrainLineMesh::Terrain &terrain,
                                          const MapBgfxTerrainLineMesh::Sight &sight,
                                          const std::function<bool(bool missing)> &time_left)
{
    if (!ready())
        return true;
    if (!lines || lines->points().empty())
    {
        clearGlobe();
        return true;
    }
    if (this->globe.lines != lines)
    {
        if (this->next_globe.lines != lines)
        {
            discard(&this->next_globe);
            this->next_globe.lines = lines;
            this->next_globe.mesh.buildGlobe(*lines);
        }
        if (this->next_globe.mesh.updateHeights(terrain, sight, time_left)
            == MapBgfxTerrainLineMesh::Heights::Missing)
            return false;
        discard(&this->globe);
        std::swap(this->globe, this->next_globe);
        upload(&this->globe);
        // The next frame finds out whether heights are outdated.
        return false;
    }
    discard(&this->next_globe);
    const MapBgfxTerrainLineMesh::Heights heights = this->globe.mesh.updateHeights(terrain, sight, time_left);
    for (const MapBgfxTerrainLineMesh::Range &range : this->globe.mesh.takeChanges())
        if (bgfx::isValid(this->globe.vertices))
            bgfx::update(this->globe.vertices, std::uint32_t(range.first * 2), copied(this->globe.mesh.vertices(range)));
    return heights == MapBgfxTerrainLineMesh::Heights::Current;
}

void MapBgfxTerrainLinesGpu::drawGlobe(const Screen &screen, const MapBgfxTerrainLineStyle &style,
                                       const std::array<float, 16> &view_projection,
                                       const GeoWgs84Ellipsoid::EcefPositionD &eye)
{
    const GeoWgs84Ellipsoid::EcefPositionD origin = globeOrigin();
    submit(screen, this->globe, style, view_projection,
           {float(eye.x - origin.x), float(eye.y - origin.y), float(eye.z - origin.z), 0.0f},
           {float(origin.x), float(origin.y), float(origin.z), 0.0f}, true);
}

void MapBgfxTerrainLinesGpu::submit(const Screen &screen, const Drawing &drawing,
                                    const MapBgfxTerrainLineStyle &style,
                                    const std::array<float, 16> &view_projection,
                                    const std::array<float, 4> &eye, const std::array<float, 4> &origin,
                                    bool on_globe)
{
    if (!ready() || !bgfx::isValid(drawing.vertices) || !bgfx::isValid(drawing.indices)
        || !(style.width_scale > 0.0))
        return;
    const std::array<float, 4> viewport = {
        float(std::max(1.0, screen.width)), float(std::max(1.0, screen.height)),
        float(1.0 / (screen.device_pixel_ratio > 0.0 ? screen.device_pixel_ratio : 1.0)), on_globe ? 1.0f : 0.0f};
    // All edges first, so that none crosses a line where lines meet.
    for (const bool edges : {true, false})
    {
        const std::array<float, 4> color = rgba(edges ? style.edge_color : style.color);
        if (!(color[3] > 0.0f) || (edges && !(style.edge_width > 0.0)))
            continue;
        const std::array<float, 4> widths = {float(style.width_scale), edges ? float(style.edge_width) : 0.0f,
                                             edges ? 1.0f : 0.0f, 0.0f};
        bgfx::setUniform(this->view_projection_uniform, view_projection.data());
        bgfx::setUniform(this->viewport_uniform, viewport.data());
        bgfx::setUniform(this->style_uniform, widths.data());
        bgfx::setUniform(this->color_uniform, color.data());
        bgfx::setUniform(this->eye_uniform, eye.data());
        bgfx::setUniform(this->origin_uniform, origin.data());
        bgfx::setVertexBuffer(0, drawing.vertices);
        bgfx::setIndexBuffer(drawing.indices, 0, drawing.index_count);
        bgfx::setState(LineState);
        bgfx::submit(screen.view, this->program);
    }
}
