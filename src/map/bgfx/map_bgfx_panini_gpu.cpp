#include "map/bgfx/map_bgfx_panini_gpu.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

namespace
{
// The middle is magnified by about 1.5: with fewer pixels it would be blurred.
constexpr double Oversampling = 1.5;
constexpr double MostPixels = 10.0e6;
constexpr int Columns = 128, Rows = 16;
constexpr std::uint64_t ColorFlags = BGFX_SAMPLER_U_CLAMP | BGFX_SAMPLER_V_CLAMP | BGFX_SAMPLER_MIN_ANISOTROPIC;

struct Vertex
{
    float x, y, u, v;
};

template <typename Handle>
void destroyHandle(Handle *handle)
{
    if (bgfx::isValid(*handle))
        bgfx::destroy(*handle);
    *handle = BGFX_INVALID_HANDLE;
}

std::uint64_t targetFlag(int samples)
{
    return samples >= 4 ? BGFX_TEXTURE_RT_MSAA_X4 : samples >= 2 ? BGFX_TEXTURE_RT_MSAA_X2 : BGFX_TEXTURE_RT;
}
}

bool MapBgfxPaniniGpu::initialize(ProgramLoader load_program)
{
    if (bgfx::isValid(this->background_uniform))
        return true;
    if (load_program == nullptr)
        return false;
    this->layout.begin()
        .add(bgfx::Attrib::Position, 2, bgfx::AttribType::Float)
        .add(bgfx::Attrib::TexCoord0, 2, bgfx::AttribType::Float)
        .end();
    this->program = load_program("vs_imagery_2d", "fs_imagery_2d");
    this->sampler = bgfx::createUniform("s_tile", bgfx::UniformType::Sampler);
    if (bgfx::isValid(this->program) && bgfx::isValid(this->sampler))
        this->background_uniform = bgfx::createUniform("u_imagery_background", bgfx::UniformType::Vec4);
    if (bgfx::isValid(this->background_uniform))
        return true;
    release();
    return false;
}

bool MapBgfxPaniniGpu::resize(int width, int height, int samples)
{
    if (width == this->target_width && height == this->target_height && samples == this->target_samples)
        return bgfx::isValid(this->target);
    releaseTarget();
    this->target_width = width;
    this->target_height = height;
    this->target_samples = samples;
    // Towards the edges many pixels become one: with smaller copies of the picture that
    // stays calm. Otherwise without, and without antialiasing.
    for (const bool mips : {true, false})
        for (const int count : {samples, 0})
        {
            const std::uint64_t flags = targetFlag(count);
            if (!bgfx::isTextureValid(0, false, 1, bgfx::TextureFormat::RGBA8, flags | ColorFlags))
                continue;
            this->color = bgfx::createTexture2D(std::uint16_t(width), std::uint16_t(height), mips, 1,
                                                bgfx::TextureFormat::RGBA8, flags | ColorFlags);
            for (const bgfx::TextureFormat::Enum format : {bgfx::TextureFormat::D32F, bgfx::TextureFormat::D24S8,
                                                           bgfx::TextureFormat::D24})
            {
                const std::uint64_t depth_flags = flags | BGFX_TEXTURE_RT_WRITE_ONLY;
                if (!bgfx::isValid(this->color) || !bgfx::isTextureValid(0, false, 1, format, depth_flags))
                    continue;
                this->depth = bgfx::createTexture2D(std::uint16_t(width), std::uint16_t(height), false, 1, format, depth_flags);
                if (!bgfx::isValid(this->depth))
                    continue;
                bgfx::Attachment parts[2];
                parts[0].init(this->color, bgfx::Access::Write, 0, 1, 0, mips ? BGFX_ATTACHMENT_AUTO_GEN_MIPS : BGFX_ATTACHMENT_NONE);
                parts[1].init(this->depth, bgfx::Access::Write, 0, 1, 0, BGFX_ATTACHMENT_NONE);
                if (bgfx::isFrameBufferValid(2, parts))
                    this->target = bgfx::createFrameBuffer(2, parts, false);
                if (bgfx::isValid(this->target))
                    return true;
                destroyHandle(&this->depth);
            }
            destroyHandle(&this->color);
        }
    return false; // not again every frame, only for another size
}

bool MapBgfxPaniniGpu::begin(bgfx::ViewId view, int screen_width, int screen_height, int samples,
                             std::uint32_t clear_rgba, ProgramLoader load_program)
{
    if (screen_width < 2 || screen_height < 2 || !initialize(load_program))
        return false;
    const bgfx::Caps *const caps = bgfx::getCaps();
    const double limit = caps != nullptr ? double(caps->limits.maxTextureSize) : 4096.0;
    const double pixels = double(screen_width) * double(screen_height);
    const double scale = std::min({std::clamp(std::sqrt(MostPixels / pixels), 1.0, Oversampling),
                                   limit / screen_width, limit / screen_height});
    if (!resize(std::max(2, int(std::lround(scale * screen_width))), std::max(2, int(std::lround(scale * screen_height))), samples))
        return false;
    bgfx::setViewFrameBuffer(view, this->target);
    bgfx::setViewRect(view, 0, 0, std::uint16_t(this->target_width), std::uint16_t(this->target_height));
    bgfx::setViewClear(view, BGFX_CLEAR_COLOR | BGFX_CLEAR_DEPTH, clear_rgba, 1.0f, std::uint8_t(0));
    bgfx::setViewMode(view, bgfx::ViewMode::Sequential);
    bgfx::setViewTransform(view, nullptr, nullptr);
    bgfx::touch(view);
    return true;
}

bool MapBgfxPaniniGpu::draw(bgfx::ViewId screen_view, const MapPaniniProjection &projection) const
{
    constexpr std::uint32_t Count = 6u * Columns * Rows;
    if (!bgfx::isValid(this->target) || bgfx::getAvailTransientVertexBuffer(Count, this->layout) < Count)
        return false;
    bgfx::TransientVertexBuffer buffer;
    bgfx::allocTransientVertexBuffer(&buffer, Count, this->layout);
    const bgfx::Caps *const caps = bgfx::getCaps();
    const double up = caps != nullptr && caps->originBottomLeft ? 0.5 : -0.5;
    Vertex *vertex = reinterpret_cast<Vertex *>(buffer.data);
    for (int row = 0; row < Rows; ++row)
        for (int column = 0; column < Columns; ++column)
            for (const std::pair<int, int> &corner : {std::pair<int, int>{0, 0}, {1, 0}, {1, 1}, {0, 0}, {1, 1}, {0, 1}})
            {
                const double x = 2.0 * (column + corner.first) / Columns - 1.0, y = 2.0 * (row + corner.second) / Rows - 1.0;
                const std::pair<double, double> from = projection.source(x, y);
                *vertex++ = {float(x), float(y), float(0.5 + 0.5 * from.first), float(0.5 + up * from.second)};
            }
    const float background[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    bgfx::setVertexBuffer(0, &buffer);
    bgfx::setTexture(0, this->sampler, this->color);
    bgfx::setUniform(this->background_uniform, background);
    bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A);
    bgfx::submit(screen_view, this->program);
    return true;
}

void MapBgfxPaniniGpu::releaseTarget()
{
    destroyHandle(&this->target);
    destroyHandle(&this->depth);
    destroyHandle(&this->color);
    this->target_width = this->target_height = 0;
    this->target_samples = -1;
}

void MapBgfxPaniniGpu::release()
{
    releaseTarget();
    destroyHandle(&this->background_uniform);
    destroyHandle(&this->sampler);
    destroyHandle(&this->program);
}
