#include "map/bgfx/map_bgfx_ambient_occlusion_gpu.h"

#include <algorithm>
#include <cstdint>

namespace
{
// About a wheel arch or the space under a car.
constexpr float RadiusM = 1.2f;
constexpr float Strength = 2.5f;
constexpr float FadeStartM = 35.0f;
constexpr std::uint64_t TargetFlags = BGFX_TEXTURE_RT | BGFX_SAMPLER_U_CLAMP | BGFX_SAMPLER_V_CLAMP
    | BGFX_SAMPLER_MIN_POINT | BGFX_SAMPLER_MAG_POINT | BGFX_SAMPLER_MIP_POINT;

template <typename Handle>
void destroyHandle(Handle *handle)
{
    if (bgfx::isValid(*handle))
        bgfx::destroy(*handle);
    *handle = BGFX_INVALID_HANDLE;
}
}

MapBgfxAmbientOcclusionGpu::~MapBgfxAmbientOcclusionGpu()
{
    release();
}

bool MapBgfxAmbientOcclusionGpu::initialize(ProgramLoader load_program)
{
    if (this->attempted)
        return bgfx::isValid(this->triangle);
    this->attempted = true;
    if (load_program == nullptr)
        return false;
    this->occlusion_program = load_program("vs_ambient_occlusion", "fs_ambient_occlusion");
    this->apply_program = load_program("vs_ambient_occlusion", "fs_ambient_occlusion_apply");
    this->projection_uniform = bgfx::createUniform("u_ao_projection", bgfx::UniformType::Vec4);
    this->size_uniform = bgfx::createUniform("u_ao_size", bgfx::UniformType::Vec4);
    this->look_uniform = bgfx::createUniform("u_ao_look", bgfx::UniformType::Vec4);
    this->scene_uniform = bgfx::createUniform("u_ao_scene", bgfx::UniformType::Vec4);
    this->depth_sampler = bgfx::createUniform("s_ao_depth", bgfx::UniformType::Sampler);
    this->light_sampler = bgfx::createUniform("s_ao_light", bgfx::UniformType::Sampler);
    const std::uint8_t white[4] = {255, 255, 255, 255};
    this->opaque_pixel = bgfx::createTexture2D(1, 1, false, 1, bgfx::TextureFormat::RGBA8, 0,
                                               bgfx::copy(white, sizeof(white)));
    if (bgfx::isValid(this->opaque_pixel) && bgfx::isValid(this->occlusion_program) && bgfx::isValid(this->apply_program)
        && bgfx::isValid(this->projection_uniform) && bgfx::isValid(this->size_uniform)
        && bgfx::isValid(this->look_uniform) && bgfx::isValid(this->scene_uniform)
        && bgfx::isValid(this->depth_sampler) && bgfx::isValid(this->light_sampler))
    {
        bgfx::VertexLayout layout;
        layout.begin().add(bgfx::Attrib::Position, 2, bgfx::AttribType::Float).end();
        const float corners[6] = {-1.0f, -1.0f, 3.0f, -1.0f, -1.0f, 3.0f};
        this->triangle = bgfx::createVertexBuffer(bgfx::copy(corners, sizeof(corners)), layout);
    }
    if (bgfx::isValid(this->triangle))
        return true;
    release();
    this->attempted = true;
    return false;
}

bool MapBgfxAmbientOcclusionGpu::resize(int width, int height)
{
    if (width == this->target_width && height == this->target_height)
        return bgfx::isValid(this->light_target);
    releaseTargets();
    this->target_width = width;
    this->target_height = height;
    // 16 bits are too few for steps of millimetres.
    for (const bgfx::TextureFormat::Enum format : {bgfx::TextureFormat::D32F, bgfx::TextureFormat::D24,
                                                   bgfx::TextureFormat::D24S8})
    {
        if (!bgfx::isTextureValid(0, false, 1, format, TargetFlags))
            continue;
        this->depth_texture = bgfx::createTexture2D(std::uint16_t(width), std::uint16_t(height), false, 1,
                                                    format, TargetFlags);
        if (bgfx::isValid(this->depth_texture))
            this->depth_target = bgfx::createFrameBuffer(1, &this->depth_texture, false);
        if (bgfx::isValid(this->depth_target))
            break;
        destroyHandle(&this->depth_texture);
    }
    if (bgfx::isValid(this->depth_target))
        this->light_texture = bgfx::createTexture2D(std::uint16_t((width + 1) / 2), std::uint16_t((height + 1) / 2),
                                                    false, 1, bgfx::TextureFormat::RGBA8, TargetFlags);
    if (bgfx::isValid(this->light_texture))
        this->light_target = bgfx::createFrameBuffer(1, &this->light_texture, false);
    if (bgfx::isValid(this->light_target))
        return true;
    releaseTargets();
    // Not again every frame, only for another size.
    this->target_width = width;
    this->target_height = height;
    return false;
}

void MapBgfxAmbientOcclusionGpu::releaseTargets()
{
    destroyHandle(&this->light_target);
    destroyHandle(&this->depth_target);
    destroyHandle(&this->light_texture);
    destroyHandle(&this->depth_texture);
    this->target_width = 0;
    this->target_height = 0;
}

void MapBgfxAmbientOcclusionGpu::release()
{
    releaseTargets();
    destroyHandle(&this->triangle);
    destroyHandle(&this->opaque_pixel);
    destroyHandle(&this->light_sampler);
    destroyHandle(&this->depth_sampler);
    destroyHandle(&this->scene_uniform);
    destroyHandle(&this->look_uniform);
    destroyHandle(&this->size_uniform);
    destroyHandle(&this->projection_uniform);
    destroyHandle(&this->apply_program);
    destroyHandle(&this->occlusion_program);
    this->attempted = false;
}

bool MapBgfxAmbientOcclusionGpu::begin(bgfx::ViewId depth_view, bgfx::ViewId occlusion_view,
                                       int width, int height, ProgramLoader load_program)
{
    const bgfx::Caps *const caps = bgfx::getCaps();
    const int limit = caps != nullptr ? int(caps->limits.maxTextureSize) : 4096;
    if (width < 2 || height < 2 || width > limit || height > limit
        || !initialize(load_program) || !resize(width, height))
        return false;
    bgfx::setViewFrameBuffer(depth_view, this->depth_target);
    bgfx::setViewRect(depth_view, 0, 0, std::uint16_t(width), std::uint16_t(height));
    bgfx::setViewClear(depth_view, BGFX_CLEAR_DEPTH, 0, 1.0f);
    bgfx::setViewMode(depth_view, bgfx::ViewMode::Sequential);
    bgfx::setViewTransform(depth_view, nullptr, nullptr);
    bgfx::touch(depth_view);
    bgfx::setViewFrameBuffer(occlusion_view, this->light_target);
    bgfx::setViewRect(occlusion_view, 0, 0, std::uint16_t((width + 1) / 2), std::uint16_t((height + 1) / 2));
    bgfx::setViewClear(occlusion_view, BGFX_CLEAR_NONE);
    bgfx::setViewMode(occlusion_view, bgfx::ViewMode::Sequential);
    bgfx::setViewTransform(occlusion_view, nullptr, nullptr);
    return true;
}

void MapBgfxAmbientOcclusionGpu::bind(const MapBgfxAmbientOcclusionCamera &camera) const
{
    const bgfx::Caps *const caps = bgfx::getCaps();
    const float projection[4] = {float(camera.tangent_x), float(camera.tangent_y),
                                 float(camera.near_m), float(camera.far_m)};
    const float size[4] = {float(this->target_width), float(this->target_height),
                           float((this->target_width + 1) / 2), float((this->target_height + 1) / 2)};
    const float look[4] = {RadiusM, Strength, std::min(FadeStartM, float(0.5 * camera.far_m)),
                           float(0.95 * camera.far_m)};
    const float scene[4] = {float(camera.scene_constant), float(camera.scene_slope),
                            caps != nullptr && caps->originBottomLeft ? 1.0f : -1.0f, 0.0f};
    bgfx::setUniform(this->projection_uniform, projection);
    bgfx::setUniform(this->size_uniform, size);
    bgfx::setUniform(this->look_uniform, look);
    bgfx::setUniform(this->scene_uniform, scene);
    bgfx::setTexture(0, this->depth_sampler, this->depth_texture);
    bgfx::setVertexBuffer(0, this->triangle);
}

void MapBgfxAmbientOcclusionGpu::occlude(bgfx::ViewId occlusion_view,
                                         const MapBgfxAmbientOcclusionCamera &camera) const
{
    bind(camera);
    bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A);
    bgfx::submit(occlusion_view, this->occlusion_program);
}

void MapBgfxAmbientOcclusionGpu::apply(bgfx::ViewId map_view, const MapBgfxAmbientOcclusionCamera &camera) const
{
    bind(camera);
    bgfx::setTexture(1, this->light_sampler, this->light_texture);
    bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_DEPTH_TEST_LEQUAL | BGFX_STATE_MSAA
                   | BGFX_STATE_BLEND_FUNC(BGFX_STATE_BLEND_ZERO, BGFX_STATE_BLEND_SRC_COLOR));
    bgfx::submit(map_view, this->apply_program);
}
