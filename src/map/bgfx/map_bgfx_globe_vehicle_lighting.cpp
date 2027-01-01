#include "map/bgfx/map_bgfx_globe_vehicle_lighting.h"

#include <algorithm>
#include <array>
#include <cstdint>

namespace
{
constexpr std::uint64_t kShadowFlags = BGFX_SAMPLER_U_CLAMP | BGFX_SAMPLER_V_CLAMP
    | BGFX_SAMPLER_COMPARE_LEQUAL;

template <typename Handle>
void destroyHandle(Handle *handle)
{
    if (bgfx::isValid(*handle))
        bgfx::destroy(*handle);
    *handle = BGFX_INVALID_HANDLE;
}
}

MapBgfxGlobeVehicleLighting::~MapBgfxGlobeVehicleLighting()
{
    release();
}

bool MapBgfxGlobeVehicleLighting::initialize(ProgramLoader load_program)
{
    release();
    if (load_program == nullptr)
        return false;
    this->program = load_program("vs_globe_vehicle", "fs_globe_vehicle");
    if (!bgfx::isValid(this->program))
        return false;
    this->part_matrix = bgfx::createUniform("u_vehicle_part", bgfx::UniformType::Mat4);
    this->part_normal = bgfx::createUniform("u_vehicle_part_normal", bgfx::UniformType::Mat4);
    this->sun = bgfx::createUniform("u_vehicle_sun", bgfx::UniformType::Vec4);
    this->up = bgfx::createUniform("u_vehicle_up", bgfx::UniformType::Vec4);
    this->eye = bgfx::createUniform("u_vehicle_eye", bgfx::UniformType::Vec4);
    this->material = bgfx::createUniform("u_vehicle_material", bgfx::UniformType::Vec4);
    this->emission = bgfx::createUniform("u_vehicle_emission", bgfx::UniformType::Vec4);
    this->film = bgfx::createUniform("u_vehicle_film", bgfx::UniformType::Vec4);
    this->color = bgfx::createUniform("u_vehicle_color", bgfx::UniformType::Vec4);
    this->shadow_matrix = bgfx::createUniform("u_vehicle_shadow_matrix", bgfx::UniformType::Mat4, MaxShadows);
    this->shadow_cell = bgfx::createUniform("u_vehicle_shadow_cell", bgfx::UniformType::Vec4, MaxShadows);
    this->shadow_sampler = bgfx::createUniform("s_vehicle_shadow", bgfx::UniformType::Sampler);
    this->surface = bgfx::createUniform("u_vehicle_surface", bgfx::UniformType::Vec4);
    this->detail_sampler = bgfx::createUniform("s_vehicle_detail", bgfx::UniformType::Sampler);
    const std::array<std::uint8_t, 4> plain{128, 128, 255, 0};
    this->no_detail = bgfx::createTexture2D(1, 1, false, 1, bgfx::TextureFormat::RGBA8, 0,
                                            bgfx::copy(plain.data(), std::uint32_t(plain.size())));
    // A comparing sampler must never see an ordinary or missing texture.
    this->no_shadow = bgfx::createTexture2D(1, 1, false, 1, bgfx::TextureFormat::D16,
                                            BGFX_TEXTURE_RT | kShadowFlags);
    if (!ready())
    {
        release();
        return false;
    }
    return true;
}

bool MapBgfxGlobeVehicleLighting::ready() const
{
    return bgfx::isValid(this->program) && bgfx::isValid(this->part_matrix) && bgfx::isValid(this->part_normal)
        && bgfx::isValid(this->sun) && bgfx::isValid(this->up) && bgfx::isValid(this->eye)
        && bgfx::isValid(this->material) && bgfx::isValid(this->emission) && bgfx::isValid(this->film)
        && bgfx::isValid(this->color)
        && bgfx::isValid(this->shadow_matrix) && bgfx::isValid(this->shadow_cell)
        && bgfx::isValid(this->shadow_sampler) && bgfx::isValid(this->no_shadow)
        && bgfx::isValid(this->surface) && bgfx::isValid(this->detail_sampler) && bgfx::isValid(this->no_detail);
}

void MapBgfxGlobeVehicleLighting::release()
{
    destroyHandle(&this->no_detail);
    destroyHandle(&this->no_shadow);
    destroyHandle(&this->detail_sampler);
    destroyHandle(&this->surface);
    destroyHandle(&this->shadow_sampler);
    destroyHandle(&this->shadow_cell);
    destroyHandle(&this->shadow_matrix);
    destroyHandle(&this->emission);
    destroyHandle(&this->film);
    destroyHandle(&this->color);
    destroyHandle(&this->material);
    destroyHandle(&this->eye);
    destroyHandle(&this->up);
    destroyHandle(&this->sun);
    destroyHandle(&this->part_normal);
    destroyHandle(&this->part_matrix);
    destroyHandle(&this->program);
}

void MapBgfxGlobeVehicleLighting::bind(const Scene &scene, const Material &surface, const QMatrix4x4 &part,
                                       bgfx::TextureHandle detail) const
{
    const int shadows = bgfx::isValid(scene.shadow_depth) ? std::clamp(scene.shadow_count, 0, MaxShadows) : 0;
    const QMatrix4x4 normals = part.inverted().transposed();
    bgfx::setUniform(this->part_matrix, part.constData());
    bgfx::setUniform(this->part_normal, normals.constData());
    const float sun_value[4] = {scene.sun.x(), scene.sun.y(), scene.sun.z(), float(shadows)};
    const float up_value[4] = {scene.up.x(), scene.up.y(), scene.up.z(), scene.shadow_texel_m};
    const float eye_value[4] = {scene.eye.x(), scene.eye.y(), scene.eye.z(), 1.0f};
    const float material_value[4] = {surface.metallic, surface.roughness, surface.coat, surface.baked ? 1.0f : 0.0f};
    const float emission_value[4] = {surface.emission.x(), surface.emission.y(), surface.emission.z(), 0.0f};
    bgfx::setUniform(this->sun, sun_value);
    bgfx::setUniform(this->up, up_value);
    bgfx::setUniform(this->eye, eye_value);
    bgfx::setUniform(this->material, material_value);
    bgfx::setUniform(this->emission, emission_value);
    const float film_value[4] = {surface.film.x(), surface.film.y(), surface.film.z(), surface.film.w()};
    bgfx::setUniform(this->film, film_value);
    const float color_value[4] = {surface.color.x(), surface.color.y(), surface.color.z(), surface.recolored ? 1.0f : 0.0f};
    bgfx::setUniform(this->color, color_value);
    const bool detailed = surface.detailed && bgfx::isValid(detail);
    const float surface_value[4] = {detailed ? 1.0f : 0.0f, surface.alpha_cutoff, surface.fibres ? 1.0f : 0.0f, surface.eye};
    bgfx::setUniform(this->surface, surface_value);
    bgfx::setTexture(2, this->detail_sampler, detailed ? detail : this->no_detail);
    std::array<float, 16 * MaxShadows> matrices{};
    for (int i = 0; i < shadows; ++i)
        std::copy_n(scene.shadow_matrices[std::size_t(i)].constData(), 16, matrices.data() + 16 * i);
    bgfx::setUniform(this->shadow_matrix, matrices.data(), MaxShadows);
    bgfx::setUniform(this->shadow_cell, scene.shadow_cells.data(), MaxShadows);
    bgfx::setTexture(1, this->shadow_sampler, shadows > 0 ? scene.shadow_depth : this->no_shadow,
                     std::uint32_t(kShadowFlags));
}
