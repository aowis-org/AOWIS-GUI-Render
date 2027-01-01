#ifndef MAP_BGFX_GLOBE_VEHICLE_LIGHTING_H
#define MAP_BGFX_GLOBE_VEHICLE_LIGHTING_H

#include <QMatrix4x4>
#include <QVector3D>
#include <QVector4D>

#include <bgfx/bgfx.h>

#include <array>

// Physically based lighting of vehicles and people (fs_globe_vehicle.sc):
// the program with its uniforms, and what is the same for all parts of one
// model. Without it MapBgfxGlobeVehicleGpu draws with the plain model shader.
class MapBgfxGlobeVehicleLighting final
{
public:
    static constexpr int MaxShadows = 3;
    using ProgramLoader = bgfx::ProgramHandle (*)(const char *, const char *);

    // One model's surroundings, in its own right/forward/up axes [m].
    struct Scene
    {
        QVector3D sun{0, 0, 1};
        QVector3D up{0, 0, 1};
        QVector3D eye{0, 0, 10};
        // Casters that may shade the model, itself included.
        int shadow_count = 0;
        std::array<QMatrix4x4, MaxShadows> shadow_matrices; // to atlas UV and depth
        std::array<std::array<float, 4>, MaxShadows> shadow_cells{}; // UV limits
        float shadow_texel_m = 0.0f; // of the coarsest map
        bgfx::TextureHandle shadow_depth = BGFX_INVALID_HANDLE;
    };
    struct Material
    {
        float metallic = 0.0f;
        float roughness = 1.0f;
        float coat = 0.0f;
        bool baked = false; // openness and dust in the texture coordinates
        QVector3D emission;
        QVector4D film; // as in MapGlobeVehicleMaterial
        // Relief (x, y), roughness and share of skin in the detail texture.
        bool detailed = false;
        float alpha_cutoff = 0.0f; // of cut-out leaves and fibres, 0 without
        bool fibres = false; // lit as strands along v of the texture
        float eye = 0.0f; // as in MapGlobeVehicleMaterial
        // Another colour instead of the texture's: linear light by the mean
        // luminance of the texture (mapGlobeRecolored()).
        bool recolored = false;
        QVector3D color;
    };

    MapBgfxGlobeVehicleLighting() = default;
    ~MapBgfxGlobeVehicleLighting();
    MapBgfxGlobeVehicleLighting(const MapBgfxGlobeVehicleLighting &) = delete;
    MapBgfxGlobeVehicleLighting &operator=(const MapBgfxGlobeVehicleLighting &) = delete;

    bool initialize(ProgramLoader load_program);
    void release();
    bool ready() const;
    bgfx::ProgramHandle programHandle() const { return this->program; }
    // Everything but the clip matrix and the colour texture, for one draw.
    void bind(const Scene &scene, const Material &material, const QMatrix4x4 &part,
              bgfx::TextureHandle detail = BGFX_INVALID_HANDLE) const;

private:
    bgfx::ProgramHandle program = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle part_matrix = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle part_normal = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle sun = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle up = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle eye = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle material = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle emission = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle film = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle color = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle shadow_matrix = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle shadow_cell = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle shadow_sampler = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle surface = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle detail_sampler = BGFX_INVALID_HANDLE;
    bgfx::TextureHandle no_shadow = BGFX_INVALID_HANDLE;
    bgfx::TextureHandle no_detail = BGFX_INVALID_HANDLE;
};

#endif // MAP_BGFX_GLOBE_VEHICLE_LIGHTING_H
