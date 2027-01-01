#ifndef MAP_BGFX_FIGURE_POSING_H
#define MAP_BGFX_FIGURE_POSING_H

#include <bgfx/bgfx.h>

#include <cstdint>

// Lets the graphics card move the vertices of figures (figure_pose.sh): they stay there as
// they are at rest, once for all who look alike, and each figure only sends its
// matrices. Without it MapBgfxGlobeVehicleGpu moves and sends every vertex itself.
class MapBgfxFigurePosing final
{
public:
    using ProgramLoader = bgfx::ProgramHandle (*)(const char *, const char *);
    static constexpr int TexelsPerMatrix = 3;
    static constexpr int MatricesPerRow = 64;

    MapBgfxFigurePosing() = default;
    ~MapBgfxFigurePosing();
    MapBgfxFigurePosing(const MapBgfxFigurePosing &) = delete;
    MapBgfxFigurePosing &operator=(const MapBgfxFigurePosing &) = delete;

    bool initialize(ProgramLoader load_program);
    void release();
    bool ready() const;
    // In place of vs_globe_vehicle and vs_globe_model.
    bgfx::ProgramHandle litProgram() const { return this->lit; }
    bgfx::ProgramHandle plainProgram() const { return this->plain; }
    // For one draw.
    void bind(bgfx::TextureHandle matrices, int joints, bool bent) const;

private:
    bgfx::ProgramHandle lit = BGFX_INVALID_HANDLE;
    bgfx::ProgramHandle plain = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle sampler = BGFX_INVALID_HANDLE;
    bgfx::UniformHandle layout = BGFX_INVALID_HANDLE;
};

#endif // MAP_BGFX_FIGURE_POSING_H
