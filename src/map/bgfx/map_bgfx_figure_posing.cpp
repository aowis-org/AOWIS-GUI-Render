#include "map/bgfx/map_bgfx_figure_posing.h"

#include <initializer_list>

MapBgfxFigurePosing::~MapBgfxFigurePosing()
{
    release();
}

bool MapBgfxFigurePosing::initialize(ProgramLoader load_program)
{
    release();
    if (load_program == nullptr)
        return false;
    this->lit = load_program("vs_globe_vehicle_posed", "fs_globe_vehicle");
    this->plain = load_program("vs_globe_model_posed", "fs_globe_model");
    this->sampler = bgfx::createUniform("s_figure_pose", bgfx::UniformType::Sampler);
    this->layout = bgfx::createUniform("u_figure_pose", bgfx::UniformType::Vec4);
    if (ready())
        return true;
    release();
    return false;
}

bool MapBgfxFigurePosing::ready() const
{
    return bgfx::isValid(this->lit) && bgfx::isValid(this->plain) && bgfx::isValid(this->sampler) && bgfx::isValid(this->layout);
}

void MapBgfxFigurePosing::release()
{
    for (bgfx::ProgramHandle *const program : {&this->lit, &this->plain})
    {
        if (bgfx::isValid(*program))
            bgfx::destroy(*program);
        *program = BGFX_INVALID_HANDLE;
    }
    for (bgfx::UniformHandle *const uniform : {&this->sampler, &this->layout})
    {
        if (bgfx::isValid(*uniform))
            bgfx::destroy(*uniform);
        *uniform = BGFX_INVALID_HANDLE;
    }
}

void MapBgfxFigurePosing::bind(bgfx::TextureHandle matrices, int joints, bool bent) const
{
    constexpr std::uint8_t Stage = 3; // as in figure_pose.sh
    const float value[4] = {float(joints), bent ? 1.0f : 0.0f, float(MatricesPerRow), 0.0f};
    bgfx::setUniform(this->layout, value);
    bgfx::setTexture(Stage, this->sampler, matrices);
}
