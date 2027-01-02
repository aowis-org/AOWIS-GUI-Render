#include "map/bgfx/map_bgfx_globe_terrain_gpu.h"

#include <cstdint>
#include <iostream>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Terrain GPU mock test failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return 1; \
} } while (false)

namespace
{
bool fail_shader = false;
bgfx::ProgramHandle loadProgram(const char *vertex, const char *)
{
    if (fail_shader && vertex[3] == 'g')
        return BGFX_INVALID_HANDLE;
    return {bgfx::mock::next_handle++};
}
}

int main()
{
    const std::array<std::uint8_t, 4> missing = {18, 58, 72, 255};
    const std::array<std::uint8_t, 4> polar = {235, 240, 245, 255};
    MapBgfxGlobeTerrainGpu gpu;
    MapBgfxGlobeTerrainGpu::Frame frame;
    const bgfx::ViewId view = 5;
    const bgfx::DynamicVertexBufferHandle window = {4};
    const bgfx::DynamicVertexBufferHandle caps = {5};
    const bgfx::DynamicVertexBufferHandle wireframe = {6};
    const bgfx::DynamicIndexBufferHandle cap_indices = {7};
    const bgfx::IndexBufferHandle tile_indices = {8};
    const bgfx::TextureHandle tile_texture = {9};
    const float uv[4] = {0.1f, 0.2f, 0.3f, 0.4f};
    CHECK(!gpu.ready());
    CHECK(!gpu.drawTile(view, window, 0, 6, tile_indices, tile_texture, uv, frame));
    bgfx::mock::reset();
    CHECK(gpu.initialize(&loadProgram, missing, polar));
    CHECK(gpu.ready());
    CHECK(bgfx::mock::created_uniforms == 13);
    CHECK(gpu.shadowReady());
    CHECK(bgfx::mock::created_textures == 2);
    CHECK(bgfx::mock::created_texture_bytes == 8);
    CHECK(gpu.missingTexture().idx != 0xffff);

    CHECK(gpu.drawCap(view, caps, cap_indices, 12, 18, frame));
    CHECK(gpu.drawTile(view, window, 20, 30, tile_indices, tile_texture, uv, frame));
    CHECK(gpu.drawWireframe(view, wireframe, 12, frame));
    CHECK(bgfx::mock::submissions.size() == 3);
    CHECK(bgfx::mock::submissions[0].vertex == caps.idx);
    CHECK(bgfx::mock::submissions[1].vertex == window.idx);
    CHECK(bgfx::mock::submissions[2].vertex == wireframe.idx);
    CHECK(bgfx::mock::submissions[0].program == bgfx::mock::submissions[1].program);
    CHECK(bgfx::mock::submissions[0].program != bgfx::mock::submissions[2].program);
    CHECK((bgfx::mock::submissions[0].state & BGFX_STATE_WRITE_Z) != 0);
    CHECK((bgfx::mock::submissions[2].state & BGFX_STATE_PT_LINES) != 0);
    CHECK(bgfx::mock::submissions[0].indexed && bgfx::mock::submissions[1].indexed);
    CHECK(!bgfx::mock::submissions[2].indexed);
    CHECK(bgfx::mock::texture_calls == 2);
    CHECK(bgfx::mock::uniform_calls == 13);
    CHECK(bgfx::mock::index_calls == 2);

    MapBgfxGlobeTerrainGpu::Heatmap heatmap;
    heatmap.program = {80};
    heatmap.sampler = {81};
    heatmap.tile_uniform = {82};
    heatmap.style_uniform = {83};
    heatmap.texture = {84};
    heatmap.tile_rect = uv;
    heatmap.style = uv;
    CHECK(gpu.drawTile(view, window, 20, 30, tile_indices, tile_texture, uv, frame, &heatmap));
    CHECK(bgfx::mock::submissions.size() == 4);
    CHECK(bgfx::mock::submissions[3].program == heatmap.program.idx);
    CHECK(bgfx::mock::texture_calls == 4);
    CHECK(bgfx::mock::uniform_calls == 21);
    constexpr auto pointFlags = BGFX_SAMPLER_MIN_POINT | BGFX_SAMPLER_MAG_POINT;
    CHECK((bgfx::mock::texture_bindings.back().flags & pointFlags) == 0);
    heatmap.point_sampling = true;
    // A shadowed tile, with or without the engineering heatmap, is
    // submitted once and still writes the same terrain depth.
    MapBgfxGlobeTerrainGpu::Shadow shadow;
    shadow.atlas = {95};
    const std::optional<MapGlobeVehicleShadowFrame> light =
        MapGlobeVehicleShadowFrame::make({-0.5,0.5,0.70710678},{0,0,1});
    CHECK(light);
    shadow.sampling.setAnchor({100,200,300});
    CHECK(shadow.sampling.append({0,0,0},*light,4.0,5.0,-24.0));
    CHECK(gpu.drawTile(view, window, 20, 30, tile_indices, tile_texture, uv, frame, nullptr, &shadow));
    CHECK(bgfx::mock::submissions.size() == 5);
    const std::uint16_t shadowProgram = bgfx::mock::submissions.back().program;
    CHECK(shadowProgram != bgfx::mock::submissions[1].program && shadowProgram != heatmap.program.idx);
    CHECK((bgfx::mock::submissions.back().state & BGFX_STATE_WRITE_Z) != 0);
    CHECK(bgfx::mock::submissions.back().indexed);
    CHECK(bgfx::mock::texture_calls == 7);
    CHECK(bgfx::mock::uniform_calls == 31);
    CHECK(gpu.drawTile(view, window, 20, 30, tile_indices, tile_texture, uv, frame, &heatmap, &shadow));
    CHECK(bgfx::mock::submissions.size() == 6);
    CHECK(bgfx::mock::submissions.back().program == shadowProgram);
    CHECK(bgfx::mock::texture_calls == 10);
    CHECK(bgfx::mock::uniform_calls == 41);
    CHECK(bgfx::mock::last_uniform_array_count == MapGlobeVehicleShadowSampling::VectorCount);
    CHECK(bgfx::mock::texture_bindings[8].stage == 2 &&
          bgfx::mock::texture_bindings[8].texture == shadow.atlas.idx);
    CHECK(bgfx::mock::texture_bindings[9].stage == 1 &&
          bgfx::mock::texture_bindings[9].texture == heatmap.texture.idx);
    CHECK((bgfx::mock::texture_bindings[9].flags & pointFlags) == pointFlags);
    // A frame with no casters returns to the ordinary heatmap variant.
    shadow.sampling.setAnchor({0,0,0});
    CHECK(gpu.drawTile(view, window, 20, 30, tile_indices, tile_texture, uv, frame, &heatmap, &shadow));
    CHECK(bgfx::mock::submissions.size() == 7);
    CHECK(bgfx::mock::submissions.back().program == heatmap.program.idx);
    CHECK((bgfx::mock::texture_bindings.back().flags & pointFlags) == pointFlags);
    CHECK(!gpu.drawTile(view, window, 0, 0, tile_indices, tile_texture, uv, frame));
    CHECK(!gpu.drawCap(view, caps, cap_indices, 0, 0, frame));
    CHECK(!gpu.drawWireframe(view, wireframe, 0, frame));
    CHECK(bgfx::mock::submissions.size() == 7);

    // Between two depth ranges: depth only, whatever is there.
    CHECK(gpu.resetDepth(view));
    CHECK(bgfx::mock::submissions.size() == 8 && !bgfx::mock::submissions.back().indexed);
    CHECK((bgfx::mock::submissions.back().state & (BGFX_STATE_WRITE_RGB | BGFX_STATE_DEPTH_TEST_LEQUAL)) == 0);
    CHECK((bgfx::mock::submissions.back().state & BGFX_STATE_WRITE_Z) != 0
          && (bgfx::mock::submissions.back().state & BGFX_STATE_DEPTH_TEST_ALWAYS) != 0);
    CHECK(gpu.drawTileDepth(view, window, 20, 30, tile_indices, frame));
    CHECK((bgfx::mock::submissions.back().state & BGFX_STATE_WRITE_RGB) == 0);

    gpu.release();
    CHECK(!gpu.ready());
    CHECK(!gpu.resetDepth(view));
    CHECK(bgfx::mock::destroyed_programs == 3);
    CHECK(bgfx::mock::destroyed_uniforms == 13);
    CHECK(bgfx::mock::destroyed_textures == 2);
    gpu.release();
    CHECK(bgfx::mock::destroyed_programs == 3);

    bgfx::mock::reset();
    fail_shader = true;
    CHECK(!gpu.initialize(&loadProgram, missing, polar));
    CHECK(!gpu.ready());
    CHECK(bgfx::mock::destroyed_programs == 0);
    fail_shader = false;

    bgfx::mock::reset();
    bgfx::mock::fail_uniform_after = 3;
    CHECK(!gpu.initialize(&loadProgram, missing, polar));
    CHECK(!gpu.ready());
    CHECK(bgfx::mock::destroyed_uniforms == 3);
    CHECK(bgfx::mock::destroyed_programs == 2);
    CHECK(bgfx::mock::destroyed_textures == 2);

    bgfx::mock::reset();
    bgfx::mock::fail_uniform_after = 8; // Only the optional shadow material fails.
    CHECK(gpu.initialize(&loadProgram, missing, polar));
    CHECK(gpu.ready() && !gpu.shadowReady());
    CHECK(shadow.sampling.append({0,0,0},*light,4.0,5.0,-24.0));
    CHECK(gpu.drawTile(view, window, 20, 30, tile_indices, tile_texture, uv, frame, &heatmap, &shadow));
    CHECK(bgfx::mock::submissions.back().program == heatmap.program.idx);
    gpu.release();
    CHECK(bgfx::mock::created_uniforms == bgfx::mock::destroyed_uniforms);

    bgfx::mock::reset();
    bgfx::mock::fail_uniform_after = -1;
    CHECK(gpu.initialize(&loadProgram, missing, polar));
    CHECK(gpu.ready());
    gpu.release();
    return 0;
}
#undef CHECK
