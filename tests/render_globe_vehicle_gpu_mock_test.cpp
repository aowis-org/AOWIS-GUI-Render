#include "map/bgfx/map_bgfx_globe_vehicle_gpu.h"
#include <QCoreApplication>
#include <iostream>

namespace {
int failures = 0;
void expect(bool condition, const char *message)
{
    if (!condition) { std::cerr << "FAIL: " << message << '\n'; ++failures; }
}
MapGlobeVehicleAsset fixture()
{
    MapGlobeVehicleAsset asset;
    MapGlobeVehiclePrimitive primitive;
    primitive.vertices = {{{0,0,0},{0,1,0},{0,0}},
                          {{1,0,0},{0,1,0},{1,0}},
                          {{0,0,1},{0,1,0},{0,1}}};
    primitive.indices = {0,1,2};
    primitive.material = 0;
    MapGlobeVehicleMaterial transparent;
    transparent.alphaMode = QStringLiteral("BLEND");
    asset.materials = {transparent, MapGlobeVehicleMaterial{}};
    MapGlobeVehiclePrimitive opaque = primitive;
    opaque.material = 1;
    asset.meshes = {{primitive, opaque}};
    MapGlobeVehicleNode node;
    node.mesh = 0;
    asset.nodes = {node, node};
    return asset;
}
void balanced()
{
    expect(bgfx::mock::created_static_vertex_buffers == bgfx::mock::destroyed_static_vertex_buffers, "vertex ownership balanced");
    expect(bgfx::mock::created_textures == bgfx::mock::destroyed_textures, "texture ownership balanced");
}
unsigned draw(const MapBgfxGlobeVehicleGpu &gpu)
{
    return gpu.draw(0, {1}, {2}, {3}, QMatrix4x4{});
}
}
int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    const MapGlobeVehicleAsset asset = fixture();
    bgfx::mock::reset();
    {
        MapBgfxGlobeVehicleGpu gpu;
        expect(draw(gpu) == 0, "empty renderer");
        expect(gpu.upload(asset), "upload shared mesh nodes");
        expect(bgfx::mock::created_static_vertex_buffers == 4, "four node primitive batches");
        expect(draw(gpu) == 4, "draw all batches");
        const auto &submissions = bgfx::mock::submissions;
        expect(submissions.size() == 4, "four submissions");
        if (submissions.size() == 4) {
            for (unsigned i = 0; i < 4; ++i) {
                expect(bool(submissions[i].state & BGFX_STATE_WRITE_Z) == (i < 2), "opaque depth writes first");
                expect(bool(submissions[i].state & BGFX_STATE_BLEND_ALPHA) == (i >= 2), "transparent batches last");
            }
        }
        expect(draw(gpu) == 4 && bgfx::mock::created_static_vertex_buffers == 4 && bgfx::mock::created_textures == 4, "repeated draws reuse resources");
        expect(gpu.draw(0, {0xffff}, {2}, {3}, QMatrix4x4{}) == 0, "invalid program rejected");
        expect(gpu.upload(asset), "replacement upload");
        expect(bgfx::mock::destroyed_static_vertex_buffers == 4 && bgfx::mock::destroyed_textures == 4, "replacement releases old resources");
        gpu.clear();
        balanced();
        gpu.clear();
        balanced();
        expect(draw(gpu) == 0, "clear removes submissions");
        expect(gpu.upload(asset), "upload after clear");
    }
    balanced();
    for (int failure = 0; failure < 4; ++failure) {
        for (bool texture : {false, true}) {
            bgfx::mock::reset();
            if (texture) bgfx::mock::fail_texture_after = failure;
            else bgfx::mock::fail_static_vertex_after = failure;
            MapBgfxGlobeVehicleGpu gpu;
            expect(!gpu.upload(asset), "allocation failure rejected");
            balanced();
            expect(draw(gpu) == 0, "failed upload leaves no batches");
            bgfx::mock::fail_texture_after = -1;
            bgfx::mock::fail_static_vertex_after = -1;
            expect(gpu.upload(asset), "recovery after allocation failure");
            gpu.clear();
            balanced();
        }
    }
    bgfx::mock::reset();
    {
        MapBgfxGlobeVehicleGpu gpu;
        MapGlobeVehicleAsset invalid = asset;
        invalid.meshes[0][1].indices[0] = 999;
        expect(!gpu.upload(invalid), "invalid index rejected after partial upload");
        balanced();
        expect(draw(gpu) == 0, "invalid asset leaves no batches");
    }
    return failures == 0 ? 0 : 1;
}
