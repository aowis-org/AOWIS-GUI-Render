#ifndef MAP_BGFX_GLOBE_VEHICLE_GPU_H
#define MAP_BGFX_GLOBE_VEHICLE_GPU_H

#include "map/render/map_globe_vehicle_asset.h"
#include <bgfx/bgfx.h>
#include <vector>

// Owns static vehicle GPU resources. Create and clear on the render thread,
// before bgfx shutdown. The caller supplies the existing globe model program.
class MapBgfxGlobeVehicleGpu final
{
public:
    MapBgfxGlobeVehicleGpu() = default;
    ~MapBgfxGlobeVehicleGpu();
    MapBgfxGlobeVehicleGpu(const MapBgfxGlobeVehicleGpu &) = delete;
    MapBgfxGlobeVehicleGpu &operator=(const MapBgfxGlobeVehicleGpu &) = delete;
    bool upload(const MapGlobeVehicleAsset &asset);
    void clear();
    // Matrix maps vehicle-local east/north/up metres to clip space.
    unsigned draw(bgfx::ViewId view, bgfx::ProgramHandle program,
                  bgfx::UniformHandle viewProjection, bgfx::UniformHandle sampler,
                  const QMatrix4x4 &clipFromVehicle) const;
private:
    struct Batch {
        bgfx::VertexBufferHandle vertices = BGFX_INVALID_HANDLE;
        bgfx::TextureHandle texture = BGFX_INVALID_HANDLE;
        bool blend = false;
    };
    std::vector<Batch> batches;
};
#endif
