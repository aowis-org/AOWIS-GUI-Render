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
    const std::optional<MapGlobeVehicleWheelRig> &wheelRig() const { return this->wheel_rig; }
    // Matrix maps vehicle-local east/north/up metres to clip space.
    unsigned draw(bgfx::ViewId view, bgfx::ProgramHandle program,
                  bgfx::UniformHandle viewProjection, bgfx::UniformHandle sampler,
                  const QMatrix4x4 &clipFromVehicle,
                  const aowis::physics::VehicleWheelStates *wheels = nullptr,
                  bgfx::UniformHandle modelLight = BGFX_INVALID_HANDLE,
                  const QVector3D &lightLocal = QVector3D(0, 0, 1)) const;
private:
    struct Batch {
        bgfx::VertexBufferHandle vertices = BGFX_INVALID_HANDLE;
        bgfx::TextureHandle texture = BGFX_INVALID_HANDLE;
        bool blend = false;
        int wheel = -1;
    };
    std::vector<Batch> batches;
    std::optional<MapGlobeVehicleWheelRig> wheel_rig;
};
#endif
