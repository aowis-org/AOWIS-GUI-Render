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
    bool upload(const MapGlobeVehicleAsset &asset, bool articulateSherp = true, bool articulateMotorbike = false, bool articulateBuggy = false);
    void clear();
    const std::optional<MapGlobeVehicleWheelRig> &wheelRig() const { return this->wheel_rig; }
    const std::optional<MapGlobeVehicleEntranceRig> &entranceRig() const { return this->entrance_rig; }
    // Matrix maps vehicle-local east/north/up metres to clip space.
    // With a valid shadowMask, submit opaque geometry into a silhouette
    // target without lighting, blending or depth writes. Wheel motion
    // uses exactly the same transforms as the normal model.
    unsigned draw(bgfx::ViewId view, bgfx::ProgramHandle program,
                  bgfx::UniformHandle viewProjection, bgfx::UniformHandle sampler,
                  const QMatrix4x4 &clipFromVehicle,
                  const aowis::physics::VehicleWheelStates *wheels = nullptr,
                  bgfx::UniformHandle modelLight = BGFX_INVALID_HANDLE,
                  const QVector3D &lightLocal = QVector3D(0, 0, 1),
                  bgfx::TextureHandle shadowMask = BGFX_INVALID_HANDLE,
                  const MapGlobeEntrancePose &entrance = {}) const;
private:
    struct Batch {
        bgfx::VertexBufferHandle vertices = BGFX_INVALID_HANDLE;
        bgfx::TextureHandle texture = BGFX_INVALID_HANDLE;
        bool blend = false;
        int wheel = -1;
        int entrance_part = -1;
        int suspension = -1;
        bool steering = false;
        bool frontSuspension = false;
    };
    std::vector<Batch> batches;
    std::optional<MapGlobeVehicleWheelRig> wheel_rig;
    std::optional<MapGlobeVehicleEntranceRig> entrance_rig;
};
#endif
