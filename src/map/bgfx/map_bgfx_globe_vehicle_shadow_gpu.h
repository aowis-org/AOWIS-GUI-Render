#ifndef MAP_BGFX_GLOBE_VEHICLE_SHADOW_GPU_H
#define MAP_BGFX_GLOBE_VEHICLE_SHADOW_GPU_H

#include "map/bgfx/map_bgfx_globe_gpu.h"
#include "map/bgfx/map_bgfx_globe_vehicle_gpu.h"
#include "geo/geo_wgs84_ellipsoid.h"
#include <span>

class MapGlobeCamera;
class MapGlobeSurfacePreparation;

// Frame-local model transforms, shared by the visible model and shadow.
struct MapBgfxGlobeVehicleDrawPose
{
    GeoWgs84Ellipsoid::EcefPositionD origin;
    QMatrix4x4 basis;
    QVector3D light_ecef;
    QVector3D vertical;
    const aowis::physics::VehicleWheelStates *wheels = nullptr;
};

// Optional silhouette atlas. No new shader binaries are required: render
// the existing articulated model into black alpha masks, then sample those
// masks on clipped copies of the actual retained terrain triangles.
class MapBgfxGlobeVehicleShadowGpu final
{
public:
    MapBgfxGlobeVehicleShadowGpu() = default;
    ~MapBgfxGlobeVehicleShadowGpu();
    MapBgfxGlobeVehicleShadowGpu(const MapBgfxGlobeVehicleShadowGpu &) = delete;
    MapBgfxGlobeVehicleShadowGpu &operator=(const MapBgfxGlobeVehicleShadowGpu &) = delete;
    void release();
    // The mask view must execute BEFORE the main view. The main-view
    // receiver draws are submitted after terrain and before network/vehicle.
    unsigned draw(bgfx::ViewId maskView, bgfx::ViewId mainView,
        const MapBgfxGlobeGpu::Input &resources, const MapBgfxGlobeVehicleGpu &vehicle,
        const MapGlobeVehicleBounds &bounds, const MapGlobeCamera &camera,
        const MapGlobeSurfacePreparation &surface,
        std::span<const qsizetype> drawnTiles,
        std::span<const MapBgfxGlobeVehicleDrawPose> poses);

private:
    bool initialize();
    bgfx::TextureHandle atlas = BGFX_INVALID_HANDLE;
    bgfx::TextureHandle caster_pixel = BGFX_INVALID_HANDLE;
    bgfx::FrameBufferHandle frame_buffer = BGFX_INVALID_HANDLE;
    bgfx::VertexLayout layout;
    bool attempted = false;
};

#endif
