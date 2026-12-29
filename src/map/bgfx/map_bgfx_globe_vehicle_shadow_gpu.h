#ifndef MAP_BGFX_GLOBE_VEHICLE_SHADOW_GPU_H
#define MAP_BGFX_GLOBE_VEHICLE_SHADOW_GPU_H

#include "map/bgfx/map_bgfx_globe_gpu.h"
#include "map/bgfx/map_bgfx_globe_vehicle_gpu.h"
#include "geo/geo_wgs84_ellipsoid.h"
#include "map/bgfx/map_bgfx_globe_terrain_gpu.h"
#include <span>

class MapGlobeCamera;
struct MapGlobeSurfaceTile;

// Frame-local model transforms, shared by the visible model and shadow.
struct MapBgfxGlobeVehicleDrawPose
{
    GeoWgs84Ellipsoid::EcefPositionD origin;
    QMatrix4x4 basis;
    QVector3D light_ecef;
    QVector3D vertical;
    const aowis::physics::VehicleWheelStates *wheels = nullptr;
    MapGlobeEntrancePose entrance{};
    const MapBgfxGlobeVehicleGpu *gpu = nullptr;
    const MapGlobeVehicleBounds *bounds = nullptr;
};

// Information shared with the main terrain pass. Regions are just a
// conservative tile filter; the shader tests the actual terrain point.
struct MapBgfxGlobeVehicleShadowFrame
{
    struct Region { double longitude = 0, latitude = 0, reach_m = 0; };
    MapBgfxGlobeTerrainGpu::Shadow shadow;
    std::array<Region,MapGlobeVehicleShadowAtlas::Slots> regions{};
    unsigned draw_calls = 0;
    bool affectsTile(const MapGlobeSurfaceTile &tile) const;
};

// Optional silhouette atlas, sampled by the terrain material itself.
// No second terrain draw, terrain decal or depth bias.
class MapBgfxGlobeVehicleShadowGpu final
{
public:
    MapBgfxGlobeVehicleShadowGpu() = default;
    ~MapBgfxGlobeVehicleShadowGpu();
    MapBgfxGlobeVehicleShadowGpu(const MapBgfxGlobeVehicleShadowGpu &) = delete;
    MapBgfxGlobeVehicleShadowGpu &operator=(const MapBgfxGlobeVehicleShadowGpu &) = delete;
    void release();
    // Mask view executes before the terrain's main view.
    MapBgfxGlobeVehicleShadowFrame bake(bgfx::ViewId maskView,
        const MapBgfxGlobeGpu::Input &resources, const MapGlobeCamera &camera,
        std::span<const MapBgfxGlobeVehicleDrawPose> poses);

private:
    bool initialize();
    bgfx::TextureHandle atlas = BGFX_INVALID_HANDLE;
    bgfx::TextureHandle caster_pixel = BGFX_INVALID_HANDLE;
    bgfx::FrameBufferHandle frame_buffer = BGFX_INVALID_HANDLE;
    int cell_size = 0;
    bool attempted = false;
};

#endif
