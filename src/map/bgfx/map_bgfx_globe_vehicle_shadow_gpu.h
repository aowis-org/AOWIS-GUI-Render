#ifndef MAP_BGFX_GLOBE_VEHICLE_SHADOW_GPU_H
#define MAP_BGFX_GLOBE_VEHICLE_SHADOW_GPU_H

#include "map/bgfx/map_bgfx_globe_gpu.h"
#include "map/bgfx/map_bgfx_globe_vehicle_gpu.h"
#include "geo/geo_wgs84_ellipsoid.h"
#include "map/bgfx/map_bgfx_globe_terrain_gpu.h"
#include <span>
#include <vector>

class MapGlobeCamera;
struct MapGlobeSurfaceTile;

// Whether a tile may lie within reach_m of a place (both generous).
bool mapBgfxTileNear(const MapGlobeSurfaceTile &tile, double longitude, double latitude, double reach_m);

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
    // The player's figure, seen out of its own eyes. Its shadow is complete.
    bool without_head = false;
    // In a closed cabin: lies in its shadow and needs none of his own.
    bool sheltered = false;
};

// Information shared with the main terrain pass. Regions are just a
// conservative tile filter; the shader tests the actual terrain point.
struct MapBgfxGlobeVehicleShadowFrame
{
    struct Region { double longitude = 0, latitude = 0, reach_m = 0; };
    MapBgfxGlobeTerrainGpu::Shadow shadow;
    std::array<Region,MapGlobeVehicleShadowAtlas::Slots> regions{};
    unsigned draw_calls = 0;
    // The same casters for the models themselves, by atlas slot.
    struct Caster
    {
        std::size_t pose = 0;
        GeoWgs84Ellipsoid::EcefPositionD origin;
        MapGlobeVehicleShadowFrame light;
        double radius_m = 0;
    };
    std::vector<Caster> casters;
    bgfx::TextureHandle depth = BGFX_INVALID_HANDLE;
    int cell_size = 0;
    // Fills the shadow part of a model's surroundings: itself first, then
    // the nearest casters that can reach it.
    void applyTo(std::size_t pose_index, const MapBgfxGlobeVehicleDrawPose &pose,
                 MapBgfxGlobeVehicleLighting::Scene &scene) const;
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
    bgfx::TextureHandle depth_atlas = BGFX_INVALID_HANDLE; // absent if unsupported
    bgfx::TextureHandle caster_pixel = BGFX_INVALID_HANDLE;
    bgfx::FrameBufferHandle frame_buffer = BGFX_INVALID_HANDLE;
    int cell_size = 0;
    bool attempted = false;
};

#endif
