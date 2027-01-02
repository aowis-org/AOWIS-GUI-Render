#include "map/bgfx/map_bgfx_globe_vehicle_shadow_gpu.h"

#include "geo/geo_web_mercator.h"
#include "map/render/map_globe_camera.h"
#include "map/render/map_globe_surface_preparation.h"
#include "map/render/map_globe_vehicle_shadow.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <vector>

namespace
{
using Vector = aowis::physics::Vector;
using LightFrame = MapGlobeVehicleShadowFrame;
using Atlas = MapGlobeVehicleShadowAtlas;

// Limit receiver search and cost at engineering/orbit zooms. The eight
// closest eligible vehicles share a single high-resolution colour atlas.
constexpr double MaxCameraDistanceM = 250.0;
constexpr double DownSunReachM = 24.0;
Vector vectorOf(const QVector3D &v) { return {v.x(),v.y(),v.z()}; }

// Depth 0.5 at the model's origin, 0 one radius towards the sun.
QMatrix4x4 maskMatrix(const LightFrame &light,double radius,int slot,bool bottomLeft,bool homogeneousDepth)
{
    const std::array<double,2> offset = Atlas::clip(slot,0,0,radius,bottomLeft);
    const double sx = 1.0/(radius*Atlas::Columns);
    const double sz = (homogeneousDepth ? 1.0 : 0.5)/radius;
    const double sy = (bottomLeft ? 1.0 : -1.0)/(radius*Atlas::Rows);
    return QMatrix4x4(float(sx*light.right.x),float(sx*light.right.y),float(sx*light.right.z),float(offset[0]),
        float(sy*light.up.x),float(sy*light.up.y),float(sy*light.up.z),float(offset[1]),
        float(-sz*light.sun.x),float(-sz*light.sun.y),float(-sz*light.sun.z),homogeneousDepth ? 0.0f : 0.5f, 0,0,0,1);
}

// Conservative radius around the original GLB origin. Include suspension
// travel and several empty texels so neighbouring atlas cells cannot bleed.
double maskRadius(const MapGlobeVehicleBounds &bounds,const std::optional<MapGlobeVehicleWheelRig> &rig)
{
    double (*const extent)(double,double) = [](double a,double b) {
        return std::max(std::abs(a),std::abs(b));
    };
    double radius = std::hypot(extent(bounds.minimum.x,bounds.maximum.x),
        extent(bounds.minimum.y,bounds.maximum.y),extent(bounds.minimum.z,bounds.maximum.z));
    if (rig)
        for (std::size_t i=0;i<rig->collisionShape.wheelCount();++i) {
            const aowis::physics::WheelCollisionShape &wheel = rig->collisionShape.wheels[i];
            const aowis::physics::WheelSuspensionGeometry suspension = aowis::physics::vehicleWheelSuspension(wheel.radius,rig->collisionShape.buggy);
            const double travel = suspension.maxLength-suspension.minLength;
            radius = std::max(radius,double(rig->pivots[i].length())+
                std::hypot(wheel.radius,wheel.halfWidth)+travel);
        }
    return radius+0.75;
}

// Figures may be drawn larger or smaller than they are modelled.
double basisScale(const MapBgfxGlobeVehicleDrawPose &pose)
{
    return double(pose.basis.column(0).toVector3D().length());
}

double nearestCasterDepth(const MapGlobeVehicleBounds &bounds,
    const MapBgfxGlobeVehicleDrawPose &pose,const LightFrame &frame)
{
    double depth = -std::numeric_limits<double>::infinity();
    for (double x : {bounds.minimum.x,bounds.maximum.x})
        for (double y : {bounds.minimum.y,bounds.maximum.y})
            for (double z : {bounds.minimum.z,bounds.maximum.z})
                depth = std::max(depth,frame.project(vectorOf(pose.basis.mapVector(
                    QVector3D(float(x),float(z),float(y))))).z);
    // Clip away ground in front of the entire caster; the remaining
    // silhouette approximation has no per-pixel caster depth comparison.
    return depth+0.5;
}
}

// Only visit the local Web Mercator leaves that could intersect the
// bounded shadow prism. Handle wrapped longitude at the date line.
bool mapBgfxTileNear(const MapGlobeSurfaceTile &tile,double lon,double lat,double reach)
{
    if (tile.zoom < 0 || tile.zoom > 30) return false;
    const double count = std::ldexp(1.0,tile.zoom);
    const double latMargin = reach/110000.0;
    const double lonMargin = latMargin/std::max(0.01,std::cos(lat*std::numbers::pi/180.0));
    const double cx = GeoWebMercator::lonToTileX(lon,tile.zoom);
    const double dx = std::abs(std::remainder(cx-(double(tile.tile_x)+0.5),count));
    if (dx > 0.5 + lonMargin*count/360.0) return false;
    const double top = GeoWebMercator::latToTileY(lat+latMargin,tile.zoom);
    const double bottom = GeoWebMercator::latToTileY(lat-latMargin,tile.zoom);
    return double(tile.tile_y)+1.0 >= top && double(tile.tile_y) <= bottom;
}

MapBgfxGlobeVehicleShadowGpu::~MapBgfxGlobeVehicleShadowGpu() { release(); }

bool MapBgfxGlobeVehicleShadowGpu::initialize()
{
    if (this->attempted) return bgfx::isValid(this->frame_buffer);
    this->attempted = true;
    constexpr std::uint64_t clamp = BGFX_SAMPLER_U_CLAMP | BGFX_SAMPLER_V_CLAMP;
    const std::uint8_t black[4] = {0,0,0,112}; // 44% shadow, retain ambient terrain light.
    this->caster_pixel = bgfx::createTexture2D(1,1,false,1,bgfx::TextureFormat::RGBA8,
        clamp,bgfx::copy(black,sizeof(black)));
    const bgfx::Caps *caps = bgfx::getCaps();
    const int limit = caps != nullptr ? int(caps->limits.maxTextureSize) : 4096;
#if defined(Q_OS_ANDROID) || defined(Q_OS_IOS) || defined(__EMSCRIPTEN__)
    constexpr int preferred = 512;
#else
    constexpr int preferred = Atlas::CellSize;
#endif
    if (bgfx::isValid(this->caster_pixel)) {
        // Retry at smaller resolutions if a target cannot be allocated.
        for (int size = Atlas::chooseCellSize(limit,preferred);
             size >= Atlas::MinCellSize; size /= 2) {
            this->atlas = bgfx::createTexture2D(
                std::uint16_t(Atlas::Columns*size),std::uint16_t(Atlas::Rows*size),
                false,1,bgfx::TextureFormat::RGBA8,BGFX_TEXTURE_RT | clamp);
            if (!bgfx::isValid(this->atlas)) continue;
            constexpr std::uint64_t depthFlags = BGFX_TEXTURE_RT | clamp | BGFX_SAMPLER_COMPARE_LEQUAL;
            if (bgfx::isTextureValid(0,false,1,bgfx::TextureFormat::D16,depthFlags))
                this->depth_atlas = bgfx::createTexture2D(
                    std::uint16_t(Atlas::Columns*size),std::uint16_t(Atlas::Rows*size),
                    false,1,bgfx::TextureFormat::D16,depthFlags);
            if (bgfx::isValid(this->depth_atlas)) {
                const bgfx::TextureHandle targets[2] = {this->atlas,this->depth_atlas};
                this->frame_buffer = bgfx::createFrameBuffer(2,targets,false);
                if (!bgfx::isValid(this->frame_buffer)) {
                    bgfx::destroy(this->depth_atlas);
                    this->depth_atlas = BGFX_INVALID_HANDLE;
                }
            }
            // Shadows on the ground need no depth.
            if (!bgfx::isValid(this->frame_buffer))
                this->frame_buffer = bgfx::createFrameBuffer(1,&this->atlas,false);
            if (bgfx::isValid(this->frame_buffer)) {
                this->cell_size = size;
                break;
            }
            bgfx::destroy(this->atlas);
            this->atlas = BGFX_INVALID_HANDLE;
        }
    }
    if (!bgfx::isValid(this->frame_buffer)) {
        release();
        this->attempted = true; // Optional resource failure: retry after device recreation.
        return false;
    }
    return true;
}

void MapBgfxGlobeVehicleShadowGpu::release()
{
    if (bgfx::isValid(this->frame_buffer)) bgfx::destroy(this->frame_buffer);
    if (bgfx::isValid(this->atlas)) bgfx::destroy(this->atlas);
    if (bgfx::isValid(this->depth_atlas)) bgfx::destroy(this->depth_atlas);
    if (bgfx::isValid(this->caster_pixel)) bgfx::destroy(this->caster_pixel);
    this->frame_buffer = BGFX_INVALID_HANDLE;
    this->atlas = BGFX_INVALID_HANDLE;
    this->depth_atlas = BGFX_INVALID_HANDLE;
    this->caster_pixel = BGFX_INVALID_HANDLE;
    this->cell_size = 0;
    this->attempted = false;
}

bool MapBgfxGlobeVehicleShadowFrame::affectsTile(const MapGlobeSurfaceTile &tile) const
{
    if (!bgfx::isValid(this->shadow.atlas) || tile.is_cap) return false;
    for (int i=0;i<this->shadow.sampling.count();++i)
    {
        const Region &region = this->regions[std::size_t(i)];
        if (mapBgfxTileNear(tile,region.longitude,region.latitude,region.reach_m))
            return true;
    }
    return false;
}

void MapBgfxGlobeVehicleShadowFrame::applyTo(std::size_t pose_index,
    const MapBgfxGlobeVehicleDrawPose &pose, MapBgfxGlobeVehicleLighting::Scene &scene) const
{
    if (!bgfx::isValid(this->depth) || this->cell_size <= 0 || pose.bounds == nullptr) return;
    const MapGlobeVehicleBounds &bounds = *pose.bounds;
    const double reach = basisScale(pose)*std::hypot(std::max(std::abs(bounds.minimum.x),std::abs(bounds.maximum.x)),
        std::max(std::abs(bounds.minimum.y),std::abs(bounds.maximum.y)),
        std::max(std::abs(bounds.minimum.z),std::abs(bounds.maximum.z)));
    struct Choice { std::size_t slot; double distance; };
    std::vector<Choice> choices;
    for (std::size_t slot=0;slot<this->casters.size();++slot) {
        const Caster &caster = this->casters[slot];
        const Vector away{pose.origin.x-caster.origin.x,pose.origin.y-caster.origin.y,pose.origin.z-caster.origin.z};
        const Vector p = caster.light.project(away);
        const double across = std::hypot(p.x,p.y);
        if (caster.pose != pose_index && (across > reach+caster.radius_m
            || p.z > reach+caster.radius_m || p.z < -DownSunReachM-reach)) continue;
        choices.push_back({slot,caster.pose == pose_index ? -1.0 : std::hypot(p.x,p.y,p.z)});
    }
    std::stable_sort(choices.begin(),choices.end(),[](const Choice &a,const Choice &b) { return a.distance<b.distance; });
    for (const Choice &choice : choices)
    {
        if (scene.shadow_count >= MapBgfxGlobeVehicleLighting::MaxShadows) break;
        const Caster &caster = this->casters[choice.slot];
        const LightFrame &light = caster.light;
        const double radius = caster.radius_m;
        const Vector away{pose.origin.x-caster.origin.x,pose.origin.y-caster.origin.y,pose.origin.z-caster.origin.z};
        const Vector offset = light.project(away);
        const std::array<double,2> centre = Atlas::uv(int(choice.slot),offset.x,offset.y,radius);
        const double sx = 0.5/(radius*Atlas::Columns), sy = 0.5/(radius*Atlas::Rows), sz = 0.5/radius;
        const QMatrix4x4 from_origin(
            float(sx*light.right.x),float(sx*light.right.y),float(sx*light.right.z),float(centre[0]),
            float(sy*light.up.x),float(sy*light.up.y),float(sy*light.up.z),float(centre[1]),
            float(-sz*light.sun.x),float(-sz*light.sun.y),float(-sz*light.sun.z),float(0.5-sz*offset.z),
            0,0,0,1);
        const std::size_t i = std::size_t(scene.shadow_count++);
        scene.shadow_matrices[i] = from_origin*pose.basis;
        const double margin = 1.5/this->cell_size;
        const double column = double(choice.slot%Atlas::Columns), row = double(choice.slot/Atlas::Columns);
        scene.shadow_cells[i] = {float((column+margin)/Atlas::Columns),float((row+margin)/Atlas::Rows),
            float((column+1-margin)/Atlas::Columns),float((row+1-margin)/Atlas::Rows)};
        scene.shadow_texel_m = std::max(scene.shadow_texel_m,float(2.0*radius/this->cell_size));
    }
    scene.shadow_depth = this->depth;
}

MapBgfxGlobeVehicleShadowFrame MapBgfxGlobeVehicleShadowGpu::bake(
    bgfx::ViewId maskView,const MapBgfxGlobeGpu::Input &resources,
    const MapGlobeCamera &camera,std::span<const MapBgfxGlobeVehicleDrawPose> poses)
{
    MapBgfxGlobeVehicleShadowFrame result;
    if (poses.empty()) return result;
    const bgfx::ProgramHandle program = resources.programs[static_cast<std::size_t>(MapBgfxGlobeProgram::Model)];
    if (!bgfx::isValid(program) || !bgfx::isValid(resources.uniforms.view_projection) ||
        !bgfx::isValid(resources.uniforms.model_light) || !bgfx::isValid(resources.albedo_sampler))
        return result;
    MapGlobeCameraBasis cameraBasis;
    camera.viewProjectionMatrix(&cameraBasis);
    const GeoWgs84Ellipsoid::EcefPositionD origin = camera.renderOriginEcef();
    const Vector eye{origin.x+double(cameraBasis.eye.x()),origin.y+double(cameraBasis.eye.y()),
                     origin.z+double(cameraBasis.eye.z())};
    struct Candidate { std::size_t index; double distance; };
    std::vector<Candidate> candidates;
    for (std::size_t i=0;i<poses.size();++i) {
        if (poses[i].gpu == nullptr || poses[i].bounds == nullptr || poses[i].sheltered) continue;
        const GeoWgs84Ellipsoid::EcefPositionD &p = poses[i].origin;
        const double distance = std::hypot(p.x-eye.x,p.y-eye.y,p.z-eye.z);
        if (std::isfinite(distance) && distance<=MaxCameraDistanceM)
            candidates.push_back({i,distance});
    }
    if (candidates.empty() || !initialize()) return result;
    std::stable_sort(candidates.begin(),candidates.end(),[](const Candidate &a,const Candidate &b) {
        return a.distance<b.distance;
    });
    const bgfx::Caps *caps = bgfx::getCaps();
    const bool bottomLeft = caps != nullptr && caps->originBottomLeft;
    const bool homogeneousDepth = caps != nullptr && caps->homogeneousDepth;
    GeoWgs84Ellipsoid::EcefPositionD anchor;
    // The atlas is fully cleared every frame it is used. A missing caster
    // can never leave a previous frame's shadow behind.
    bgfx::setViewFrameBuffer(maskView,this->frame_buffer);
    bgfx::setViewRect(maskView,0,0,std::uint16_t(Atlas::Columns*this->cell_size),
        std::uint16_t(Atlas::Rows*this->cell_size));
    bgfx::setViewClear(maskView,std::uint16_t(BGFX_CLEAR_COLOR | (bgfx::isValid(this->depth_atlas) ? BGFX_CLEAR_DEPTH : 0)),
        0x00000000,1.0f);
    bgfx::setViewMode(maskView,bgfx::ViewMode::Sequential);
    bgfx::setViewTransform(maskView,nullptr,nullptr);
    bgfx::touch(maskView);
    for (const Candidate &candidate : candidates)
    {
        const int slot = result.shadow.sampling.count();
        if (slot>=Atlas::Slots) break;
        const MapBgfxGlobeVehicleDrawPose &pose = poses[candidate.index];
        const std::optional<LightFrame> frame = LightFrame::make(vectorOf(pose.light_ecef),vectorOf(pose.vertical));
        if (!frame) continue;
        double lon=0,lat=0;
        if (!GeoWgs84Ellipsoid::ecefToGeodetic(pose.origin,&lon,&lat)) continue;
        const MapBgfxGlobeVehicleGpu &vehicle = *pose.gpu;
        const MapGlobeVehicleBounds &bounds = *pose.bounds;
        const MapGlobeVehicleBounds casterBounds = vehicle.entranceRig()
            ? mapGlobeVehicleEntranceBounds(bounds,*vehicle.entranceRig(),pose.entrance) : bounds;
        const double radius = maskRadius(casterBounds,vehicle.wheelRig())*std::max(1.0,basisScale(pose));
        if (!std::isfinite(radius) || radius <= 0.0 || radius > 20.0) continue;
        const double nearSun = nearestCasterDepth(casterBounds,pose,*frame);
        if (!std::isfinite(nearSun) || nearSun<=-DownSunReachM) continue;
        const unsigned casterDraws = vehicle.draw(maskView,program,resources.uniforms.view_projection,
            resources.albedo_sampler,maskMatrix(*frame,radius,slot,bottomLeft,homogeneousDepth)*pose.basis,pose.wheels,
            resources.uniforms.model_light,QVector3D(0,0,1),this->caster_pixel,pose.entrance);
        if (casterDraws==0) continue;
        if (slot==0)
        {
            anchor = pose.origin;
            result.shadow.sampling.setAnchor({anchor.x-origin.x,anchor.y-origin.y,anchor.z-origin.z});
        }
        // Both subtractions are in double-precision ECEF. The shader works
        // in local metres around the nearest caster, never Earth radii.
        if (!result.shadow.sampling.append({pose.origin.x-anchor.x,pose.origin.y-anchor.y,
                pose.origin.z-anchor.z},*frame,radius,nearSun,-DownSunReachM,this->cell_size))
            continue;
        result.regions[std::size_t(slot)] = {lon,lat,
            std::hypot(radius,radius,std::max(DownSunReachM,std::abs(nearSun)))+2.0};
        result.casters.push_back({candidate.index,pose.origin,*frame,radius});
        result.draw_calls += casterDraws;
    }
    if (result.draw_calls>0)
    {
        result.shadow.atlas = this->atlas;
        result.depth = this->depth_atlas;
        result.cell_size = this->cell_size;
    }
    return result;
}
