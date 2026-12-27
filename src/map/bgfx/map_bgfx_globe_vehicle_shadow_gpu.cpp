#include "map/bgfx/map_bgfx_globe_vehicle_shadow_gpu.h"

#include "geo/geo_web_mercator.h"
#include "map/render/map_globe_camera.h"
#include "map/render/map_globe_surface_preparation.h"
#include "map/render/map_globe_vehicle_shadow.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <numbers>
#include <vector>

namespace
{
using Vector = aowis::physics::Vector;
using LightFrame = MapGlobeVehicleShadowFrame;
using Atlas = MapGlobeVehicleShadowAtlas;

// Limit receiver search and cost at engineering/orbit zooms. The eight
// closest eligible vehicles share a single 512 x 256 colour target.
constexpr double MaxCameraDistanceM = 250.0;
constexpr double DownSunReachM = 24.0;
constexpr std::size_t MaxReceiverVertices = 12000;
constexpr float DepthBias = 0.0000004f;

// Same attribute layout as vs_globe_model.
struct Vertex { float x,y,z,nx,ny,nz,u,v,selected; };

Vector vectorOf(const QVector3D &v) { return {v.x(),v.y(),v.z()}; }

QMatrix4x4 maskMatrix(const LightFrame &light,double radius,int slot,bool bottomLeft)
{
    const std::array<double,2> offset = Atlas::clip(slot,0,0,radius,bottomLeft);
    const double sx = 1.0/(radius*Atlas::Columns);
    const double sy = (bottomLeft ? 1.0 : -1.0)/(radius*Atlas::Rows);
    return QMatrix4x4(float(sx*light.right.x),float(sx*light.right.y),float(sx*light.right.z),float(offset[0]),
        float(sy*light.up.x),float(sy*light.up.y),float(sy*light.up.z),float(offset[1]),
        0,0,0,0.5f, 0,0,0,1);
}

// Only visit the local Web Mercator leaves that could intersect the
// bounded shadow prism. Handle wrapped longitude at the date line.
bool tileNear(const MapGlobeSurfaceTile &tile,double lon,double lat,double reach)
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

std::vector<Vertex> receiver(const MapGlobeSurfacePreparation &surface,std::span<const qsizetype> drawnTiles,
    const MapBgfxGlobeVehicleDrawPose &pose,const LightFrame &light,double radius,
    double nearSun,int slot)
{
    std::vector<Vertex> result;
    double lon = 0, lat = 0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(pose.origin,&lon,&lat))
        return result;
    const GeoWgs84Ellipsoid::EcefPositionD &origin = surface.renderOriginEcef();
    // Subtract Earth-scale origins in double. Terrain uses this same
    // sticky origin; the receivers therefore share its camera matrix.
    const Vector offset{origin.x-pose.origin.x,origin.y-pose.origin.y,origin.z-pose.origin.z};
    const Vector normal = vectorOf(pose.vertical);
    const double reach = std::hypot(radius,radius,std::max(DownSunReachM,std::abs(nearSun)))+2.0;
    const QVector<MapGlobeSurfaceVertex> &vertices = surface.windowVertices();
    const std::function<void(Vector)> add = [&](Vector p) {
        const Vector v = light.unproject(p);
        const std::array<double,2> uv = Atlas::uv(slot,p.x,p.y,radius);
        result.push_back({float(v.x-offset.x),float(v.y-offset.y),float(v.z-offset.z),
            float(normal.x),float(normal.y),float(normal.z),float(uv[0]),float(uv[1]),0});
    };
    const QVector<MapGlobeSurfaceTile> &tiles = surface.windowTiles();
    for (qsizetype index : drawnTiles)
    {
        if (index < 0 || index >= tiles.size()) continue;
        const MapGlobeSurfaceTile &tile = tiles.at(index);
        if (tile.first_vertex < 0 || tile.vertex_count <= 0 ||
            qsizetype(tile.first_vertex)+tile.vertex_count > vertices.size() ||
            !tileNear(tile,lon,lat,reach))
            continue;
        const QVector<quint16> &indices = tile.meshIndices();
        const int end = tile.surfaceIndexCount(); // Never include tile skirts.
        if (end <= 0 || end > indices.size()) continue;
        const std::function<Vector(int)> point = [&](int index) {
            const MapGlobeSurfaceVertex &v = vertices.at(tile.first_vertex+index);
            return light.project({offset.x+double(v.x),offset.y+double(v.y),offset.z+double(v.z)});
        };
        for (int i=0;i+2<end;i+=3)
        {
            const int a=indices.at(i),b=indices.at(i+1),c=indices.at(i+2);
            if (a>=tile.vertex_count || b>=tile.vertex_count || c>=tile.vertex_count) continue;
            const MapGlobeVehicleShadowPolygon polygon = mapGlobeVehicleShadowClip({point(a),point(b),point(c)},
                radius,nearSun,-DownSunReachM);
            if (polygon.count < 3) continue;
            if (result.size()+3*(polygon.count-2) > MaxReceiverVertices)
                return {}; // No partially drawn shadow when the budget is exhausted.
            for (std::size_t k=1;k+1<polygon.count;++k) {
                add(polygon.points[0]); add(polygon.points[k]); add(polygon.points[k+1]);
            }
        }
    }
    return result;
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
        for (std::size_t i=0;i<rig->pivots.size();++i) {
            const aowis::physics::WheelCollisionShape &wheel = rig->collisionShape.wheels[i];
            const aowis::physics::WheelSuspensionGeometry suspension = aowis::physics::vehicleWheelSuspension(wheel.radius);
            const double travel = suspension.maxLength-suspension.minLength;
            radius = std::max(radius,double(rig->pivots[i].length())+
                std::hypot(wheel.radius,wheel.halfWidth)+travel);
        }
    return radius+0.75;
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

MapBgfxGlobeVehicleShadowGpu::~MapBgfxGlobeVehicleShadowGpu() { release(); }

bool MapBgfxGlobeVehicleShadowGpu::initialize()
{
    if (this->attempted) return bgfx::isValid(this->frame_buffer);
    this->attempted = true;
    this->layout.begin().add(bgfx::Attrib::Position,3,bgfx::AttribType::Float)
        .add(bgfx::Attrib::Normal,3,bgfx::AttribType::Float)
        .add(bgfx::Attrib::TexCoord5,2,bgfx::AttribType::Float)
        .add(bgfx::Attrib::TexCoord2,1,bgfx::AttribType::Float).end();
    if (this->layout.getStride()!=sizeof(Vertex)) return false;
    constexpr std::uint64_t clamp = BGFX_SAMPLER_U_CLAMP | BGFX_SAMPLER_V_CLAMP;
    const std::uint8_t black[4] = {0,0,0,112}; // 44% shadow, retain ambient terrain light.
    this->caster_pixel = bgfx::createTexture2D(1,1,false,1,bgfx::TextureFormat::RGBA8,
        clamp,bgfx::copy(black,sizeof(black)));
    if (bgfx::isValid(this->caster_pixel))
        this->atlas = bgfx::createTexture2D(Atlas::Width,Atlas::Height,false,1,bgfx::TextureFormat::RGBA8,
            BGFX_TEXTURE_RT | clamp);
    if (bgfx::isValid(this->atlas))
        this->frame_buffer = bgfx::createFrameBuffer(1,&this->atlas,false);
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
    if (bgfx::isValid(this->caster_pixel)) bgfx::destroy(this->caster_pixel);
    this->frame_buffer = BGFX_INVALID_HANDLE;
    this->atlas = BGFX_INVALID_HANDLE;
    this->caster_pixel = BGFX_INVALID_HANDLE;
    this->attempted = false;
}

unsigned MapBgfxGlobeVehicleShadowGpu::draw(bgfx::ViewId maskView,bgfx::ViewId mainView,
    const MapBgfxGlobeGpu::Input &resources,const MapBgfxGlobeVehicleGpu &vehicle,
    const MapGlobeVehicleBounds &bounds,const MapGlobeCamera &camera,
    const MapGlobeSurfacePreparation &surface,std::span<const qsizetype> drawnTiles,
    std::span<const MapBgfxGlobeVehicleDrawPose> poses)
{
    if (poses.empty() || drawnTiles.empty() || surface.windowDirty()) return 0;
    const bgfx::ProgramHandle program = resources.programs[static_cast<std::size_t>(MapBgfxGlobeProgram::Model)];
    if (!bgfx::isValid(program) || !bgfx::isValid(resources.uniforms.view_projection) ||
        !bgfx::isValid(resources.uniforms.model_light) || !bgfx::isValid(resources.albedo_sampler))
        return 0;
    const double radius = maskRadius(bounds,vehicle.wheelRig());
    if (!std::isfinite(radius) || radius <= 0.0 || radius > 20.0) return 0;
    MapGlobeCameraBasis cameraBasis;
    QMatrix4x4 cameraClip = camera.viewProjectionMatrix(&cameraBasis);
    const GeoWgs84Ellipsoid::EcefPositionD &origin = surface.renderOriginEcef();
    const Vector eye{origin.x+double(cameraBasis.eye.x()),origin.y+double(cameraBasis.eye.y()),
                     origin.z+double(cameraBasis.eye.z())};
    struct Candidate { std::size_t index; double distance; };
    std::vector<Candidate> candidates;
    for (std::size_t i=0;i<poses.size();++i) {
        const GeoWgs84Ellipsoid::EcefPositionD &p = poses[i].origin;
        const double distance = std::hypot(p.x-eye.x,p.y-eye.y,p.z-eye.z);
        if (std::isfinite(distance) && distance<=MaxCameraDistanceM)
            candidates.push_back({i,distance});
    }
    if (candidates.empty() || !initialize()) return 0;
    std::stable_sort(candidates.begin(),candidates.end(),[](const Candidate &a,const Candidate &b) {
        return a.distance<b.distance;
    });
    if (candidates.size()>Atlas::Slots) candidates.resize(Atlas::Slots);
    const bgfx::Caps *caps = bgfx::getCaps();
    if (caps != nullptr && !caps->homogeneousDepth) {
        const QMatrix4x4 correction(1,0,0,0, 0,1,0,0, 0,0,0.5f,0.5f, 0,0,0,1);
        cameraClip = correction*cameraClip;
    }
    // Same exact clipped surface as the terrain; pull its rasterized
    // depth a little toward the eye to avoid coplanar depth fighting.
    cameraClip.setRow(2,cameraClip.row(2)-DepthBias*cameraClip.row(3));
    const bool bottomLeft = caps != nullptr && caps->originBottomLeft;
    const float blackLight[4] = {0,0,1,1};
    unsigned draws = 0;
    int slot = 0;
    for (const Candidate &candidate : candidates)
    {
        if (slot>=Atlas::Slots) break;
        const MapBgfxGlobeVehicleDrawPose &pose = poses[candidate.index];
        const std::optional<LightFrame> frame = LightFrame::make(vectorOf(pose.light_ecef),vectorOf(pose.vertical));
        if (!frame) continue;
        const double nearSun = nearestCasterDepth(bounds,pose,*frame);
        const std::vector<Vertex> vertices = receiver(surface,drawnTiles,pose,*frame,radius,nearSun,slot);
        if (vertices.empty()) continue;
        const std::uint32_t count = static_cast<std::uint32_t>(vertices.size());
        if (bgfx::getAvailTransientVertexBuffer(count,this->layout)<count) break;
        if (slot==0) {
            bgfx::setViewFrameBuffer(maskView,this->frame_buffer);
            bgfx::setViewRect(maskView,0,0,Atlas::Width,Atlas::Height);
            bgfx::setViewClear(maskView,BGFX_CLEAR_COLOR,0x00000000);
            bgfx::setViewMode(maskView,bgfx::ViewMode::Sequential);
            bgfx::setViewTransform(maskView,nullptr,nullptr);
            bgfx::touch(maskView);
        }
        const unsigned casterDraws = vehicle.draw(maskView,program,resources.uniforms.view_projection,
            resources.albedo_sampler,maskMatrix(*frame,radius,slot,bottomLeft)*pose.basis,pose.wheels,
            resources.uniforms.model_light,QVector3D(0,0,1),this->caster_pixel);
        if (casterDraws==0) continue;
        draws += casterDraws;
        bgfx::TransientVertexBuffer buffer;
        bgfx::allocTransientVertexBuffer(&buffer,count,this->layout);
        std::memcpy(buffer.data,vertices.data(),vertices.size()*sizeof(Vertex));
        bgfx::setVertexBuffer(0,&buffer);
        bgfx::setUniform(resources.uniforms.view_projection,cameraClip.constData());
        bgfx::setUniform(resources.uniforms.model_light,blackLight);
        bgfx::setTexture(0,resources.albedo_sampler,this->atlas);
        bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A | BGFX_STATE_DEPTH_TEST_LEQUAL |
            BGFX_STATE_BLEND_ALPHA | BGFX_STATE_MSAA);
        bgfx::submit(mainView,program);
        ++draws;
        ++slot;
    }
    return draws;
}
