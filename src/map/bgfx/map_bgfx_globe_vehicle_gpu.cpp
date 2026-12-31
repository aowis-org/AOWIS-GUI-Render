#include "map/bgfx/map_bgfx_globe_vehicle_gpu.h"
#include "map/render/map_globe_character_eyes.h"
#include "map/render/map_globe_vehicle_wheels.h"
#include "map/render/map_globe_vehicle_color.h"
#include <array>
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

namespace {
struct Vertex { float x,y,z,nx,ny,nz,u,v,selected; };
QVector3D enu(const QVector3D &v) { return {v.x(), v.z(), v.y()}; }
QImage materialImage(const MapGlobeVehicleAsset &asset, const MapGlobeVehicleMaterial &material)
{
    QImage image;
    if (material.baseColorImage >= 0 && material.baseColorImage < asset.images.size())
        image = asset.images[material.baseColorImage].convertToFormat(QImage::Format_RGBA8888);
    if (image.isNull()) {
        image = QImage(1,1,QImage::Format_RGBA8888);
        image.fill(Qt::white);
    }
    // Bake the factor once per channel/byte, not a pow() for every pixel.
    std::array<std::array<std::uint8_t,256>,3> rgb{};
    for (int c=0; c<3; ++c)
        for (int value=0; value<256; ++value)
            rgb[c][value] = MapGlobeVehicleColor::multiplySrgb(
                static_cast<std::uint8_t>(value),material.baseColor[c]);
    for (int y=0; y<image.height(); ++y) {
        uchar *row = image.scanLine(y);
        for (int x=0; x<image.width(); ++x) {
            uchar *pixel = row + 4*x;
            for (int c=0; c<3; ++c)
                pixel[c] = rgb[c][pixel[c]];
            pixel[3] = static_cast<uchar>(std::lround(pixel[3] *
                std::clamp(material.baseColor[3],0.0f,1.0f)));
            if (material.alphaMode == QStringLiteral("OPAQUE")) pixel[3]=255;
            // Fibres keep their soft edge: the shader turns it into coverage.
            else if (material.alphaMode == QStringLiteral("MASK") && !material.fibres)
                pixel[3] = pixel[3]/255.0f >= material.alphaCutoff ? 255 : 0;
        }
    }
    return image;
}
// Skin and its thinness in one channel: up to the middle the share of skin,
// above it how thin the skin is. Thin places are skin entirely.
uchar packedSkin(int skin, int thin)
{
    const float share = std::clamp((float(skin)/255.0f-0.5f)/0.4f,0.0f,1.0f);
    const int light = int(float(thin)*0.5f*share*share*(3.0f-2.0f*share));
    return uchar(light > 0 ? 128+std::min(light,127) : skin/2);
}
// Relief, roughness and skin of a photo-textured material in one RGBA image
// (see fs_globe_vehicle.sc); null if it has neither.
QImage detailImage(const MapGlobeVehicleAsset &asset, const MapGlobeVehicleMaterial &material)
{
    const std::function<QImage(int)> source = [&](int index) {
        return index >= 0 && index < asset.images.size()
            ? asset.images[index].convertToFormat(QImage::Format_RGBA8888) : QImage();
    };
    const QImage normal = source(material.normalImage);
    QImage rough = source(material.roughnessImage);
    if (normal.isNull() && rough.isNull()) return {};
    QImage result(normal.isNull() ? rough.size() : normal.size(),QImage::Format_RGBA8888);
    if (!rough.isNull() && rough.size() != result.size())
        rough = rough.scaled(result.size(),Qt::IgnoreAspectRatio,Qt::SmoothTransformation).convertToFormat(QImage::Format_RGBA8888);
    for (int y=0; y<result.height(); ++y) {
        const uchar *const relief = normal.isNull() ? nullptr : normal.constScanLine(y);
        const uchar *const surface = rough.isNull() ? nullptr : rough.constScanLine(y);
        uchar *const row = result.scanLine(y);
        for (int x=0; x<result.width(); ++x) {
            row[4*x] = relief ? relief[4*x] : 128;
            row[4*x+1] = relief ? relief[4*x+1] : 128;
            row[4*x+2] = surface ? surface[4*x+1] : 255;
            if (material.fibres)
                row[4*x+3] = surface ? surface[4*x+3] : 255;
            else
                row[4*x+3] = surface && material.skinInRoughnessAlpha
                    ? packedSkin(surface[4*x+3],material.thinnessInRoughnessRed ? surface[4*x] : 0) : 0;
        }
    }
    return result;
}
// The image and, below photos, every smaller size of it: without them fine
// patterns flicker as soon as the figure is a few metres away.
bgfx::TextureHandle createTexture(const QImage &image, bool smaller)
{
    std::vector<uchar> pixels(image.constBits(),image.constBits()+image.sizeInBytes());
    std::size_t from = 0;
    int width = image.width(), height = image.height();
    while (smaller && (width > 1 || height > 1)) {
        const int half_width = std::max(1,width/2), half_height = std::max(1,height/2);
        const std::size_t to = pixels.size();
        pixels.resize(to+std::size_t(half_width)*std::size_t(half_height)*4);
        for (int y=0; y<half_height; ++y)
            for (int x=0; x<half_width; ++x) {
                std::array<unsigned,4> sum{};
                for (int tap=0; tap<4; ++tap) {
                    const int tx = std::min(2*x+(tap&1),width-1), ty = std::min(2*y+(tap>>1),height-1);
                    const uchar *const p = &pixels[from+4*(std::size_t(ty)*std::size_t(width)+std::size_t(tx))];
                    for (std::size_t c=0; c<4; ++c) sum[c] += p[c];
                }
                uchar *const out = &pixels[to+4*(std::size_t(y)*std::size_t(half_width)+std::size_t(x))];
                for (std::size_t c=0; c<4; ++c) out[c] = uchar((sum[c]+2)/4);
            }
        from = to;
        width = half_width;
        height = half_height;
    }
    return bgfx::createTexture2D(static_cast<uint16_t>(image.width()),static_cast<uint16_t>(image.height()),smaller,1,
        bgfx::TextureFormat::RGBA8,smaller ? BGFX_SAMPLER_MIN_ANISOTROPIC : 0,
        bgfx::copy(pixels.data(),static_cast<uint32_t>(pixels.size())));
}
bgfx::VertexLayout vertexLayout()
{
    bgfx::VertexLayout layout;
    layout.begin().add(bgfx::Attrib::Position,3,bgfx::AttribType::Float)
        .add(bgfx::Attrib::Normal,3,bgfx::AttribType::Float)
        .add(bgfx::Attrib::TexCoord5,2,bgfx::AttribType::Float)
        .add(bgfx::Attrib::TexCoord2,1,bgfx::AttribType::Float).end();
    return layout;
}
}
MapBgfxGlobeVehicleGpu::Lasting::~Lasting()
{
    if (bgfx::isValid(this->indices)) bgfx::destroy(this->indices);
    if (bgfx::isValid(this->headless_indices)) bgfx::destroy(this->headless_indices);
    if (bgfx::isValid(this->texture)) bgfx::destroy(this->texture);
    if (bgfx::isValid(this->detail)) bgfx::destroy(this->detail);
}
MapBgfxGlobeVehicleGpu::~MapBgfxGlobeVehicleGpu() { clear(); }
bool MapBgfxGlobeVehicleGpu::uploadLike(const MapBgfxGlobeVehicleGpu &other)
{
    clear();
    const bgfx::VertexLayout layout = vertexLayout();
    for (const Batch &batch : other.batches)
        if (!batch.skin) return false; // only figures
    for (const Batch &batch : other.batches) {
        this->batches.push_back(batch);
        std::vector<Vertex> vertices;
        vertices.reserve(batch.skin->size());
        for (const SkinVertex &v : *batch.skin)
            vertices.push_back({v.position[0],v.position[1],v.position[2],v.normal[0],v.normal[1],v.normal[2],v.uv[0],v.uv[1],0});
        this->batches.back().skinned_vertices = bgfx::createDynamicVertexBuffer(
            bgfx::copy(vertices.data(),static_cast<uint32_t>(vertices.size()*sizeof(Vertex))),layout);
        if (!bgfx::isValid(this->batches.back().skinned_vertices)) { clear(); return false; }
    }
    return !this->batches.empty();
}
void MapBgfxGlobeVehicleGpu::clear()
{
    for (const Batch &batch : this->batches) {
        if (bgfx::isValid(batch.vertices)) bgfx::destroy(batch.vertices);
        if (bgfx::isValid(batch.skinned_vertices)) bgfx::destroy(batch.skinned_vertices);
    }
    this->batches.clear();
    this->wheel_rig.reset();
    this->entrance_rig.reset();
}
bool MapBgfxGlobeVehicleGpu::upload(const MapGlobeVehicleAsset &asset, bool articulateSherp, bool articulateMotorbike, bool articulateBuggy)
{
    clear();
    if (articulateSherp)
    {
        this->wheel_rig = mapGlobeVehicleWheelRig(asset);
        this->entrance_rig = mapGlobeVehicleEntranceRig(asset);
    }
    else if (articulateMotorbike)
        this->wheel_rig = mapGlobeMotorbikeWheelRig(asset);
    else if (articulateBuggy)
        this->wheel_rig = mapGlobeBuggyWheelRig(asset);
    const bgfx::VertexLayout layout = vertexLayout();
    for (qsizetype i = 0; i < asset.nodes.size(); ++i) {
        const MapGlobeVehicleNode &node = asset.nodes.at(i);
        if (node.mesh < 0 || node.mesh >= asset.meshes.size()) continue;
        const QMatrix3x3 normal = node.transform.normalMatrix();
        for (const MapGlobeVehiclePrimitive &primitive : asset.meshes[node.mesh]) {
            std::vector<Vertex> vertices;
            // A skinned mesh stays indexed and keeps its rest pose here.
            // By the glTF rules its node's own transform does not count.
            const bool skinned = !primitive.joints.empty();
            std::vector<SkinVertex> skin;
            if (skinned) {
                for (qsizetype k = 0; k < primitive.vertices.size(); ++k) {
                    const MapGlobeVehicleVertex &v = primitive.vertices[k];
                    const QVector3D p = enu(v.position), n = enu(v.normal);
                    vertices.push_back({p.x(),p.y(),p.z(),n.x(),n.y(),n.z(),v.uv.x(),v.uv.y(),0});
                    skin.push_back({{p.x(),p.y(),p.z()},{n.x(),n.y(),n.z()},{v.uv.x(),v.uv.y()},
                        primitive.joints[std::size_t(k)],primitive.weights[std::size_t(k)]});
                }
                for (quint32 index : primitive.indices)
                    if (index >= vertices.size()) { clear(); return false; }
            }
            else for (quint32 index : primitive.indices) {
                if (index >= static_cast<quint64>(primitive.vertices.size())) { clear(); return false; }
                const MapGlobeVehicleVertex &v = primitive.vertices[index];
                const QVector3D p = enu(node.transform.map(v.position));
                const QVector3D n = enu(QVector3D(
                    normal(0,0)*v.normal.x()+normal(0,1)*v.normal.y()+normal(0,2)*v.normal.z(),
                    normal(1,0)*v.normal.x()+normal(1,1)*v.normal.y()+normal(1,2)*v.normal.z(),
                    normal(2,0)*v.normal.x()+normal(2,1)*v.normal.y()+normal(2,2)*v.normal.z())).normalized();
                vertices.push_back({p.x(),p.y(),p.z(),n.x(),n.y(),n.z(),v.uv.x(),v.uv.y(),0});
            }
            if (vertices.empty()) continue;
            MapGlobeVehicleMaterial material;
            if (primitive.material >= 0 && primitive.material < asset.materials.size()) material = asset.materials[primitive.material];
            const QImage image = materialImage(asset, material);
            if (image.isNull() || image.width()>65535 || image.height()>65535 ||
                image.sizeInBytes()>std::numeric_limits<uint32_t>::max() ||
                vertices.size()>std::numeric_limits<uint32_t>::max()/sizeof(Vertex)) { clear(); return false; }
            this->batches.emplace_back();
            Batch &batch = this->batches.back();
            batch.lasting = std::make_shared<Lasting>();
            if (this->wheel_rig)
            {
                batch.wheel = this->wheel_rig->nodeWheel.at(i);
                if (!this->wheel_rig->nodeSuspension.isEmpty())
                    batch.suspension = this->wheel_rig->nodeSuspension.at(i);
                if (this->wheel_rig->collisionShape.motorcycle)
                {
                    batch.steering = this->wheel_rig->nodeSteering.at(i);
                    batch.frontSuspension = this->wheel_rig->nodeFrontSuspension.at(i);
                }
            }
            if (this->entrance_rig) batch.entrance_part = this->entrance_rig->nodePart.at(i);
            batch.blend = material.alphaMode == QStringLiteral("BLEND");
            batch.material.metallic = material.metallic;
            batch.material.roughness = material.roughness;
            batch.material.emission = material.emission;
            // Our own models carry baked openness (u) and dust (v), looked up
            // in a small colour ramp (tools/vehicle-models in the GUI).
            batch.material.baked = material.baseColorImage >= 0 && image.width() <= 64 && image.height() <= 32;
            // Painted metal, as opposed to bare metal, rubber or cloth.
            if (!batch.blend && material.metallic > 0.0f && material.metallic < 0.5f && material.roughness <= 0.6f)
                batch.material.coat = material.metallic <= 0.2f ? 0.8f : 0.45f;
            const bgfx::Memory *const vertexMemory = bgfx::copy(vertices.data(),static_cast<uint32_t>(vertices.size()*sizeof(Vertex)));
            if (skinned) {
                batch.skin = std::make_shared<const std::vector<SkinVertex>>(std::move(skin));
                batch.cloth = !primitive.clothFreedom.empty() || !primitive.fibrePoint.empty();
                batch.skinned_vertices = bgfx::createDynamicVertexBuffer(vertexMemory,layout);
                batch.lasting->indices = bgfx::createIndexBuffer(bgfx::copy(primitive.indices.constData(),
                    static_cast<uint32_t>(primitive.indices.size()*sizeof(quint32))),BGFX_BUFFER_INDEX32);
                const std::vector<quint32> headless = mapGlobeIndicesWithoutHead(asset,primitive);
                batch.lasting->only_head = headless.empty();
                if (!headless.empty() && headless.size() < std::size_t(primitive.indices.size())) {
                    batch.lasting->headless_indices = bgfx::createIndexBuffer(bgfx::copy(headless.data(),
                        static_cast<uint32_t>(headless.size()*sizeof(quint32))),BGFX_BUFFER_INDEX32);
                    if (!bgfx::isValid(batch.lasting->headless_indices)) { clear(); return false; }
                }
            }
            else batch.vertices = bgfx::createVertexBuffer(vertexMemory,layout);
            batch.lasting->texture = createTexture(image,image.width() > 64 || image.height() > 32);
            const QImage detail = detailImage(asset,material);
            if (!detail.isNull() && detail.width() <= 65535 && detail.height() <= 65535) {
                batch.lasting->detail = createTexture(detail,true);
                batch.material.detailed = bgfx::isValid(batch.lasting->detail);
            }
            if (material.alphaMode == QStringLiteral("MASK"))
                batch.material.alpha_cutoff = material.fibres ? std::clamp(material.alphaCutoff,0.05f,0.95f)
                                                            : 0.5f; // the texture is already cut
            batch.material.fibres = material.fibres;
            batch.material.eye = material.eye;
            if (!(skinned ? bgfx::isValid(batch.skinned_vertices) && bgfx::isValid(batch.lasting->indices) : bgfx::isValid(batch.vertices))
                || !bgfx::isValid(batch.lasting->texture)) { clear(); return false; }
        }
    }
    return !this->batches.empty();
}
void MapBgfxGlobeVehicleGpu::pose(std::span<const QMatrix4x4> skinMatrices, std::span<const PosedVertex> cloth)
{
    // Rows of each matrix with the up and forward axes swapped on both sides.
    std::vector<std::array<float,12>> matrices;
    matrices.reserve(skinMatrices.size());
    constexpr std::array<int,4> swapped{0,2,1,3};
    for (const QMatrix4x4 &m : skinMatrices) {
        std::array<float,12> rows{};
        for (int row = 0; row < 3; ++row)
            for (int column = 0; column < 4; ++column)
                rows[std::size_t(4*row+column)] = m(swapped[std::size_t(row)],swapped[std::size_t(column)]);
        matrices.push_back(rows);
    }
    std::vector<Vertex> vertices;
    for (const Batch &batch : this->batches) {
        if (!batch.skin) continue;
        vertices.clear();
        vertices.reserve(batch.skin->size());
        if (batch.cloth && cloth.size() >= batch.skin->size()) {
            for (std::size_t i = 0; i < batch.skin->size(); ++i) {
                const QVector3D p = enu(cloth[i].position), n = enu(cloth[i].normal);
                vertices.push_back({p.x(),p.y(),p.z(),n.x(),n.y(),n.z(),(*batch.skin)[i].uv[0],(*batch.skin)[i].uv[1],0});
            }
            cloth = cloth.subspan(batch.skin->size());
            bgfx::update(batch.skinned_vertices,0,bgfx::copy(vertices.data(),static_cast<uint32_t>(vertices.size()*sizeof(Vertex))));
            continue;
        }
        for (const SkinVertex &v : *batch.skin) {
            std::array<float,12> m{};
            for (std::size_t k = 0; k < 4; ++k) {
                if (v.weights[k] <= 0.0f || v.joints[k] >= matrices.size()) continue;
                const std::array<float,12> &joint = matrices[v.joints[k]];
                for (std::size_t c = 0; c < 12; ++c) m[c] += v.weights[k]*joint[c];
            }
            const std::array<float,3> &p = v.position;
            const std::array<float,3> &n = v.normal;
            const float nx = m[0]*n[0]+m[1]*n[1]+m[2]*n[2];
            const float ny = m[4]*n[0]+m[5]*n[1]+m[6]*n[2];
            const float nz = m[8]*n[0]+m[9]*n[1]+m[10]*n[2];
            const float scale = 1.0f/std::max(1e-6f,std::sqrt(nx*nx+ny*ny+nz*nz));
            vertices.push_back({m[0]*p[0]+m[1]*p[1]+m[2]*p[2]+m[3],
                m[4]*p[0]+m[5]*p[1]+m[6]*p[2]+m[7],m[8]*p[0]+m[9]*p[1]+m[10]*p[2]+m[11],
                nx*scale,ny*scale,nz*scale,v.uv[0],v.uv[1],0});
        }
        bgfx::update(batch.skinned_vertices,0,bgfx::copy(vertices.data(),static_cast<uint32_t>(vertices.size()*sizeof(Vertex))));
    }
}
unsigned MapBgfxGlobeVehicleGpu::draw(bgfx::ViewId view, bgfx::ProgramHandle program,
    bgfx::UniformHandle viewProjection, bgfx::UniformHandle sampler, const QMatrix4x4 &clipFromVehicle,
    const aowis::physics::VehicleWheelStates *wheels, bgfx::UniformHandle modelLight, const QVector3D &lightLocal,
    bgfx::TextureHandle shadowMask, const MapGlobeEntrancePose &entrance,
    const MapBgfxGlobeVehicleLighting *lighting, const MapBgfxGlobeVehicleLighting::Scene &scene,
    bool depthOnly, bool withoutHead) const
{
    if (!bgfx::isValid(program) || !bgfx::isValid(viewProjection) || !bgfx::isValid(sampler)) return 0;
    const bool mask = bgfx::isValid(shadowMask);
    if (mask && !bgfx::isValid(modelLight)) return 0;
    const bool lit = !mask && lighting && lighting->ready();
    std::array<QMatrix4x4, 4> wheelClip, wheelPart;
    std::array<QVector3D, 4> wheelLight;
    wheelLight.fill(lightLocal);
    QMatrix4x4 steering, frontSuspension;
    const bool bike = wheels && this->wheel_rig && this->wheel_rig->collisionShape.motorcycle;
    const bool buggy = wheels && this->wheel_rig && this->wheel_rig->collisionShape.buggy;
    if (bike)
    {
        const QVector3D pivot = enu(this->wheel_rig->steeringPivot);
        steering.translate(pivot);
        steering.rotate(float((*wheels)[0].steerAngle * 180.0 / std::numbers::pi),
                        enu(this->wheel_rig->steeringAxis));
        steering.translate(-pivot);
        frontSuspension = steering;
        const std::optional<MapGlobeWheelMotion> motion = mapGlobeWheelMotion(this->wheel_rig->collisionShape.wheels[0].radius,(*wheels)[0]);
        if (motion) frontSuspension.translate(0,0,float(motion->up_m));
    }
    std::vector<QMatrix4x4> suspensionClip, suspensionPart;
    std::vector<QVector3D> suspensionLight;
    if (wheels && this->wheel_rig)
        for (const MapGlobeSuspensionPart &part : this->wheel_rig->suspensionParts)
        {
            const std::size_t wheel = std::size_t(part.wheel);
            const std::optional<MapGlobeWheelMotion> motion = mapGlobeWheelMotion(
                this->wheel_rig->collisionShape.wheels[wheel].radius, (*wheels)[wheel], buggy);
            const QMatrix4x4 local = part.transform(motion ? motion->up_m : 0.0);
            suspensionClip.push_back(clipFromVehicle * local);
            suspensionPart.push_back(local);
            suspensionLight.push_back(local.inverted().mapVector(lightLocal));
        }
    if (wheels && this->wheel_rig)
        for (std::size_t i = 0; i < this->wheel_rig->collisionShape.wheelCount(); ++i)
        {
            wheelClip[i] = clipFromVehicle;
            const std::optional<MapGlobeWheelMotion> motion = mapGlobeWheelMotion(this->wheel_rig->collisionShape.wheels[i].radius, (*wheels)[i],buggy);
            if (!motion) continue;
            const QVector3D pivot = enu(this->wheel_rig->pivots[i]);
            QMatrix4x4 local;
            if (bike && i == 0) local = steering;
            local.translate(pivot + QVector3D(0,0,float(motion->up_m)));
            if (buggy && i < 2)
                local.rotate(float((*wheels)[i].steerAngle * 180.0 / std::numbers::pi),0,0,1);
            local.rotate(float(motion->radians * 180.0 / std::numbers::pi), 1,0,0);
            local.translate(-pivot);
            wheelClip[i] = clipFromVehicle * local;
            wheelPart[i] = local;
            wheelLight[i] = local.inverted().mapVector(lightLocal);
        }
    // Geometry was uploaded in its closed world-space pose. Apply only
    // the rigid rest-to-current deltas; no buffer reuploads or scaling.
    const bool animateEntrance = this->entrance_rig && !entrance.closed();
    std::array<QMatrix4x4, MapGlobeEntrancePartCount> entranceClip, entrancePart;
    std::array<QVector3D, MapGlobeEntrancePartCount> entranceLight;
    if (animateEntrance)
    {
        const MapGlobeEntranceTransforms motion = mapGlobeEntranceTransforms(this->entrance_rig->pivots,entrance);
        for (std::size_t i=0; i<motion.size(); ++i)
        {
            const MapGlobeEntranceTransform &m = motion[i];
            const aowis::physics::Vector x = m.rotate({1,0,0});
            const aowis::physics::Vector y = m.rotate({0,1,0});
            const aowis::physics::Vector z = m.rotate({0,0,1});
            const QMatrix4x4 local(float(x.x),float(y.x),float(z.x),float(m.translation.x),
                float(x.y),float(y.y),float(z.y),float(m.translation.y),
                float(x.z),float(y.z),float(z.z),float(m.translation.z),
                0,0,0,1);
            entranceClip[i] = clipFromVehicle * local;
            entrancePart[i] = local;
            entranceLight[i] = local.inverted().mapVector(lightLocal);
        }
    }
    unsigned count=0;
    for (bool blend : {false,true}) {
        if (mask && blend) continue; // Glass is not an opaque caster.
        for (const Batch &batch : this->batches) {
            if (batch.blend != blend) continue;
            if (mask && depthOnly && batch.material.fibres) continue;
            if (withoutHead && batch.skin && batch.lasting->only_head) continue;
            if (bgfx::isValid(batch.skinned_vertices)) {
                bgfx::setVertexBuffer(0,batch.skinned_vertices);
                bgfx::setIndexBuffer(withoutHead && bgfx::isValid(batch.lasting->headless_indices)
                    ? batch.lasting->headless_indices : batch.lasting->indices);
            }
            else bgfx::setVertexBuffer(0,batch.vertices);
            const bool articulatedEntrance = animateEntrance && batch.entrance_part >= 0;
            const bool articulatedWheel = wheels && this->wheel_rig && batch.wheel >= 0;
            const bool articulatedSuspension = !suspensionClip.empty() && batch.suspension >= 0;
            const bool articulatedSteering = bike && batch.steering && !articulatedWheel;
            const QMatrix4x4 &steeringDelta = batch.frontSuspension ? frontSuspension : steering;
            const QMatrix4x4 clip = articulatedEntrance
                ? entranceClip[std::size_t(batch.entrance_part)]
                : articulatedWheel ? wheelClip[std::size_t(batch.wheel)]
                : articulatedSuspension ? suspensionClip[std::size_t(batch.suspension)]
                : articulatedSteering ? clipFromVehicle * steeringDelta : clipFromVehicle;
            bgfx::setUniform(viewProjection,clip.constData());
            if (lit)
                lighting->bind(scene, batch.material, articulatedEntrance
                    ? entrancePart[std::size_t(batch.entrance_part)]
                    : articulatedWheel ? wheelPart[std::size_t(batch.wheel)]
                    : articulatedSuspension ? suspensionPart[std::size_t(batch.suspension)]
                    : articulatedSteering ? steeringDelta : QMatrix4x4(), batch.lasting->detail);
            else if (bgfx::isValid(modelLight))
            {
                const QVector3D direction = articulatedEntrance
                    ? entranceLight[std::size_t(batch.entrance_part)]
                    : articulatedWheel ? wheelLight[std::size_t(batch.wheel)]
                    : articulatedSuspension ? suspensionLight[std::size_t(batch.suspension)]
                    : articulatedSteering ? steeringDelta.inverted().mapVector(lightLocal) : lightLocal;
                const float light[4] = {direction.x(), direction.y(), direction.z(), mask ? 2.0f : 1.0f};
                bgfx::setUniform(modelLight, light);
            }
            bgfx::setTexture(0,sampler,mask ? shadowMask : batch.lasting->texture);
            // Fine fibres are drawn in part of a pixel's samples. Their coverage must
            // not reach the alpha of the window.
            const bool coverage = lit && batch.material.fibres && batch.material.alpha_cutoff > 0.0f;
            if (mask && depthOnly)
                bgfx::setState(BGFX_STATE_DEPTH_TEST_LEQUAL | BGFX_STATE_WRITE_Z);
            else
                bgfx::setState(BGFX_STATE_WRITE_RGB | (coverage ? BGFX_STATE_BLEND_ALPHA_TO_COVERAGE : BGFX_STATE_WRITE_A) |
                (mask ? (BGFX_STATE_DEPTH_TEST_LEQUAL | BGFX_STATE_WRITE_Z)
                      : (BGFX_STATE_DEPTH_TEST_LEQUAL | BGFX_STATE_MSAA |
                (blend ? BGFX_STATE_BLEND_ALPHA : BGFX_STATE_WRITE_Z))));
            bgfx::submit(view,lit ? lighting->programHandle() : program);
            ++count;
        }
    }
    return count;
}
