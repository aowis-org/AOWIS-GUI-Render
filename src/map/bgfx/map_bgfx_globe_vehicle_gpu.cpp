#include "map/bgfx/map_bgfx_globe_vehicle_gpu.h"
#include "map/render/map_globe_character_eyes.h"
#include "map/render/map_globe_vehicle_wheels.h"
#include "map/render/map_parallel.h"
#include "map/render/map_globe_vehicle_color.h"
#include <array>
#include <atomic>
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
struct Pixels
{
    std::shared_ptr<std::vector<uchar>> bytes;
    int width = 0;
    int height = 0;
    bool smaller = false;
};
Pixels pixelsOf(const QImage &image, bool smaller)
{
    Pixels result{std::make_shared<std::vector<uchar>>(),image.width(),image.height(),smaller};
    std::vector<uchar> &pixels = *result.bytes;
    pixels.reserve(std::size_t(image.sizeInBytes())*(smaller ? 4 : 3)/3+64);
    pixels.assign(image.constBits(),image.constBits()+image.sizeInBytes());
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
    return result;
}
std::uint64_t textureFlags(const Pixels &pixels) { return pixels.smaller ? BGFX_SAMPLER_MIN_ANISOTROPIC : 0; }
// A part of the pixels for bgfx, which reads them later: they stay until then.
const bgfx::Memory *lend(const Pixels &pixels, std::size_t from, std::size_t size)
{
    return bgfx::makeRef(pixels.bytes->data()+from,static_cast<uint32_t>(size),
        [](void *, void *kept) { delete static_cast<std::shared_ptr<std::vector<uchar>> *>(kept); },
        new std::shared_ptr<std::vector<uchar>>(pixels.bytes));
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
// For vs_globe_vehicle_posed and vs_globe_model_posed.
struct RestingVertex
{
    std::array<float,3> position;
    std::array<std::int16_t,4> normal;
    std::array<float,2> uv;
    std::array<quint8,4> joints;
    std::array<std::int16_t,4> weights;
    std::array<float,3> strand;
};
static_assert(sizeof(RestingVertex) == 52);
bgfx::VertexLayout restingLayout()
{
    bgfx::VertexLayout layout;
    layout.begin().add(bgfx::Attrib::Position,3,bgfx::AttribType::Float)
        .add(bgfx::Attrib::Normal,4,bgfx::AttribType::Int16,true)
        .add(bgfx::Attrib::TexCoord5,2,bgfx::AttribType::Float)
        .add(bgfx::Attrib::TexCoord0,4,bgfx::AttribType::Uint8,true)
        .add(bgfx::Attrib::TexCoord1,4,bgfx::AttribType::Int16,true)
        .add(bgfx::Attrib::TexCoord3,3,bgfx::AttribType::Float).end();
    return layout;
}
std::int16_t normalized(float value) { return std::int16_t(std::lround(std::clamp(value,-1.0f,1.0f)*32767.0f)); }
using Rows = std::array<float,12>;
// With the up and forward axes swapped on both sides, as the vertices have them.
Rows swappedRows(const std::function<float(int, int)> &at)
{
    constexpr std::array<int,4> swapped{0,2,1,3};
    Rows rows{};
    for (int row = 0; row < 3; ++row)
        for (int column = 0; column < 4; ++column)
            rows[std::size_t(4*row+column)] = at(swapped[std::size_t(row)],swapped[std::size_t(column)]);
    return rows;
}
// Triangles of one strand after the other, the strands in an order in which every
// beginning of the list is spread evenly over all of them.
void spreadStrands(std::vector<quint32> &indices, std::size_t vertices)
{
    std::vector<quint32> strand(vertices);
    for (std::size_t i = 0; i < vertices; ++i) strand[i] = quint32(i);
    const std::function<quint32(quint32)> root = [&strand](quint32 i) {
        while (strand[i] != i) { strand[i] = strand[strand[i]]; i = strand[i]; }
        return i;
    };
    for (std::size_t i = 0; i+2 < indices.size(); i += 3)
        for (std::size_t k = 1; k < 3; ++k) {
            const quint32 a = root(indices[i]), b = root(indices[i+k]);
            strand[std::max(a,b)] = std::min(a,b);
        }
    struct Triangle { quint32 place; quint32 strand; std::size_t first; };
    std::vector<Triangle> triangles;
    triangles.reserve(indices.size()/3);
    for (std::size_t i = 0; i+2 < indices.size(); i += 3) {
        const quint32 of = root(indices[i]);
        quint32 place = of*2654435761u;
        place ^= place >> 15;
        place *= 2246822519u;
        place ^= place >> 13;
        triangles.push_back({place,of,i});
    }
    std::stable_sort(triangles.begin(),triangles.end(),[](const Triangle &a, const Triangle &b) {
        return a.place != b.place ? a.place < b.place : a.strand < b.strand;
    });
    std::vector<quint32> sorted;
    sorted.reserve(indices.size());
    for (const Triangle &one : triangles)
        sorted.insert(sorted.end(),indices.begin()+std::ptrdiff_t(one.first),indices.begin()+std::ptrdiff_t(one.first)+3);
    indices = std::move(sorted);
}
}
// A batch without its graphics resources, and what they are made of.
struct MapBgfxGlobeVehicleGpu::Prepared
{
    struct Part
    {
        Batch batch;
        std::vector<Vertex> vertices;
        std::vector<quint32> indices;
        std::vector<quint32> headless;
        Pixels texture;
        Pixels detail;
        bool failed = false;
    };
    // Where the upload is: a part, one of its images, a size of that and a row.
    std::vector<Part> parts;
    std::size_t part = 0;
    int image = 0;
    bool begun = false;
    std::size_t level_start = 0;
    int level = 0;
    int row = 0;
    std::size_t bytes = 0;
    std::size_t uploaded = 0;
    int joints = 0;
    std::size_t fibre_points = 0;
};
void MapBgfxGlobeVehicleGpu::PreparedDeleter::operator()(Prepared *prepared) const { delete prepared; }
MapBgfxGlobeVehicleGpu::Lasting::~Lasting()
{
    if (bgfx::isValid(this->indices)) bgfx::destroy(this->indices);
    if (bgfx::isValid(this->headless_indices)) bgfx::destroy(this->headless_indices);
    if (bgfx::isValid(this->texture)) bgfx::destroy(this->texture);
    if (bgfx::isValid(this->detail)) bgfx::destroy(this->detail);
    if (bgfx::isValid(this->resting)) bgfx::destroy(this->resting);
}
MapBgfxGlobeVehicleGpu::~MapBgfxGlobeVehicleGpu() { clear(); }
bool MapBgfxGlobeVehicleGpu::uploadLike(const MapBgfxGlobeVehicleGpu &other, const MapGlobeFigureOutfit &outfit)
{
    clear();
    const bgfx::VertexLayout layout = vertexLayout();
    for (const Batch &batch : other.batches)
        if (!batch.skin) return false; // only figures
    this->posing = other.posing;
    this->joints = other.joints;
    this->fibre_points = other.fibre_points;
    for (const Batch &batch : other.batches) {
        if (outfit.without.contains(batch.asset_material)) continue;
        this->batches.push_back(batch);
        const std::map<int,QVector3D>::const_iterator color = outfit.colors.find(batch.asset_material);
        this->batches.back().material.recolored = color != outfit.colors.end();
        if (color != outfit.colors.end()) this->batches.back().material.color = color->second/batch.mean_luminance;
        this->batches.back().skinned_vertices = BGFX_INVALID_HANDLE;
        this->batches.back().simulated = false;
        if (!createSkinned(this->batches.back(),layout)) { clear(); return false; }
    }
    return !this->batches.empty();
}
// Vertices that are sent in every frame, and where the matrices go instead.
bool MapBgfxGlobeVehicleGpu::createSkinned(Batch &batch, const bgfx::VertexLayout &layout)
{
    const bool by_card = bgfx::isValid(batch.lasting->resting);
    if (by_card && !bgfx::isValid(this->matrices)) {
        this->matrix_rows = int((std::size_t(this->joints)+this->fibre_points+MapBgfxFigurePosing::MatricesPerRow-1)
            /MapBgfxFigurePosing::MatricesPerRow);
        this->matrices = bgfx::createTexture2D(std::uint16_t(MapBgfxFigurePosing::MatricesPerRow*MapBgfxFigurePosing::TexelsPerMatrix),
            std::uint16_t(this->matrix_rows),false,1,bgfx::TextureFormat::RGBA32F,
            BGFX_SAMPLER_POINT | BGFX_SAMPLER_U_CLAMP | BGFX_SAMPLER_V_CLAMP);
        if (!bgfx::isValid(this->matrices)) return false;
    }
    if (by_card && (!batch.cloth || batch.strands)) return true;
    std::vector<Vertex> vertices;
    vertices.reserve(batch.skin->size());
    for (const SkinVertex &v : *batch.skin)
        vertices.push_back({v.position[0],v.position[1],v.position[2],v.normal[0],v.normal[1],v.normal[2],v.uv[0],v.uv[1],0});
    batch.skinned_vertices = bgfx::createDynamicVertexBuffer(
        bgfx::copy(vertices.data(),static_cast<uint32_t>(vertices.size()*sizeof(Vertex))),layout);
    return bgfx::isValid(batch.skinned_vertices);
}
void MapBgfxGlobeVehicleGpu::clear()
{
    for (const Batch &batch : this->batches) {
        if (bgfx::isValid(batch.vertices)) bgfx::destroy(batch.vertices);
        if (bgfx::isValid(batch.skinned_vertices)) bgfx::destroy(batch.skinned_vertices);
    }
    this->batches.clear();
    if (bgfx::isValid(this->matrices)) bgfx::destroy(this->matrices);
    this->matrices = BGFX_INVALID_HANDLE;
    this->bent.clear();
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
    const PreparedPointer prepared = prepare(asset,this->wheel_rig ? &*this->wheel_rig : nullptr,
        this->entrance_rig ? &*this->entrance_rig : nullptr,{},nullptr);
    if (!prepared || uploadPart(*prepared,std::numeric_limits<std::size_t>::max()) != Upload::Done) { clear(); return false; }
    return true;
}
MapBgfxGlobeVehicleGpu::PreparedPointer MapBgfxGlobeVehicleGpu::prepareFigure(MapGlobeVehicleAsset &asset,
    const std::function<bool(double)> &progress)
{
    QImage *const images = asset.images.data();
    PreparedPointer result = prepare(asset,nullptr,nullptr,progress,images);
    asset.images.clear();
    return result;
}
MapBgfxGlobeVehicleGpu::PreparedPointer MapBgfxGlobeVehicleGpu::prepare(const MapGlobeVehicleAsset &asset,
    const MapGlobeVehicleWheelRig *wheels, const MapGlobeVehicleEntranceRig *entrance,
    const std::function<bool(double)> &progress, QImage *release)
{
    PreparedPointer result(new Prepared);
    result->joints = int(asset.skin.nodes.size());
    result->fibre_points = asset.skin.fibres.size();
    // Points of the middle lines that begin and end one.
    std::vector<bool> begins(result->fibre_points,false), ends(result->fibre_points,false);
    std::size_t line = 0;
    for (quint32 length : asset.skin.fibreLengths) {
        if (length == 0 || line+length > result->fibre_points) break;
        begins[line] = true;
        line += length;
        ends[line-1] = true;
    }
    std::vector<MapGlobeVehicleMaterial> materials;
    for (qsizetype i = 0; i < asset.nodes.size(); ++i) {
        const MapGlobeVehicleNode &node = asset.nodes.at(i);
        if (node.mesh < 0 || node.mesh >= asset.meshes.size()) continue;
        const QMatrix3x3 normal = node.transform.normalMatrix();
        for (const MapGlobeVehiclePrimitive &primitive : asset.meshes[node.mesh]) {
            Prepared::Part part;
            std::vector<Vertex> &vertices = part.vertices;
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
                    const float along = primitive.fibrePoint.empty() ? -1.0f : primitive.fibrePoint[std::size_t(k)];
                    if (along >= 0.0f && result->fibre_points > 0) {
                        const std::size_t nearest = std::min(result->fibre_points-1,std::size_t(std::lround(along)));
                        skin.back().strand = {along,begins[nearest] ? 0.0f : 1.0f,ends[nearest] ? 0.0f : 1.0f};
                    }
                }
                for (quint32 index : primitive.indices)
                    if (index >= vertices.size()) return {};
            }
            else for (quint32 index : primitive.indices) {
                if (index >= static_cast<quint64>(primitive.vertices.size())) return {};
                const MapGlobeVehicleVertex &v = primitive.vertices[index];
                const QVector3D p = enu(node.transform.map(v.position));
                const QVector3D n = enu(QVector3D(
                    normal(0,0)*v.normal.x()+normal(0,1)*v.normal.y()+normal(0,2)*v.normal.z(),
                    normal(1,0)*v.normal.x()+normal(1,1)*v.normal.y()+normal(1,2)*v.normal.z(),
                    normal(2,0)*v.normal.x()+normal(2,1)*v.normal.y()+normal(2,2)*v.normal.z())).normalized();
                vertices.push_back({p.x(),p.y(),p.z(),n.x(),n.y(),n.z(),v.uv.x(),v.uv.y(),0});
            }
            if (vertices.empty()) continue;
            if (vertices.size()>std::numeric_limits<uint32_t>::max()/sizeof(Vertex)) return {};
            MapGlobeVehicleMaterial material;
            if (primitive.material >= 0 && primitive.material < asset.materials.size()) material = asset.materials[primitive.material];
            Batch &batch = part.batch;
            batch.asset_material = primitive.material;
            if (wheels)
            {
                batch.wheel = wheels->nodeWheel.at(i);
                if (!wheels->nodeSuspension.isEmpty())
                    batch.suspension = wheels->nodeSuspension.at(i);
                if (wheels->collisionShape.motorcycle)
                {
                    batch.steering = wheels->nodeSteering.at(i);
                    batch.frontSuspension = wheels->nodeFrontSuspension.at(i);
                }
            }
            if (entrance) batch.entrance_part = entrance->nodePart.at(i);
            batch.blend = material.alphaMode == QStringLiteral("BLEND");
            batch.material.metallic = material.metallic;
            batch.material.roughness = material.roughness;
            batch.material.emission = material.emission;
            batch.material.film = material.film;
            // Painted metal, as opposed to bare metal, rubber or cloth.
            if (!batch.blend && material.metallic > 0.0f && material.metallic < 0.5f && material.roughness <= 0.6f)
                batch.material.coat = material.metallic <= 0.2f ? 0.8f : 0.45f;
            if (material.alphaMode == QStringLiteral("MASK"))
                batch.material.alpha_cutoff = material.fibres ? std::clamp(material.alphaCutoff,0.05f,0.95f)
                                                            : 0.5f; // the texture is already cut
            batch.material.fibres = material.fibres;
            batch.material.eye = material.eye;
            if (skinned) {
                batch.skin = std::make_shared<const std::vector<SkinVertex>>(std::move(skin));
                batch.cloth = !primitive.clothFreedom.empty() || !primitive.fibrePoint.empty();
                batch.strands = !primitive.fibrePoint.empty();
                part.indices.assign(primitive.indices.cbegin(),primitive.indices.cend());
                part.headless = mapGlobeIndicesWithoutHead(asset,primitive);
                if (batch.strands && material.fibres) spreadStrands(part.indices,std::size_t(primitive.vertices.size()));
            }
            result->parts.push_back(std::move(part));
            materials.push_back(material);
        }
    }
    // The images, each given back after its last use.
    std::vector<std::atomic<int>> uses(std::size_t(asset.images.size()));
    const std::function<void(int, int)> count = [&uses](int image, int change) {
        if (image >= 0 && std::size_t(image) < uses.size()) uses[std::size_t(image)] += change;
    };
    for (const MapGlobeVehicleMaterial &material : materials)
        for (int image : {material.baseColorImage,material.normalImage,material.roughnessImage}) count(image,1);
    std::atomic<std::size_t> finished{0};
    std::atomic<bool> wanted{true};
    mapForEachInParallel(result->parts.size(),[&](std::size_t i) {
        if (!wanted) return;
        Prepared::Part &part = result->parts[i];
        const MapGlobeVehicleMaterial &material = materials[i];
        const QImage image = materialImage(asset,material);
        if (image.isNull() || image.width()>65535 || image.height()>65535 ||
            image.sizeInBytes()>std::numeric_limits<uint32_t>::max()/2) { part.failed = true; return; }
        if (part.batch.skin) part.batch.mean_luminance = mapGlobeMeanLuminance(image);
        // Our own models carry baked openness (u) and dust (v), looked up
        // in a small colour ramp (tools/vehicle-models in the GUI).
        part.batch.material.baked = material.baseColorImage >= 0 && image.width() <= 64 && image.height() <= 32;
        part.texture = pixelsOf(image,image.width() > 64 || image.height() > 32);
        const QImage detail = detailImage(asset,material);
        if (!detail.isNull() && detail.width() <= 65535 && detail.height() <= 65535) part.detail = pixelsOf(detail,true);
        if (release)
            for (int used : {material.baseColorImage,material.normalImage,material.roughnessImage})
                if (used >= 0 && std::size_t(used) < uses.size() && --uses[std::size_t(used)] == 0) release[used] = QImage();
        if (progress && !progress(double(++finished)/double(result->parts.size()))) wanted = false;
    });
    if (!wanted || result->parts.empty()) return {};
    for (const Prepared::Part &part : result->parts) {
        if (part.failed) return {};
        result->bytes += part.texture.bytes->size()+(part.detail.bytes ? part.detail.bytes->size() : 0)
            +part.vertices.size()*sizeof(Vertex)+(part.indices.size()+part.headless.size())*sizeof(quint32);
    }
    return result;
}
double MapBgfxGlobeVehicleGpu::uploadedShare(const Prepared &prepared)
{
    return prepared.bytes == 0 ? 1.0 : std::min(1.0,double(prepared.uploaded)/double(prepared.bytes));
}
MapBgfxGlobeVehicleGpu::Upload MapBgfxGlobeVehicleGpu::uploadPart(Prepared &prepared, std::size_t most_bytes)
{
    // Images up to this size go at once.
    constexpr std::size_t small = 3u << 20;
    const bgfx::VertexLayout layout = vertexLayout();
    const std::size_t before = prepared.uploaded;
    const std::function<Upload()> fail = [this]() { clear(); return Upload::Failed; };
    while (prepared.part < prepared.parts.size()) {
        if (prepared.uploaded-before >= most_bytes) return Upload::Continues;
        Prepared::Part &part = prepared.parts[prepared.part];
        if (!prepared.begun) {
            this->batches.push_back(part.batch);
            Batch &batch = this->batches.back();
            batch.lasting = std::make_shared<Lasting>();
            if (batch.skin) {
                this->joints = prepared.joints;
                this->fibre_points = prepared.fibre_points;
                if (this->posing && this->posing->ready() && prepared.joints > 0) {
                    std::vector<RestingVertex> resting;
                    resting.reserve(batch.skin->size());
                    for (const SkinVertex &v : *batch.skin) {
                        RestingVertex one{v.position,{normalized(v.normal[0]),normalized(v.normal[1]),normalized(v.normal[2]),0},v.uv,{},{},v.strand};
                        for (std::size_t k = 0; k < 4; ++k)
                            if (v.weights[k] > 0.0f && int(v.joints[k]) < prepared.joints) {
                                one.joints[k] = v.joints[k];
                                one.weights[k] = normalized(v.weights[k]);
                            }
                        resting.push_back(one);
                    }
                    batch.lasting->resting = bgfx::createVertexBuffer(
                        bgfx::copy(resting.data(),static_cast<uint32_t>(resting.size()*sizeof(RestingVertex))),restingLayout());
                    if (!bgfx::isValid(batch.lasting->resting)) return fail();
                }
                if (!createSkinned(batch,layout)) return fail();
                batch.lasting->index_count = quint32(part.indices.size());
                batch.lasting->indices = bgfx::createIndexBuffer(bgfx::copy(part.indices.data(),
                    static_cast<uint32_t>(part.indices.size()*sizeof(quint32))),BGFX_BUFFER_INDEX32);
                batch.lasting->only_head = part.headless.empty();
                if (!part.headless.empty() && part.headless.size() < part.indices.size()) {
                    batch.lasting->headless_indices = bgfx::createIndexBuffer(bgfx::copy(part.headless.data(),
                        static_cast<uint32_t>(part.headless.size()*sizeof(quint32))),BGFX_BUFFER_INDEX32);
                    if (!bgfx::isValid(batch.lasting->headless_indices)) return fail();
                }
            }
            else batch.vertices = bgfx::createVertexBuffer(
                bgfx::copy(part.vertices.data(),static_cast<uint32_t>(part.vertices.size()*sizeof(Vertex))),layout);
            if (!(batch.skin ? bgfx::isValid(batch.lasting->indices) : bgfx::isValid(batch.vertices)))
                return fail();
            prepared.uploaded += part.vertices.size()*sizeof(Vertex)+(part.indices.size()+part.headless.size())*sizeof(quint32);
            prepared.begun = true;
            prepared.image = 0;
            continue;
        }
        Batch &batch = this->batches.back();
        Pixels &pixels = prepared.image == 0 ? part.texture : part.detail;
        bgfx::TextureHandle &texture = prepared.image == 0 ? batch.lasting->texture : batch.lasting->detail;
        bool complete = !pixels.bytes;
        if (!complete && !bgfx::isValid(texture)) {
            const std::size_t size = pixels.bytes->size();
            const bool whole = size <= small || size <= most_bytes-(prepared.uploaded-before);
            texture = whole
                ? bgfx::createTexture2D(static_cast<uint16_t>(pixels.width),static_cast<uint16_t>(pixels.height),pixels.smaller,1,
                      bgfx::TextureFormat::RGBA8,textureFlags(pixels),lend(pixels,0,size))
                : bgfx::createTexture2D(static_cast<uint16_t>(pixels.width),static_cast<uint16_t>(pixels.height),pixels.smaller,1,
                      bgfx::TextureFormat::RGBA8,textureFlags(pixels));
            if (!bgfx::isValid(texture)) {
                if (prepared.image == 0) return fail();
                complete = true; // it does without relief
                prepared.uploaded += size;
            }
            else if (whole) {
                complete = true;
                prepared.uploaded += size;
            }
            prepared.level = prepared.row = 0;
            prepared.level_start = 0;
        }
        else if (!complete) {
            // Some rows of one of its sizes.
            const int width = std::max(1,pixels.width >> prepared.level), height = std::max(1,pixels.height >> prepared.level);
            const std::size_t row_bytes = std::size_t(width)*4, left = most_bytes-(prepared.uploaded-before);
            const int rows = int(std::min(std::size_t(height-prepared.row),std::max<std::size_t>(1,left/row_bytes)));
            bgfx::updateTexture2D(texture,0,static_cast<uint8_t>(prepared.level),0,static_cast<uint16_t>(prepared.row),
                static_cast<uint16_t>(width),static_cast<uint16_t>(rows),
                lend(pixels,prepared.level_start+std::size_t(prepared.row)*row_bytes,std::size_t(rows)*row_bytes));
            prepared.uploaded += std::size_t(rows)*row_bytes;
            prepared.row += rows;
            if (prepared.row == height) {
                prepared.level_start += std::size_t(height)*row_bytes;
                prepared.row = 0;
                ++prepared.level;
                complete = prepared.level_start >= pixels.bytes->size();
            }
        }
        if (!complete) continue;
        if (prepared.image == 0) { prepared.image = 1; pixels = {}; continue; }
        batch.material.detailed = bgfx::isValid(batch.lasting->detail);
        part = {};
        prepared.begun = false;
        ++prepared.part;
    }
    return this->batches.empty() ? Upload::Failed : Upload::Done;
}
void MapBgfxGlobeVehicleGpu::sendMatrices(std::span<const QMatrix4x4> skinMatrices)
{
    std::vector<Rows> rows(std::size_t(this->matrix_rows*MapBgfxFigurePosing::MatricesPerRow));
    for (std::size_t i = 0; i < std::min(skinMatrices.size(),std::size_t(this->joints)); ++i) {
        const QMatrix4x4 &m = skinMatrices[i];
        rows[i] = swappedRows([&m](int row, int column) { return m(row,column); });
    }
    std::copy(this->bent.begin(),this->bent.end(),rows.begin()+this->joints);
    bgfx::updateTexture2D(this->matrices,0,0,0,0,std::uint16_t(MapBgfxFigurePosing::MatricesPerRow*MapBgfxFigurePosing::TexelsPerMatrix),
        std::uint16_t(this->matrix_rows),bgfx::copy(rows.data(),static_cast<uint32_t>(rows.size()*sizeof(Rows))));
}
void MapBgfxGlobeVehicleGpu::poseAgain(std::span<const QMatrix4x4> skinMatrices)
{
    if (posedByCard()) sendMatrices(skinMatrices);
}
void MapBgfxGlobeVehicleGpu::pose(std::span<const QMatrix4x4> skinMatrices, std::span<const PosedVertex> cloth, std::span<const Bend> bends)
{
    std::vector<Vertex> vertices;
    if (posedByCard()) {
        this->bent.clear();
        if (bends.size() == this->fibre_points)
            for (const Bend &bend : bends)
                this->bent.push_back(swappedRows([&bend](int row, int column) { return bend[std::size_t(4*row+column)]; }));
        sendMatrices(skinMatrices);
        for (Batch &batch : this->batches) {
            if (!batch.cloth) continue;
            batch.simulated = cloth.size() >= batch.skin->size();
            if (!batch.simulated) continue;
            if (!batch.strands) {
                vertices.clear();
                vertices.reserve(batch.skin->size());
                for (std::size_t i = 0; i < batch.skin->size(); ++i) {
                    const QVector3D p = enu(cloth[i].position), n = enu(cloth[i].normal);
                    vertices.push_back({p.x(),p.y(),p.z(),n.x(),n.y(),n.z(),(*batch.skin)[i].uv[0],(*batch.skin)[i].uv[1],0});
                }
                bgfx::update(batch.skinned_vertices,0,bgfx::copy(vertices.data(),static_cast<uint32_t>(vertices.size()*sizeof(Vertex))));
            }
            cloth = cloth.subspan(batch.skin->size());
        }
        return;
    }
    std::vector<Rows> matrices;
    matrices.reserve(skinMatrices.size());
    for (const QMatrix4x4 &m : skinMatrices)
        matrices.push_back(swappedRows([&m](int row, int column) { return m(row,column); }));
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
            const bool by_card = batch.skin && bgfx::isValid(this->matrices) && (!batch.simulated || batch.strands);
            if (batch.skin) {
                if (by_card) {
                    bgfx::setVertexBuffer(0,batch.lasting->resting);
                    this->posing->bind(this->matrices,this->joints,!this->bent.empty());
                }
                else bgfx::setVertexBuffer(0,batch.skinned_vertices);
                if (withoutHead && bgfx::isValid(batch.lasting->headless_indices))
                    bgfx::setIndexBuffer(batch.lasting->headless_indices);
                else if (batch.strands && batch.material.fibres && this->fibre_share < 1.0f)
                    bgfx::setIndexBuffer(batch.lasting->indices,0,
                        std::max(3u,quint32(std::max(0.0f,this->fibre_share)*float(batch.lasting->index_count/3))*3u));
                else bgfx::setIndexBuffer(batch.lasting->indices);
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
            bgfx::submit(view,by_card ? (lit ? this->posing->litProgram() : this->posing->plainProgram())
                                      : lit ? lighting->programHandle() : program);
            ++count;
        }
    }
    return count;
}
