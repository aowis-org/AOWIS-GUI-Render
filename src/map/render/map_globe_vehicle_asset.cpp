#include "map/render/map_globe_vehicle_asset.h"
#include "map/render/map_parallel.h"
#include <algorithm>
#include <atomic>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QQuaternion>
#include <QtEndian>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace {
quint32 u32(const char *p) { return qFromLittleEndian<quint32>(p); }
float f32(const char *p) { quint32 bits = u32(p); float v; std::memcpy(&v,&bits,4); return v; }
struct Access { const char *data = nullptr; qsizetype count = 0; qsizetype stride = 0; int component = 0; };
}

bool mapGlobeLoadVehicleAsset(const QString &path, MapGlobeVehicleAsset &asset, QString &error)
{
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) { error = file.errorString(); return false; }
    return mapGlobeLoadVehicleAsset(file.readAll(), asset, error);
}

bool mapGlobeLoadVehicleAsset(const QByteArray &bytes, MapGlobeVehicleAsset &asset, QString &error,
                              const std::function<bool(double)> &progress)
{
    const std::function<bool(const QString &)> fail = [&](const QString &message) { error = message; return false; };
    if (bytes.size() < 12 || u32(bytes.constData()) != 0x46546c67 || u32(bytes.constData()+4) != 2 || u32(bytes.constData()+8) != quint64(bytes.size())) return fail(QStringLiteral("Invalid GLB header"));
    QByteArray json, bin;
    for (qsizetype p = 12; p < bytes.size();) {
        if (bytes.size()-p < 8) return fail(QStringLiteral("Truncated GLB chunk"));
        const quint32 n = u32(bytes.constData()+p), type = u32(bytes.constData()+p+4); p += 8;
        if (n > quint64(bytes.size()-p)) return fail(QStringLiteral("Truncated GLB payload"));
        if (type == 0x4e4f534a) json = bytes.mid(p,n);
        if (type == 0x004e4942) bin = bytes.mid(p,n);
        p += n;
    }
    const QJsonDocument doc = QJsonDocument::fromJson(json);
    if (!doc.isObject()) return fail(QStringLiteral("Invalid GLB JSON"));
    const QJsonObject root = doc.object();
    if (!root.value("extensionsRequired").toArray().isEmpty()) return fail(QStringLiteral("Unsupported required glTF extension"));
    const QJsonArray views = root.value("bufferViews").toArray(), accessors = root.value("accessors").toArray();
    const std::function<bool(int, qsizetype &, qsizetype &)> view = [&](int i, qsizetype &offset, qsizetype &length) {
        if (i < 0 || i >= views.size()) return false;
        const QJsonObject v = views.at(i).toObject();
        offset = v.value("byteOffset").toInt(0); length = v.value("byteLength").toInt(-1);
        return v.value("buffer").toInt(-1)==0 && offset>=0 && length>=0 && offset<=bin.size() && length<=bin.size()-offset;
    };
    const std::function<bool(int, const QString &, Access &)> access = [&](int i, const QString &type, Access &a) {
        if (i<0 || i>=accessors.size()) return false;
        const QJsonObject o = accessors.at(i).toObject();
        if (o.contains("sparse") || o.value("type").toString()!=type || o.value("normalized").toBool()) return false;
        const int vi=o.value("bufferView").toInt(-1); qsizetype offset,length;
        if (!view(vi,offset,length)) return false;
        a.component=o.value("componentType").toInt();
        const int size=a.component==5126 || a.component==5125 ? 4 : a.component==5123 ? 2 : a.component==5121 ? 1 : 0;
        if (!size) return false;
        const int width=size*(type==QStringLiteral("MAT4")?16:type==QStringLiteral("VEC4")?4:type==QStringLiteral("VEC3")?3:type==QStringLiteral("VEC2")?2:1);
        a.stride=views.at(vi).toObject().value("byteStride").toInt(width);
        a.count=o.value("count").toInt(-1); const qsizetype start=o.value("byteOffset").toInt(0);
        if (a.count<=0 || a.stride<width || start<0 || start>length || length-start<width || a.count-1>(length-start-width)/a.stride) return false;
        a.data=bin.constData()+offset+start; return true;
    };
    MapGlobeVehicleAsset result;
    std::vector<std::pair<qsizetype,qsizetype>> places;
    qsizetype encoded=0;
    for (const QJsonValue &item : root.value("images").toArray()) {
        qsizetype offset,length;
        if (!view(item.toObject().value("bufferView").toInt(-1),offset,length)) return fail(QStringLiteral("Unsupported image storage"));
        places.emplace_back(offset,length);
        encoded+=length;
    }
    // Decoding them takes nearly all of the time.
    std::vector<QImage> images(places.size());
    std::atomic<qsizetype> decoded{0};
    std::atomic<bool> wanted{true};
    mapForEachInParallel(places.size(),[&](std::size_t i) {
        if (!wanted) return;
        images[i]=QImage::fromData(QByteArrayView(bin.constData()+places[i].first,places[i].second));
        if (images[i].isNull() || (progress && !progress(double(decoded+=places[i].second)/double(encoded)))) wanted=false;
    });
    for (const QImage &image : images) {
        if (image.isNull()) return fail(QStringLiteral("Cannot decode vehicle image, or no longer wanted"));
        result.images.append(image);
    }
    if (!wanted) return fail(QStringLiteral("No longer wanted"));
    const QJsonArray textures=root.value("textures").toArray();
    for (const QJsonValue &item : root.value("materials").toArray()) {
        const QJsonObject m=item.toObject(), p=m.value("pbrMetallicRoughness").toObject();
        MapGlobeVehicleMaterial material;
        const QJsonArray c=p.value("baseColorFactor").toArray();
        if (c.size()==4) material.baseColor=QVector4D(c.at(0).toDouble(),c.at(1).toDouble(),c.at(2).toDouble(),c.at(3).toDouble());
        for (const std::pair<QJsonValue, int *> &use : std::initializer_list<std::pair<QJsonValue, int *>>{
                 {p.value("baseColorTexture"), &material.baseColorImage},
                 {p.value("metallicRoughnessTexture"), &material.roughnessImage},
                 {m.value("normalTexture"), &material.normalImage}}) {
            const int t=use.first.toObject().value("index").toInt(-1);
            if (t<0) continue;
            if (t>=textures.size()) return fail(QStringLiteral("Invalid texture index"));
            *use.second=textures.at(t).toObject().value("source").toInt(-1);
            if (*use.second<0 || *use.second>=result.images.size()) return fail(QStringLiteral("Invalid image index"));
        }
        material.skinInRoughnessAlpha=material.roughnessImage>=0
            && m.value("extras").toObject().value("skinInRoughnessAlpha").toBool();
        material.thinnessInRoughnessRed=material.skinInRoughnessAlpha
            && m.value("extras").toObject().value("thinnessInRoughnessRed").toBool();
        material.name=m.value("name").toString();
        material.fibres=m.value("extras").toObject().value("fibres").toBool();
        const double iris=m.value("extras").toObject().value("eye").toObject().value("iris").toDouble();
        if (iris>0.01 && iris<0.5) material.eye=float(iris);
        else if (m.value("extras").toObject().value("eyeShade").toBool()) material.eye=-1.0f;
        material.alphaMode=m.value("alphaMode").toString(QStringLiteral("OPAQUE")); material.alphaCutoff=m.value("alphaCutoff").toDouble(0.5); material.doubleSided=m.value("doubleSided").toBool();
        material.metallic=std::clamp(float(p.value("metallicFactor").toDouble(1.0)),0.0f,1.0f);
        material.roughness=std::clamp(float(p.value("roughnessFactor").toDouble(1.0)),0.0f,1.0f);
        const QJsonArray emissive=m.value("emissiveFactor").toArray();
        if (emissive.size()==3) material.emission=QVector3D(emissive.at(0).toDouble(),emissive.at(1).toDouble(),emissive.at(2).toDouble());
        const QJsonObject film=m.value("extensions").toObject().value("KHR_materials_iridescence").toObject();
        material.film=QVector4D(std::clamp(float(film.value("iridescenceFactor").toDouble(0.0)),0.0f,1.0f),
                                std::clamp(float(film.value("iridescenceThicknessMinimum").toDouble(100.0)),0.0f,2000.0f),
                                std::clamp(float(film.value("iridescenceThicknessMaximum").toDouble(400.0)),0.0f,2000.0f),
                                std::clamp(float(film.value("iridescenceIor").toDouble(1.3)),1.0f,3.0f));
        result.materials.append(material);
    }
    for (const QJsonValue &mesh : root.value("meshes").toArray()) {
        QVector<MapGlobeVehiclePrimitive> primitives;
        for (const QJsonValue &item : mesh.toObject().value("primitives").toArray()) {
            const QJsonObject p=item.toObject(), attrs=p.value("attributes").toObject(); Access pos,norm,uv,idx;
            if(p.value("mode").toInt(4)!=4 || !access(attrs.value("POSITION").toInt(-1),QStringLiteral("VEC3"),pos) || pos.component!=5126) return fail(QStringLiteral("Unsupported position accessor or primitive"));
            if(!access(attrs.value("NORMAL").toInt(-1),QStringLiteral("VEC3"),norm) || norm.component!=5126 || norm.count!=pos.count) return fail(QStringLiteral("Invalid normals"));
            const bool hasUv=attrs.contains("TEXCOORD_0");
            if(hasUv && (!access(attrs.value("TEXCOORD_0").toInt(-1),QStringLiteral("VEC2"),uv) || uv.component!=5126 || uv.count!=pos.count)) return fail(QStringLiteral("Invalid UVs"));
            MapGlobeVehiclePrimitive primitive; primitive.material=p.value("material").toInt(-1);
            if(primitive.material < -1 || primitive.material>=result.materials.size()) return fail(QStringLiteral("Invalid material index"));
            for(qsizetype i=0;i<pos.count;++i) {
                const char *v=pos.data+i*pos.stride, *n=norm.data+i*norm.stride;
                MapGlobeVehicleVertex vertex{QVector3D(f32(v),f32(v+4),f32(v+8)),QVector3D(f32(n),f32(n+4),f32(n+8)),{}};
                if(hasUv) { const char *u=uv.data+i*uv.stride; vertex.uv=QVector2D(f32(u),f32(u+4)); }
                bool (*const finite3)(const QVector3D &) = [](const QVector3D &value) {
                    return std::isfinite(value.x()) && std::isfinite(value.y()) && std::isfinite(value.z());
                };
                if (!finite3(vertex.position) || !finite3(vertex.normal)
                    || !std::isfinite(vertex.uv.x()) || !std::isfinite(vertex.uv.y()))
                    return fail(QStringLiteral("Non-finite vehicle vertex"));
                primitive.vertices.append(vertex);
            }
            if (attrs.contains("JOINTS_0")) {
                Access joint, weight;
                if (!access(attrs.value("JOINTS_0").toInt(-1),QStringLiteral("VEC4"),joint) || joint.component!=5121 || joint.count!=pos.count
                    || !access(attrs.value("WEIGHTS_0").toInt(-1),QStringLiteral("VEC4"),weight) || weight.component!=5126 || weight.count!=pos.count)
                    return fail(QStringLiteral("Unsupported skin weights"));
                for (qsizetype i=0;i<pos.count;++i) {
                    std::array<quint8,4> joint_slots{};
                    std::array<float,4> shares{};
                    float total = 0;
                    for (int k=0;k<4;++k) {
                        joint_slots[std::size_t(k)] = quint8(joint.data[i*joint.stride+k]);
                        shares[std::size_t(k)] = f32(weight.data+i*weight.stride+4*k);
                        total += shares[std::size_t(k)];
                    }
                    if (!(total > 0.5f && total < 2.0f)) return fail(QStringLiteral("Invalid skin weights"));
                    for (float &share : shares) share /= total;
                    primitive.joints.push_back(joint_slots);
                    primitive.weights.push_back(shares);
                }
            }
            if (attrs.contains("_CLOTH_FREEDOM")) {
                Access freedom;
                if (primitive.joints.empty() || !access(attrs.value("_CLOTH_FREEDOM").toInt(-1),QStringLiteral("SCALAR"),freedom)
                    || freedom.component!=5126 || freedom.count!=pos.count) return fail(QStringLiteral("Invalid cloth"));
                for (qsizetype i=0;i<pos.count;++i) {
                    const float metres = f32(freedom.data+i*freedom.stride);
                    if (!(metres >= 0.0f && metres < 100.0f)) return fail(QStringLiteral("Invalid cloth"));
                    primitive.clothFreedom.push_back(metres);
                }
            }
            if (attrs.contains("_CLOTH_SOFTNESS")) {
                Access softness;
                if (primitive.clothFreedom.empty() || !access(attrs.value("_CLOTH_SOFTNESS").toInt(-1),QStringLiteral("SCALAR"),softness)
                    || softness.component!=5126 || softness.count!=pos.count) return fail(QStringLiteral("Invalid cloth"));
                for (qsizetype i=0;i<pos.count;++i) {
                    const float soft = f32(softness.data+i*softness.stride);
                    if (!(soft >= 0.0f && soft <= 1.0f)) return fail(QStringLiteral("Invalid cloth"));
                    primitive.clothSoftness.push_back(soft);
                }
            }
            if (attrs.contains("_FIBRE_POINT")) {
                Access point;
                if (primitive.joints.empty() || !primitive.clothFreedom.empty()
                    || !access(attrs.value("_FIBRE_POINT").toInt(-1),QStringLiteral("SCALAR"),point)
                    || point.component!=5126 || point.count!=pos.count) return fail(QStringLiteral("Invalid fibres"));
                for (qsizetype i=0;i<pos.count;++i) {
                    const float along = f32(point.data+i*point.stride);
                    if (!std::isfinite(along)) return fail(QStringLiteral("Invalid fibres"));
                    primitive.fibrePoint.push_back(along);
                }
            }
            if(p.contains("indices")) {
                if(!access(p.value("indices").toInt(-1),QStringLiteral("SCALAR"),idx) || idx.component==5126) return fail(QStringLiteral("Invalid indices"));
                for(qsizetype i=0;i<idx.count;++i) { const char *v=idx.data+i*idx.stride; const quint32 index=idx.component==5125?u32(v):idx.component==5123?qFromLittleEndian<quint16>(v):quint8(*v); if(index>=quint64(pos.count)) return fail(QStringLiteral("Index out of bounds")); primitive.indices.append(index); }
            } else { for(qsizetype i=0;i<pos.count;++i) primitive.indices.append(quint32(i)); }
            if(primitive.indices.size()%3) return fail(QStringLiteral("Incomplete triangle"));
            primitives.append(std::move(primitive));
        }
        result.meshes.append(std::move(primitives));
    }
    const QJsonArray nodes=root.value("nodes").toArray(), scenes=root.value("scenes").toArray();
    QVector<bool> visited(nodes.size(),false);
    QVector<int> flattened(nodes.size(),-1);
    std::function<bool(int,const QMatrix4x4 &,int,int)> visit = [&](int i,const QMatrix4x4 &parent,int depth,int parentIndex) {
        if(i<0 || i>=nodes.size() || visited.at(i) || depth>256) return false;
        visited[i]=true; const QJsonObject n=nodes.at(i).toObject(); QMatrix4x4 local;
        const QJsonArray matrix=n.value("matrix").toArray(), t=n.value("translation").toArray(), r=n.value("rotation").toArray(), s=n.value("scale").toArray();
        if(matrix.size()==16) { for(int col=0;col<4;++col) for(int row=0;row<4;++row) local(row,col)=matrix.at(col*4+row).toDouble(); }
        else { if(t.size()==3) local.translate(t.at(0).toDouble(),t.at(1).toDouble(),t.at(2).toDouble()); if(r.size()==4) local.rotate(QQuaternion(r.at(3).toDouble(),r.at(0).toDouble(),r.at(1).toDouble(),r.at(2).toDouble())); if(s.size()==3) local.scale(s.at(0).toDouble(),s.at(1).toDouble(),s.at(2).toDouble()); }
        const QMatrix4x4 world=parent*local; const int mesh=n.value("mesh").toInt(-1);
        if(mesh < -1 || mesh>=result.meshes.size()) return false;
        const int nodeIndex = int(result.nodes.size());
        flattened[i] = nodeIndex;
        MapGlobeVehicleNode flat;
        flat.name = n.value("name").toString();
        flat.mesh = mesh;
        flat.transform = world;
        flat.parent = parentIndex;
        if (t.size()==3) flat.translation = QVector3D(t.at(0).toDouble(),t.at(1).toDouble(),t.at(2).toDouble());
        if (r.size()==4) flat.rotation = QQuaternion(r.at(3).toDouble(),r.at(0).toDouble(),r.at(1).toDouble(),r.at(2).toDouble());
        if (s.size()==3) flat.scale = QVector3D(s.at(0).toDouble(),s.at(1).toDouble(),s.at(2).toDouble());
        result.nodes.append(flat);
        for(const QJsonValue &child:n.value("children").toArray()) if(!visit(child.toInt(-1),world,depth+1,nodeIndex)) return false;
        return true;
    };
    const int scene=root.value("scene").toInt(0);
    if(scene<0 || scene>=scenes.size()) return fail(QStringLiteral("Invalid scene"));
    for(const QJsonValue &node:scenes.at(scene).toObject().value("nodes").toArray()) if(!visit(node.toInt(-1),QMatrix4x4(),0,-1)) return fail(QStringLiteral("Invalid node hierarchy"));
    if(result.meshes.isEmpty() || result.nodes.isEmpty()) return fail(QStringLiteral("Empty vehicle scene"));
    const std::function<int(int)> flatNode = [&](int i) { return i>=0 && i<flattened.size() ? flattened.at(i) : -1; };
    const QJsonArray skins=root.value("skins").toArray();
    if (skins.size()>1) return fail(QStringLiteral("More than one skeleton"));
    if (!skins.isEmpty()) {
        const QJsonObject skin=skins.at(0).toObject();
        const QJsonArray joints=skin.value("joints").toArray();
        Access bind;
        if (joints.isEmpty() || joints.size()>256 || !access(skin.value("inverseBindMatrices").toInt(-1),QStringLiteral("MAT4"),bind)
            || bind.component!=5126 || bind.count!=joints.size()) return fail(QStringLiteral("Invalid skeleton"));
        for (qsizetype i=0;i<joints.size();++i) {
            const int node = flatNode(joints.at(i).toInt(-1));
            if (node<0) return fail(QStringLiteral("Invalid skeleton joint"));
            QMatrix4x4 inverse;
            for (int k=0;k<16;++k) inverse(k%4,k/4) = f32(bind.data+i*bind.stride+4*k);
            result.skin.nodes.push_back(node);
            result.skin.inverseBind.push_back(inverse);
        }
        for (const QJsonValue &entry : skin.value("extras").toObject().value("clothColliders").toArray()) {
            const QJsonObject item=entry.toObject();
            const QJsonArray from=item.value("from").toArray(), to=item.value("to").toArray();
            MapGlobeVehicleSkin::Collider collider;
            collider.slot = item.value("joint").toInt(-1);
            collider.radius = float(item.value("radius").toDouble());
            if (collider.slot<0 || collider.slot>=joints.size() || from.size()!=3 || to.size()!=3 || !(collider.radius>0.0f))
                return fail(QStringLiteral("Invalid cloth collider"));
            collider.from = QVector3D(from.at(0).toDouble(),from.at(1).toDouble(),from.at(2).toDouble());
            collider.to = QVector3D(to.at(0).toDouble(),to.at(1).toDouble(),to.at(2).toDouble());
            collider.fibres = item.value("fibres").toBool();
            result.skin.clothColliders.push_back(collider);
        }
        const QJsonObject extras=skin.value("extras").toObject(), fibres=extras.value("fibres").toObject();
        result.skin.clothStiffness = std::clamp(float(extras.value("clothStiffness").toDouble(0.5)),0.0f,1.0f);
        if (!fibres.isEmpty()) {
            Access place, joint, weight, freedom;
            if (!access(fibres.value("POSITION").toInt(-1),QStringLiteral("VEC3"),place) || place.component!=5126
                || !access(fibres.value("JOINTS_0").toInt(-1),QStringLiteral("VEC4"),joint) || joint.component!=5121 || joint.count!=place.count
                || !access(fibres.value("WEIGHTS_0").toInt(-1),QStringLiteral("VEC4"),weight) || weight.component!=5126 || weight.count!=place.count
                || !access(fibres.value("FREEDOM").toInt(-1),QStringLiteral("SCALAR"),freedom) || freedom.component!=5126 || freedom.count!=place.count)
                return fail(QStringLiteral("Invalid fibres"));
            for (qsizetype i=0;i<place.count;++i) {
                const char *const v = place.data+i*place.stride;
                MapGlobeVehicleSkin::FibrePoint point;
                point.position = QVector3D(f32(v),f32(v+4),f32(v+8));
                point.freedom = f32(freedom.data+i*freedom.stride);
                float total = 0;
                for (int k=0;k<4;++k) {
                    point.joints[std::size_t(k)] = quint8(joint.data[i*joint.stride+k]);
                    point.weights[std::size_t(k)] = f32(weight.data+i*weight.stride+4*k);
                    total += point.weights[std::size_t(k)];
                    if (point.joints[std::size_t(k)] >= joints.size()) return fail(QStringLiteral("Invalid fibres"));
                }
                if (!(total > 0.5f && total < 2.0f) || !(point.freedom >= 0.0f && point.freedom < 100.0f)
                    || !std::isfinite(point.position.x()) || !std::isfinite(point.position.y()) || !std::isfinite(point.position.z()))
                    return fail(QStringLiteral("Invalid fibres"));
                for (float &share : point.weights) share /= total;
                result.skin.fibres.push_back(point);
            }
            qsizetype count = 0;
            for (const QJsonValue &length : fibres.value("lengths").toArray()) {
                if (length.toInt()<2 || length.toInt()>place.count-count) return fail(QStringLiteral("Invalid fibres"));
                result.skin.fibreLengths.push_back(quint32(length.toInt()));
                count += length.toInt();
            }
            if (count!=place.count) return fail(QStringLiteral("Invalid fibres"));
        }
    }
    for (const QVector<MapGlobeVehiclePrimitive> &mesh : result.meshes)
        for (const MapGlobeVehiclePrimitive &primitive : mesh)
            for (const std::array<quint8,4> &joint_slots : primitive.joints)
                for (quint8 slot : joint_slots)
                    if (slot >= result.skin.nodes.size()) return fail(QStringLiteral("Skin weight without joint"));
    for (const QVector<MapGlobeVehiclePrimitive> &mesh : result.meshes)
        for (const MapGlobeVehiclePrimitive &primitive : mesh)
            for (float along : primitive.fibrePoint)
                if (along >= float(result.skin.fibres.size())) return fail(QStringLiteral("Invalid fibres"));
    for (const QJsonValue &item : root.value("animations").toArray()) {
        const QJsonObject animation=item.toObject();
        const QJsonArray samplers=animation.value("samplers").toArray();
        MapGlobeVehicleClip clip;
        clip.name = animation.value("name").toString();
        const QJsonObject described = animation.value("extras").toObject();
        clip.stride = std::clamp(float(described.value("strideM").toDouble()),0.0f,20.0f);
        float first = std::numeric_limits<float>::max(), last = 0;
        for (const QJsonValue &entry : animation.value("channels").toArray()) {
            const QJsonObject channel=entry.toObject(), target=channel.value("target").toObject();
            const int si=channel.value("sampler").toInt(-1);
            if (si<0 || si>=samplers.size()) return fail(QStringLiteral("Invalid animation sampler"));
            const QJsonObject sampler=samplers.at(si).toObject();
            const QString path=target.value("path").toString(), interpolation=sampler.value("interpolation").toString(QStringLiteral("LINEAR"));
            MapGlobeVehicleClipChannel result_channel;
            result_channel.node = flatNode(target.value("node").toInt(-1));
            result_channel.step = interpolation==QStringLiteral("STEP");
            const bool rotation = path==QStringLiteral("rotation");
            result_channel.path = rotation ? MapGlobeVehicleClipChannel::Path::Rotation
                : path==QStringLiteral("scale") ? MapGlobeVehicleClipChannel::Path::Scale : MapGlobeVehicleClipChannel::Path::Translation;
            Access time, value;
            if (result_channel.node<0 || (!rotation && path!=QStringLiteral("translation") && path!=QStringLiteral("scale"))
                || (!result_channel.step && interpolation!=QStringLiteral("LINEAR"))
                || !access(sampler.value("input").toInt(-1),QStringLiteral("SCALAR"),time) || time.component!=5126
                || !access(sampler.value("output").toInt(-1),rotation ? QStringLiteral("VEC4") : QStringLiteral("VEC3"),value)
                || value.component!=5126 || value.count!=time.count) return fail(QStringLiteral("Unsupported animation channel"));
            for (qsizetype i=0;i<time.count;++i) {
                const float seconds = f32(time.data+i*time.stride);
                const char *v = value.data+i*value.stride;
                const QVector4D key(f32(v),f32(v+4),f32(v+8),rotation ? f32(v+12) : 0.0f);
                if (!std::isfinite(seconds) || (!result_channel.times.empty() && seconds<=result_channel.times.back())
                    || !std::isfinite(key.x()) || !std::isfinite(key.y()) || !std::isfinite(key.z()) || !std::isfinite(key.w()))
                    return fail(QStringLiteral("Invalid animation key"));
                result_channel.times.push_back(seconds);
                result_channel.values.push_back(key);
            }
            first = std::min(first,result_channel.times.front());
            last = std::max(last,result_channel.times.back());
            clip.channels.push_back(std::move(result_channel));
        }
        if (clip.channels.empty()) continue;
        for (MapGlobeVehicleClipChannel &channel : clip.channels)
            for (float &seconds : channel.times) seconds -= first;
        clip.duration = last-first;
        const float takeoff = float(described.value("takeoffS").toDouble()), landing = float(described.value("landingS").toDouble());
        if (takeoff > 0.0f && landing > takeoff && landing < clip.duration) {
            clip.takeoff = takeoff;
            clip.landing = landing;
        }
        result.clips.push_back(std::move(clip));
    }
    asset=std::move(result); error.clear(); return true;
}

std::optional<MapGlobeVehicleBounds> mapGlobeVehicleBounds(const MapGlobeVehicleAsset &asset)
{
    MapGlobeVehicleBounds bounds;
    bool found = false;
    for (const MapGlobeVehicleNode &node : asset.nodes)
    {
        if (node.mesh < 0)
            continue;
        if (node.mesh >= asset.meshes.size())
            return std::nullopt;
        for (const MapGlobeVehiclePrimitive &primitive : asset.meshes.at(node.mesh))
        {
            for (quint32 index : primitive.indices)
            {
                if (index >= static_cast<quint64>(primitive.vertices.size()))
                    return std::nullopt;
                const QVector3D p = node.transform.map(primitive.vertices.at(qsizetype(index)).position);
                if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z()))
                    return std::nullopt;
                if (!found)
                {
                    bounds.minimum = bounds.maximum = {p.x(), p.y(), p.z()};
                    found = true;
                    continue;
                }
                bounds.minimum.x = std::min(bounds.minimum.x, double(p.x()));
                bounds.minimum.y = std::min(bounds.minimum.y, double(p.y()));
                bounds.minimum.z = std::min(bounds.minimum.z, double(p.z()));
                bounds.maximum.x = std::max(bounds.maximum.x, double(p.x()));
                bounds.maximum.y = std::max(bounds.maximum.y, double(p.y()));
                bounds.maximum.z = std::max(bounds.maximum.z, double(p.z()));
            }
        }
    }
    return found ? std::optional<MapGlobeVehicleBounds>(bounds) : std::nullopt;
}

std::optional<MapGlobeVehicleWheelRig> mapGlobeVehicleWheelRig(const MapGlobeVehicleAsset &asset)
{
    const std::optional<MapGlobeVehicleBounds> bounds = mapGlobeVehicleBounds(asset);
    if (!bounds) return std::nullopt;
    const std::optional<aowis::physics::VehicleCollisionShape> fallback = mapGlobeSherpCollisionShape(*bounds);
    if (!fallback) return std::nullopt;
    MapGlobeVehicleWheelRig rig;
    rig.collisionShape = *fallback; // hull remains a provisional box
    const std::array<QString, 4> names{QStringLiteral("wheel_FL"), QStringLiteral("wheel_FR"),
        QStringLiteral("wheel_RL"), QStringLiteral("wheel_RR")};
    std::array<bool, 4> found{};
    std::array<double, 4> radius{}, halfWidth{};
    for (qsizetype i = 0; i < asset.nodes.size(); ++i)
    {
        const MapGlobeVehicleNode &node = asset.nodes.at(i);
        if (node.parent < -1 || node.parent >= i) return std::nullopt;
        int slot = node.parent < 0 ? -1 : rig.nodeWheel.at(node.parent);
        for (int j = 0; j < int(names.size()); ++j)
        {
            if (node.name != names[j]) continue;
            if (slot != -1 || found[j]) return std::nullopt; // nested or duplicate wheel roots
            slot = j;
            found[j] = true;
            rig.pivots[j] = node.transform.map(QVector3D{});
            const QVector3D axle = node.transform.mapVector(QVector3D(1,0,0)).normalized();
            if (!(std::abs(axle.x()) > 0.999f)) return std::nullopt; // right-axis wheel
        }
        rig.nodeWheel.append(slot);
        if (slot < 0 || node.mesh < 0) continue;
        // The entire named subtree (including hub and tread primitives)
        // rotates about the root pivot, not the mesh's bounding-box centre.
        for (const MapGlobeVehiclePrimitive &primitive : asset.meshes.at(node.mesh))
            for (quint32 index : primitive.indices)
            {
                const QVector3D d = node.transform.map(primitive.vertices.at(qsizetype(index)).position)
                    - rig.pivots[slot];
                radius[slot] = std::max(radius[slot], std::hypot(double(d.y()), double(d.z())));
                halfWidth[slot] = std::max(halfWidth[slot], std::abs(double(d.x())));
            }
    }
    const aowis::physics::Vector center{(bounds->minimum.x + bounds->maximum.x)*0.5,
        (bounds->minimum.y + bounds->maximum.y)*0.5, (bounds->minimum.z + bounds->maximum.z)*0.5};
    for (std::size_t i = 0; i < names.size(); ++i)
    {
        if (!found[i] || !std::isfinite(radius[i]) || !std::isfinite(halfWidth[i])
            || radius[i] < 0.001 || radius[i] > 50 || halfWidth[i] < 0.001 || halfWidth[i] > 50)
            return std::nullopt;
        const QVector3D p = rig.pivots[i];
        const aowis::physics::Vector wheel{p.x()-center.x, p.y()-center.y, center.z-p.z()};
        if (!std::isfinite(wheel.x) || !std::isfinite(wheel.y) || !std::isfinite(wheel.z)
            || (i % 2 == 0 ? wheel.x >= 0 : wheel.x <= 0)
            || (i < 2 ? wheel.z >= 0 : wheel.z <= 0))
            return std::nullopt;
        rig.collisionShape.wheels[i] = {wheel, radius[i], halfWidth[i]};
    }
    // The shipped classic SHERP uses a metre-scale formed plate profile.
    // Avoid attaching this fixed profile to arbitrary differently scaled
    // GLBs which merely happen to use the same wheel node names.
    if (std::abs(radius[0]-0.80) < 0.06 && std::abs(halfWidth[0]-0.31) < 0.04
        && std::abs(rig.pivots[0].x()+0.95f) < 0.08 && std::abs(rig.pivots[0].y()-0.80f) < 0.08
        && std::abs(rig.pivots[0].z()-0.90f) < 0.08)
        rig.collisionShape.characterBoxes = mapGlobeSherpMudguards(*bounds);
    return rig;
}

QMatrix4x4 MapGlobeSuspensionPart::transform(double wheel_up_m) const
{
    const float up = float(wheel_up_m);
    return QMatrix4x4(1,0,0,0,
                      0,1,0,0,
                      up*this->shareGradient.x(), up*this->shareGradient.y(), 1+up*this->shareGradient.z(), up*this->share,
                      0,0,0,1);
}

// Nodes "suspension_<wheel>_<part>" with everything below them; the wheel is
// FL, FR, RL or RR, on a motorcycle F or R. The
// node's origin is the point that stays with the frame, its child
// "..._follow" the point that moves like the wheel; without that child the
// whole part does.
static void readSuspensionParts(const MapGlobeVehicleAsset &asset, MapGlobeVehicleWheelRig &rig)
{
    const QStringList prefixes = rig.collisionShape.motorcycle
        ? QStringList{QStringLiteral("suspension_F_"), QStringLiteral("suspension_R_")}
        : QStringList{QStringLiteral("suspension_FL_"), QStringLiteral("suspension_FR_"),
                      QStringLiteral("suspension_RL_"), QStringLiteral("suspension_RR_")};
    const std::function<QVector3D(qsizetype)> origin = [&](qsizetype node) {
        const QVector3D p = asset.nodes.at(node).transform.map(QVector3D{});
        return QVector3D(p.x(), p.z(), p.y());
    };
    rig.nodeSuspension.fill(-1, asset.nodes.size());
    for (qsizetype i = 0; i < asset.nodes.size(); ++i)
    {
        const MapGlobeVehicleNode &node = asset.nodes.at(i);
        if (rig.nodeWheel.at(i) >= 0) continue;
        if (node.parent >= 0 && rig.nodeSuspension.at(node.parent) >= 0)
        {
            rig.nodeSuspension[i] = rig.nodeSuspension.at(node.parent);
            continue;
        }
        for (int wheel = 0; wheel < int(prefixes.size()); ++wheel)
        {
            if (!node.name.startsWith(prefixes[wheel])) continue;
            MapGlobeSuspensionPart part;
            part.wheel = wheel;
            const QString follow = node.name + QStringLiteral("_follow");
            for (qsizetype j = i + 1; j < asset.nodes.size(); ++j)
            {
                if (asset.nodes.at(j).parent != i || asset.nodes.at(j).name != follow) continue;
                const QVector3D fixed = origin(i), direction = origin(j) - fixed;
                if (direction.lengthSquared() < 1e-4f) break;
                part.shareGradient = direction / direction.lengthSquared();
                part.share = -QVector3D::dotProduct(part.shareGradient, fixed);
                break;
            }
            rig.nodeSuspension[i] = int(rig.suspensionParts.size());
            rig.suspensionParts.push_back(part);
        }
    }
}

std::optional<MapGlobeVehicleWheelRig> mapGlobeBuggyWheelRig(const MapGlobeVehicleAsset &asset)
{
    const std::optional<MapGlobeVehicleBounds> bounds = mapGlobeVehicleBounds(asset);
    std::optional<MapGlobeVehicleWheelRig> rig = mapGlobeVehicleWheelRig(asset);
    if (!bounds || !rig) return std::nullopt;
    const std::array<QVector3D, 4> &p = rig->pivots;
    // The two shipped models are told apart by their axles; the fixed boxes
    // below do not fit any other vehicle.
    const std::function<bool(float, float, float)> axles = [&](float front_x, float rear_x, float z) {
        return std::abs(p[0].x()+front_x)<=.02f && std::abs(p[0].z()-z)<=.02f
            && std::abs(p[2].x()+rear_x)<=.02f && std::abs(p[2].z()+z)<=.02f;
    };
    const bool desert = axles(.90f,.90f,1.42f);
    if (!desert && !axles(.915f,.97f,1.30f))
        return std::nullopt;
    const std::function<aowis::physics::Vector(double, double, double)> relative = [&](double x,double y,double z) {
        return aowis::physics::Vector{x-(bounds->minimum.x+bounds->maximum.x)*.5,
            y-(bounds->minimum.y+bounds->maximum.y)*.5,(bounds->minimum.z+bounds->maximum.z)*.5-z};
    };
    rig->collisionShape.buggy = true;
    readSuspensionParts(asset, *rig);
    if (desert)
    {
        // The tub between the axles is the main hull; compound boxes cover the
        // low cage, long nose, bumper, engine, rack with the spare wheel, and
        // the cargo trays with the jerrycans between the wheels.
        rig->collisionShape.chassisCenter = relative(0,.64,-.10);
        rig->collisionShape.chassisHalfExtent = {.61,.28,1.15};
        rig->collisionShape.characterBoxes = {
            {relative(0,1.46,-.29),{.53,.04,.44},0},
            {relative(0,1.20,-.75),{.62,.28,.06},0},
            {relative(0,.66,1.80),{.48,.18,.06},0},
            {relative(0,.60,1.40),{.41,.15,.34},0},
            {relative(0,.66,-1.78),{.44,.30,.40},0},
            {relative(0,1.22,-1.50),{.48,.16,.40},0}};
        for (double side : {-1.0,1.0}) {
            rig->collisionShape.characterBoxes.push_back({relative(side*.56,1.16,.32),{.04,.32,.04},-.60});
            rig->collisionShape.characterBoxes.push_back({relative(side*.85,.45,-.12),{.17,.09,.82},0});
            rig->collisionShape.characterBoxes.push_back({relative(side*.86,.66,-.735),{.17,.15,.18},0});
        }
    }
    else
    {
        // Main hull is below the cage; compound boxes cover the roll cage,
        // nose and rear rack while leaving room beside the low side sill.
        rig->collisionShape.chassisCenter = relative(0,.82,0);
        rig->collisionShape.chassisHalfExtent = {.61,.46,1.48};
        rig->collisionShape.characterBoxes = {
            {relative(0,1.85,-.29),{.64,.08,.54},0},
            {relative(0,1.40,-.76),{.65,.53,.08},0},
            {relative(0,.58,1.85),{.49,.12,.17},0},
            {relative(0,.77,1.60),{.46,.24,.31},0},
            {relative(0,.56,-1.80),{.53,.12,.17},0},
            {relative(0,1.20,-1.19),{.51,.36,.49},0}};
        for (double side : {-1.0,1.0}) {
            rig->collisionShape.characterBoxes.push_back({relative(side*.64,1.35,.37),{.055,.46,.095},-.53});
            rig->collisionShape.characterBoxes.push_back({relative(side*.70,.60,-.04),{.09,.16,.51},0});
        }
    }
    return rig;
}

std::optional<MapGlobeVehicleWheelRig> mapGlobeMotorbikeWheelRig(const MapGlobeVehicleAsset &asset)
{
    const std::optional<MapGlobeVehicleBounds> bounds = mapGlobeVehicleBounds(asset);
    if (!bounds || !mapGlobeVehicleHalfExtent(*bounds)) return std::nullopt;
    MapGlobeVehicleWheelRig rig;
    rig.collisionShape.motorcycle = true;
    const aowis::physics::Vector center{(bounds->minimum.x + bounds->maximum.x)*0.5,
        (bounds->minimum.y + bounds->maximum.y)*0.5, (bounds->minimum.z + bounds->maximum.z)*0.5};
    const std::function<aowis::physics::Vector(double, double, double)> relative = [&](double x,double y,double z) {
        return aowis::physics::Vector{x-center.x,y-center.y,center.z-z};
    };
    rig.collisionShape.chassisCenter = relative(0,.78,-.04);
    rig.collisionShape.chassisHalfExtent = {.30,.37,.62};
    // Tank/handlebar and tail are character query geometry, without
    // extra rigid wheels or a wide invisible full-height hull.
    rig.collisionShape.characterBoxes = {
        {relative(0,1.22,.36),{.45,.09,.13},0},
        {relative(0,1.08,-.75),{.19,.12,.27},0},
        {relative(0,1.36,.54),{.20,.15,.09},0},
        {relative(-.37,.68,-.72),{.11,.18,.22},0},   // luggage cases
        {relative(.37,.68,-.72),{.11,.18,.22},0}};
    const std::array<QString,2> names{QStringLiteral("12 FRONT_WHEEL | local Y axle"),
        QStringLiteral("21 REAR_WHEEL | local Y axle")};
    std::array<bool,2> found{};
    std::array<double,2> radius{},width{};
    bool stem = false, fork = false;
    for (qsizetype i=0;i<asset.nodes.size();++i)
    {
        const MapGlobeVehicleNode &node = asset.nodes.at(i);
        if (node.parent < -1 || node.parent >= i) return std::nullopt;
        int slot = node.parent < 0 ? -1 : rig.nodeWheel.at(node.parent);
        bool steering = node.parent >= 0 && rig.nodeSteering.at(node.parent);
        bool suspension = node.parent >= 0 && rig.nodeFrontSuspension.at(node.parent);
        if (node.name == QStringLiteral("10 STEERING | local Z steering axis"))
        {
            if (stem) return std::nullopt;
            stem = steering = true;
            rig.steeringPivot = node.transform.map(QVector3D{});
            // Authored steering axis points backwards and up through the fork head.
            rig.steeringAxis = QVector3D(0,.902f,-.431f).normalized();
        }
        if (node.name == QStringLiteral("11 FRONT_SUSPENSION | local Z fork axis"))
        {
            if (fork || !steering) return std::nullopt;
            fork = suspension = true;
        }
        for (int j=0;j<2;++j)
        {
            if (node.name != names[j]) continue;
            if (slot != -1 || found[j] || (j==0 && !suspension)) return std::nullopt;
            slot = j; found[j] = true;
            rig.pivots[j] = node.transform.map(QVector3D{});
        }
        rig.nodeWheel.append(slot);
        rig.nodeSteering.append(steering);
        rig.nodeFrontSuspension.append(suspension);
        if (slot < 0 || node.mesh < 0) continue;
        for (const MapGlobeVehiclePrimitive &primitive : asset.meshes.at(node.mesh))
            for (quint32 index : primitive.indices)
            {
                const QVector3D delta = node.transform.map(primitive.vertices.at(qsizetype(index)).position)-rig.pivots[slot];
                radius[slot] = std::max(radius[slot],std::hypot(double(delta.y()),double(delta.z())));
                width[slot] = std::max(width[slot],std::abs(double(delta.x())));
            }
    }
    if (!stem || !fork) return std::nullopt;
    for (std::size_t i=0;i<2;++i)
    {
        const QVector3D p = rig.pivots[i];
        if (!found[i] || !std::isfinite(radius[i]) || radius[i]<.25 || radius[i]>.45
            || !std::isfinite(width[i]) || width[i]<.03 || width[i]>.25
            || std::abs(p.x())>.02 || (i==0 ? p.z()<.5 : p.z()>-.5))
            return std::nullopt;
        rig.collisionShape.wheels[i] = {relative(p.x(),p.y(),p.z()),radius[i],width[i]};
    }
    readSuspensionParts(asset, rig);
    return rig;
}

std::optional<MapGlobeVehicleEntranceRig> mapGlobeVehicleEntranceRig(const MapGlobeVehicleAsset &asset)
{
    using Part = MapGlobeEntrancePart;
    using aowis::physics::Vector;
    const std::array<QString, MapGlobeEntrancePartCount> names{
        QStringLiteral("door_front_upper"), QStringLiteral("door_front_lower"),
        QStringLiteral("door_front_ladder"), QStringLiteral("door_front_ladder_extension"),
        QStringLiteral("door_front_strut_left_body"), QStringLiteral("door_front_strut_left_rod"),
        QStringLiteral("door_front_strut_right_body"), QStringLiteral("door_front_strut_right_rod"),
        QStringLiteral("door_rear_upper"), QStringLiteral("door_rear_lower"),
        QStringLiteral("door_rear_ladder"), QStringLiteral("door_rear_ladder_extension"),
        QStringLiteral("door_rear_strut_left_body"), QStringLiteral("door_rear_strut_left_rod"),
        QStringLiteral("door_rear_strut_right_body"), QStringLiteral("door_rear_strut_right_rod"),
        QStringLiteral("door_rear_cable_left_fixed"), QStringLiteral("door_rear_cable_left_moving"),
        QStringLiteral("door_rear_cable_right_fixed"), QStringLiteral("door_rear_cable_right_moving")};
    const std::array<int, MapGlobeEntrancePartCount> parentParts{
        -1, -1, int(Part::Lower), int(Part::Ladder), -1, -1, -1, -1,
        -1, -1, int(Part::RearLower), int(Part::RearLadder), -1, -1, -1, -1, -1, -1, -1, -1};
    bool (*const finite)(Vector) = [](Vector p) {
        return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
    };
    Vector (*const enu)(QVector3D) = [](QVector3D p) -> Vector { return {p.x(),p.z(),p.y()}; };
    MapGlobeVehicleEntranceRig rig;
    std::array<bool, MapGlobeEntrancePartCount> found{}, hasGeometry{};
    for (qsizetype i = 0; i < asset.nodes.size(); ++i)
    {
        const MapGlobeVehicleNode &node = asset.nodes.at(i);
        if (node.parent < -1 || node.parent >= i) return std::nullopt;
        int part = node.parent < 0 ? -1 : rig.nodePart.at(node.parent);
        for (std::size_t j=0; j<names.size(); ++j)
        {
            if (node.name != names[j]) continue;
            if (found[j] || part != parentParts[j]) return std::nullopt;
            found[j] = true;
            part = int(j);
            const QVector3D axis = node.transform.mapVector(QVector3D(1,0,0)).normalized();
            if (!(axis.x() > 0.999f)) return std::nullopt;
            rig.pivots[j] = enu(node.transform.map(QVector3D{}));
            if (!finite(rig.pivots[j])) return std::nullopt;
        }
        rig.nodePart.append(part);
        if (part < 0 || node.mesh < 0) continue;
        if (node.mesh >= asset.meshes.size()) return std::nullopt;
        MapGlobeVehicleBounds &bounds = rig.enuBounds[std::size_t(part)];
        for (const MapGlobeVehiclePrimitive &primitive : asset.meshes.at(node.mesh))
            for (quint32 index : primitive.indices)
            {
                if (index >= quint64(primitive.vertices.size())) return std::nullopt;
                const Vector p = enu(node.transform.map(primitive.vertices.at(qsizetype(index)).position));
                if (!finite(p)) return std::nullopt;
                if (!hasGeometry[std::size_t(part)])
                {
                    bounds = {p,p};
                    hasGeometry[std::size_t(part)] = true;
                }
                else
                {
                    bounds.minimum = {std::min(bounds.minimum.x,p.x),std::min(bounds.minimum.y,p.y),std::min(bounds.minimum.z,p.z)};
                    bounds.maximum = {std::max(bounds.maximum.x,p.x),std::max(bounds.maximum.y,p.y),std::max(bounds.maximum.z,p.z)};
                }
            }
    }
    const std::size_t rear = mapGlobeEntranceIndex(Part::RearUpper);
    for (std::size_t i=0; i<rear; ++i)
        if (!found[i] || !hasGeometry[i]) return std::nullopt;
    // Old assets have no split rear rig. A partial rear rig stays static
    // so the front animation remains available and rear entry falls back.
    rig.rearAvailable = true;
    for (std::size_t i=rear; i<names.size(); ++i)
        rig.rearAvailable = rig.rearAvailable && found[i] && hasGeometry[i];
    if (!rig.rearAvailable)
        for (int &part : rig.nodePart)
            if (part >= int(rear)) part = -1;
    // The supplied telescoping mechanism is planar. An incompatible rig
    // must not rotate a strut out of its sockets or infer a new hinge.
    for (Part body : {Part::LeftBody, Part::RightBody})
    {
        const std::size_t i = mapGlobeEntranceIndex(body);
        const Vector a = rig.pivots[i], b = rig.pivots[i+1];
        if (std::abs(a.x-b.x) > 0.001 || std::hypot(b.y-a.y,b.z-a.z) < 0.001)
            return std::nullopt;
    }
    if (rig.rearAvailable)
    {
        for (Part link : {Part::RearLeftBody,Part::RearRightBody,
            Part::RearLeftCableFixed,Part::RearRightCableFixed})
        {
            const std::size_t i=mapGlobeEntranceIndex(link);
            const Vector a=rig.pivots[i],b=rig.pivots[i+1];
            if (std::abs(a.x-b.x)>.001 || std::hypot(b.y-a.y,b.z-a.z)<.001)
                return std::nullopt;
        }
    }
    return rig;
}

MapGlobeVehicleBounds mapGlobeVehicleEntranceBounds(const MapGlobeVehicleBounds &closed,
    const MapGlobeVehicleEntranceRig &rig, const MapGlobeEntrancePose &pose)
{
    if (pose.closed()) return closed;
    MapGlobeVehicleBounds result = closed;
    const MapGlobeEntranceTransforms transforms = mapGlobeEntranceTransforms(rig.pivots,pose);
    for (std::size_t i=0; i<transforms.size(); ++i)
    {
        if (i >= mapGlobeEntranceIndex(MapGlobeEntrancePart::RearUpper) && !rig.rearAvailable) continue;
        const MapGlobeVehicleBounds &b = rig.enuBounds[i];
        for (double x : {b.minimum.x,b.maximum.x})
            for (double y : {b.minimum.y,b.maximum.y})
                for (double z : {b.minimum.z,b.maximum.z})
                {
                    const aowis::physics::Vector p = transforms[i].map({x,y,z});
                    // Bounds consumed by the shadow path are GLB X/up/forward.
                    result.minimum = {std::min(result.minimum.x,p.x),std::min(result.minimum.y,p.z),std::min(result.minimum.z,p.y)};
                    result.maximum = {std::max(result.maximum.x,p.x),std::max(result.maximum.y,p.z),std::max(result.maximum.z,p.y)};
                }
    }
    return result;
}
