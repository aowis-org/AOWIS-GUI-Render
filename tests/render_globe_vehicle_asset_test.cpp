#include "map/render/map_globe_vehicle_asset.h"

#include <QBuffer>
#include <QColor>
#include <QCoreApplication>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTemporaryDir>
#include <QtEndian>
#include <cstring>
#include <iostream>

namespace {
int failures = 0;
void expect(bool condition, const char *message)
{
    if (!condition) { std::cerr << "FAIL: " << message << '\n'; ++failures; }
}
void appendU32(QByteArray &bytes, quint32 value)
{
    const quint32 little = qToLittleEndian(value);
    bytes.append(reinterpret_cast<const char *>(&little), 4);
}
void appendFloat(QByteArray &bytes, float value)
{
    quint32 bits;
    std::memcpy(&bits, &value, 4);
    appendU32(bytes, bits);
}
QByteArray makeGlb(const QJsonObject &root, QByteArray bin)
{
    QByteArray json = QJsonDocument(root).toJson(QJsonDocument::Compact);
    while (json.size() % 4) json.append(' ');
    while (bin.size() % 4) bin.append('\0');
    QByteArray result;
    appendU32(result, 0x46546c67); appendU32(result, 2);
    appendU32(result, quint32(28 + json.size() + bin.size()));
    appendU32(result, quint32(json.size())); appendU32(result, 0x4e4f534a); result += json;
    appendU32(result, quint32(bin.size())); appendU32(result, 0x004e4942); result += bin;
    return result;
}
}

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    QTemporaryDir directory;
    if (!directory.isValid()) return 1;
    const QString path = directory.filePath(QStringLiteral("fixture.glb"));
    QByteArray bin;
    for (float v : {0.f,0.f,0.f, 1.f,0.f,0.f, 0.f,1.f,0.f,
                    0.f,0.f,1.f, 0.f,0.f,1.f, 0.f,0.f,1.f,
                    0.f,0.f, 1.f,0.f, 0.f,1.f}) appendFloat(bin,v);
    bin.append(char(0)); bin.append(char(1)); bin.append(char(2)); bin.append(char(0));
    QImage image(1,1,QImage::Format_RGBA8888);
    image.fill(Qt::red);
    QByteArray png;
    QBuffer buffer(&png);
    if (!buffer.open(QIODevice::WriteOnly) || !image.save(&buffer,"PNG")) return 1;
    bin += png;
    QJsonObject root = QJsonDocument::fromJson(R"JSON({
      "asset":{"version":"2.0"},
      "bufferViews":[{"buffer":0,"byteLength":36},{"buffer":0,"byteOffset":36,"byteLength":36},{"buffer":0,"byteOffset":72,"byteLength":24},{"buffer":0,"byteOffset":96,"byteLength":3},{"buffer":0,"byteOffset":100,"byteLength":1}],
      "accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3"},{"bufferView":1,"componentType":5126,"count":3,"type":"VEC3"},{"bufferView":2,"componentType":5126,"count":3,"type":"VEC2"},{"bufferView":3,"componentType":5121,"count":3,"type":"SCALAR"}],
      "images":[{"bufferView":4,"mimeType":"image/png"}],"textures":[{"source":0}],
      "materials":[{"alphaMode":"BLEND","doubleSided":true,"extras":{"fibres":true},"pbrMetallicRoughness":{"baseColorFactor":[1,0.5,0.25,0.5],"baseColorTexture":{"index":0}}}],
      "meshes":[{"primitives":[{"attributes":{"POSITION":0,"NORMAL":1,"TEXCOORD_0":2},"indices":3,"material":0}]}],
      "nodes":[{"translation":[10,0,0],"children":[1,2]},{"mesh":0,"translation":[0,2,0]},{"mesh":0,"translation":[0,0,3]}],"scenes":[{"nodes":[0]}],"scene":0
    })JSON").object();
    QJsonArray views = root.value("bufferViews").toArray();
    QJsonObject imageView = views.at(4).toObject(); imageView.insert("byteLength", int(png.size())); views[4] = imageView; root.insert("bufferViews",views);
    root.insert("buffers", QJsonArray{QJsonObject{{"byteLength",int(bin.size())}}});
    MapGlobeVehicleAsset asset;
    QString error;
    const auto load = [&](const QByteArray &bytes) {
        QFile file(path);
        if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate) || file.write(bytes) != bytes.size()) { expect(false,"write fixture"); return false; }
        file.close();
        return mapGlobeLoadVehicleAsset(path,asset,error);
    };
    const QByteArray valid = makeGlb(root,bin);
    if (!load(valid)) { std::cerr << error.toStdString() << '\n'; return 1; }
    expect(error.isEmpty(),"success clears error");
    if (asset.meshes.size()!=1 || asset.meshes.at(0).size()!=1 || asset.nodes.size()!=3 || asset.materials.size()!=1 || asset.images.size()!=1) return 1;
    const MapGlobeVehiclePrimitive &primitive = asset.meshes.at(0).at(0);
    expect(primitive.indices == QVector<quint32>{0,1,2},"triangle indices");
    if (primitive.vertices.size()!=3) return 1;
    expect(primitive.vertices.at(1).position == QVector3D(1,0,0),"position");
    expect(primitive.vertices.at(2).normal == QVector3D(0,0,1),"normal");
    expect(primitive.vertices.at(2).uv == QVector2D(0,1),"UV");
    expect(asset.nodes.at(0).parent==-1 && asset.nodes.at(1).parent==0 && asset.nodes.at(2).parent==0,"flattened hierarchy retains parents");
    expect(asset.nodes.at(1).mesh==0 && asset.nodes.at(2).mesh==0,"shared mesh");
    expect(asset.nodes.at(1).transform.map(QVector3D())==QVector3D(10,2,0),"parent transform");
    expect(asset.nodes.at(2).transform.map(QVector3D())==QVector3D(10,0,3),"second instance transform");
    expect(asset.materials.at(0).alphaMode==QStringLiteral("BLEND") && asset.materials.at(0).doubleSided && asset.materials.at(0).baseColorImage==0 && asset.materials.at(0).baseColor.w()==0.5f,"material metadata");
    expect(asset.materials.at(0).fibres,"fibres material");
    expect(!asset.materials.at(0).skinInRoughnessAlpha && !asset.materials.at(0).thinnessInRoughnessRed,"no skin by default");
    expect(asset.images.at(0).pixelColor(0,0)==QColor(Qt::red),"embedded PNG");
    // How thin skin is counts only where skin is marked.
    for (bool skin : {true,false}) {
        QJsonObject figure = root;
        QJsonObject material = root.value("materials").toArray().at(0).toObject();
        QJsonObject surface = material.value("pbrMetallicRoughness").toObject();
        surface.insert("metallicRoughnessTexture",QJsonObject{{"index",0}});
        material.insert("pbrMetallicRoughness",surface);
        material.insert("extras",QJsonObject{{"skinInRoughnessAlpha",skin},{"thinnessInRoughnessRed",true}});
        if (skin) material.insert("extensions",QJsonObject{{"KHR_materials_iridescence",
            QJsonObject{{"iridescenceFactor",0.5},{"iridescenceThicknessMaximum",500.0}}}});
        figure.insert("materials",QJsonArray{material});
        expect(load(makeGlb(figure,bin)) && asset.materials.at(0).skinInRoughnessAlpha == skin
            && asset.materials.at(0).thinnessInRoughnessRed == skin,"thinness of skin");
        expect(asset.materials.at(0).film == QVector4D(skin ? 0.5f : 0.0f,100.0f,skin ? 500.0f : 400.0f,1.3f),"thin film");
    }
    expect(load(valid),"back to the first figure");
    const auto bounds = mapGlobeVehicleBounds(asset);
    expect(bounds.has_value(), "scene has collision bounds");
    if (bounds)
    {
        expect(bounds->minimum.x == 10 && bounds->minimum.y == 0 && bounds->minimum.z == 0,
               "bounds include accumulated node translations");
        expect(bounds->maximum.x == 11 && bounds->maximum.y == 3 && bounds->maximum.z == 3,
               "bounds include both instances");
    }
    MapGlobeVehicleAsset extra = asset;
    MapGlobeVehicleVertex unused;
    unused.position = QVector3D(1000,1000,1000);
    extra.meshes[0][0].vertices.append(unused);
    const auto indexed_bounds = mapGlobeVehicleBounds(extra);
    expect(indexed_bounds && indexed_bounds->maximum.x == 11,
           "unreferenced vertex must not enlarge collider");
    extra.meshes[0][0].indices.append(10000);
    expect(!mapGlobeVehicleBounds(extra), "invalid index rejected by collision bounds");
    expect(!mapGlobeVehicleBounds(MapGlobeVehicleAsset{}), "empty scene has no bounds");
    const auto reject = [&](const QByteArray &bytes, const char *message) {
        expect(!load(bytes),message); expect(!error.isEmpty(),"failure diagnostic");
        expect(asset.nodes.size()==3 && asset.meshes.size()==1,"failed load preserves asset");
    };
    QByteArray bad = valid; bad[0]='X'; reject(bad,"bad magic");
    bad=valid; bad[4]=1; reject(bad,"bad version");
    reject(valid.left(valid.size()-1),"truncated file");
    bad=valid; bad[12]=char(0xff); bad[13]=char(0xff); bad[14]=char(0xff); bad[15]=char(0x7f); reject(bad,"oversized chunk");
    bad=bin; bad[98]=3; reject(makeGlb(root,bad),"out of range index");
    QJsonObject malformed=root;
    QJsonArray accessors=root.value("accessors").toArray();
    QJsonObject position=accessors.at(0).toObject(); position.insert("byteOffset",4); accessors[0]=position; malformed.insert("accessors",accessors);
    reject(makeGlb(malformed,bin),"accessor outside view");
    malformed=root; QJsonArray nodes=root.value("nodes").toArray(); QJsonObject child=nodes.at(1).toObject(); child.insert("children",QJsonArray{0}); nodes[1]=child; malformed.insert("nodes",nodes);
    reject(makeGlb(malformed,bin),"cyclic node hierarchy");
    malformed=root; nodes=root.value("nodes").toArray();
    QJsonObject parent=nodes.at(0).toObject(); parent.insert("children",QJsonArray{1,1}); nodes[0]=parent;
    malformed.insert("nodes",nodes);
    reject(makeGlb(malformed,bin),"duplicate node reference");
    bad=bin; bad[0]=char(0); bad[1]=char(0); bad[2]=char(0x80); bad[3]=char(0x7f);
    reject(makeGlb(root,bad),"infinite vertex position");
    expect(load(valid),"reload after failure"); expect(error.isEmpty(),"reload clears error");
    return failures ? 1 : 0;
}
