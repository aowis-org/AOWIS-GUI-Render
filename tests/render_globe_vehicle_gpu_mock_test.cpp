#include "map/bgfx/map_bgfx_globe_vehicle_gpu.h"
#include <QCoreApplication>
#include <iostream>
#include <cmath>
#include <numbers>
#include <cstring>
#include <functional>
#include <map>
#include <utility>

namespace {
int failures = 0;
void expect(bool condition, const char *message)
{
    if (!condition) { std::cerr << "FAIL: " << message << '\n'; ++failures; }
}
MapGlobeVehicleAsset fixture()
{
    MapGlobeVehicleAsset asset;
    MapGlobeVehiclePrimitive primitive;
    primitive.vertices = {{{0,0,0},{0,1,0},{0,0}},
                          {{1,0,0},{0,1,0},{1,0}},
                          {{0,0,1},{0,1,0},{0,1}}};
    primitive.indices = {0,1,2};
    primitive.material = 0;
    MapGlobeVehicleMaterial transparent;
    transparent.alphaMode = QStringLiteral("BLEND");
    asset.materials = {transparent, MapGlobeVehicleMaterial{}};
    MapGlobeVehiclePrimitive opaque = primitive;
    opaque.material = 1;
    asset.meshes = {{primitive, opaque}};
    MapGlobeVehicleNode node;
    node.mesh = 0;
    asset.nodes = {node, node};
    return asset;
}
MapGlobeVehicleAsset wheelFixture()
{
    MapGlobeVehicleAsset asset = fixture();
    asset.meshes[0].removeFirst(); // opaque hull
    asset.nodes.resize(1);
    MapGlobeVehiclePrimitive tire;
    tire.vertices = {{{0.3f,0.8f,0},{0,1,0},{}},
                     {{-0.3f,-0.8f,0},{0,1,0},{}},
                     {{0,0,0.8f},{0,1,0},{}}};
    tire.indices = {0,1,2};
    asset.meshes.append(QVector<MapGlobeVehiclePrimitive>{tire});
    const std::array<QString, 4> names{QStringLiteral("wheel_FL"),QStringLiteral("wheel_FR"),
        QStringLiteral("wheel_RL"),QStringLiteral("wheel_RR")};
    // Deliberately use non-physics order in the scene. The mirrored left
    // nodes and their mesh children must use their common axle pivot.
    for (int i : {3,0,2,1})
    {
        MapGlobeVehicleNode root;
        root.name = names[i];
        root.transform.translate(i%2 ? 0.95f : -0.95f,0.8f,i<2 ? 0.9f : -0.9f);
        if (i%2 == 0) root.transform.rotate(180,0,1,0);
        const int parent = int(asset.nodes.size());
        asset.nodes.append(root);
        MapGlobeVehicleNode child;
        child.mesh = 1;
        child.parent = parent;
        child.transform = root.transform;
        asset.nodes.append(child);
    }
    return asset;
}
// One opaque static body and eight moving subtrees. The ladder's mesh
// is deliberately a descendant rather than geometry on its named root.
MapGlobeVehicleAsset entranceFixture()
{
    MapGlobeVehicleAsset asset = fixture();
    asset.meshes[0].removeFirst();
    asset.nodes.resize(1);
    const auto node = [&](const char *name,int parent,QVector3D p,bool mesh) {
        MapGlobeVehicleNode n;
        n.name = QString::fromLatin1(name);
        n.parent = parent;
        n.mesh = mesh ? 0 : -1;
        n.transform.translate(p);
        asset.nodes.append(n);
    };
    node("door_front_upper",0,{0,2.104f,1.33976f},true);  // 1
    node("door_front_lower",0,{0,1.1f,1.674f},true);      // 2
    node("door_front_ladder",2,{.05f,1.505f,1.40045f},false); // 3
    node("ladder_mesh",3,{.05f,1.505f,1.40045f},true);    // 4
    node("door_front_ladder_extension",3,{.05f,1.1965f,1.43536f},true); // 5
    node("door_front_strut_left_body",0,{-.626f,1.575f,1.42175f},true); // 6
    node("door_front_strut_left_rod",0,{-.626f,1.915f,1.34435f},true);  // 7
    node("door_front_strut_right_body",0,{.626f,1.575f,1.42175f},true);  // 8
    node("door_front_strut_right_rod",0,{.626f,1.915f,1.34435f},true);   // 9
    return asset;
}
bgfx::ProgramHandle loadLightingProgram(const char *, const char *) { return {777}; }
void balanced()
{
    expect(bgfx::mock::created_static_vertex_buffers == bgfx::mock::destroyed_static_vertex_buffers, "vertex ownership balanced");
    expect(bgfx::mock::created_textures == bgfx::mock::destroyed_textures, "texture ownership balanced");
}
unsigned draw(const MapBgfxGlobeVehicleGpu &gpu)
{
    return gpu.draw(0, {1}, {2}, {3}, QMatrix4x4{});
}
// A skinned figure with one large and one small photo, and relief on the large one.
MapGlobeVehicleAsset photographed()
{
    MapGlobeVehicleAsset asset = fixture();
    const std::function<QImage(int, int, int)> noise = [](int width, int height, int seed)
    {
        QImage image(width, height, QImage::Format_RGBA8888);
        quint32 state = quint32(seed);
        for (int y = 0; y < height; ++y)
            for (qsizetype x = 0; x < image.bytesPerLine(); ++x)
                image.scanLine(y)[x] = uchar((state = state * 1664525u + 1013904223u) >> 24);
        return image;
    };
    asset.images = {noise(1200, 1000, 1), noise(80, 70, 2), noise(1200, 1000, 3)};
    asset.materials[0].alphaMode = QStringLiteral("OPAQUE");
    asset.materials[0].baseColorImage = 0;
    asset.materials[0].normalImage = 2;
    asset.materials[1].baseColorImage = 1;
    for (MapGlobeVehiclePrimitive &primitive : asset.meshes[0])
    {
        primitive.joints = {{0,0,0,0},{0,0,0,0},{0,0,0,0}};
        primitive.weights = {{1,0,0,0},{1,0,0,0},{1,0,0,0}};
    }
    asset.nodes.resize(1);
    return asset;
}
void uploadInParts()
{
    MapGlobeVehicleAsset asset = photographed();
    bgfx::mock::reset();
    {
        MapBgfxGlobeVehicleGpu whole;
        expect(whole.upload(asset), "a photographed figure at once");
    }
    const std::size_t all = bgfx::mock::created_texture_bytes;
    expect(bgfx::mock::texture_updates.empty() && bgfx::mock::created_textures == 3, "at once without updates");
    bgfx::mock::reset();
    {
        double heard = 0.0;
        MapBgfxGlobeVehicleGpu::PreparedPointer prepared = MapBgfxGlobeVehicleGpu::prepareFigure(asset,
            [&heard](double share) { heard = std::max(heard, share); return true; });
        expect(prepared && heard == 1.0, "prepared, and said so");
        expect(asset.images.isEmpty(), "the images are given back");
        expect(bgfx::mock::created_textures == 0 && bgfx::mock::created_vertex_buffers == 0, "preparing leaves the graphics card alone");
        MapBgfxGlobeVehicleGpu gpu;
        constexpr std::size_t Most = 1000000;
        int frames = 0;
        double share = 0.0;
        MapBgfxGlobeVehicleGpu::Upload state = MapBgfxGlobeVehicleGpu::Upload::Continues;
        while (prepared && state == MapBgfxGlobeVehicleGpu::Upload::Continues && frames < 100)
        {
            std::size_t before = 0, after = 0;
            for (const bgfx::mock::TextureUpdate &update : bgfx::mock::texture_updates)
                before += update.bytes.size();
            state = gpu.uploadPart(*prepared, Most);
            for (const bgfx::mock::TextureUpdate &update : bgfx::mock::texture_updates)
                after += update.bytes.size();
            expect(after - before <= Most + 4 * 1200, "no frame takes much more than its portion");
            expect(MapBgfxGlobeVehicleGpu::uploadedShare(*prepared) >= share, "never backwards");
            share = MapBgfxGlobeVehicleGpu::uploadedShare(*prepared);
            ++frames;
        }
        expect(state == MapBgfxGlobeVehicleGpu::Upload::Done && share == 1.0, "complete in parts");
        expect(frames > 8, "in many frames");
        expect(draw(gpu) == 2, "and drawn");
        // Every size of the large images, without a gap or a row twice.
        std::size_t updated = 0;
        std::map<std::pair<std::uint16_t, unsigned>, unsigned> rows;
        for (const bgfx::mock::TextureUpdate &update : bgfx::mock::texture_updates)
        {
            unsigned &next = rows[{update.handle, update.mip}];
            expect(update.row == next && update.width == std::max(1u, 1200u >> update.mip)
                       && update.bytes.size() == std::size_t(update.width) * update.height * 4, "row after row");
            next += update.height;
            updated += update.bytes.size();
        }
        for (const std::pair<const std::pair<std::uint16_t, unsigned>, unsigned> &one : rows)
            expect(one.second == std::max(1u, 1000u >> one.first.second), "all rows of each size");
        expect(rows.size() == 2 * 11 && updated + bgfx::mock::created_texture_bytes == all, "the same bytes as at once");
    }
    expect(bgfx::mock::destroyed_textures == bgfx::mock::created_textures, "nothing left behind");
    // Given up on the way, before and after preparing.
    asset = photographed();
    expect(!MapBgfxGlobeVehicleGpu::prepareFigure(asset, [](double) { return false; }), "no longer wanted");
    asset = photographed();
    bgfx::mock::reset();
    {
        const MapBgfxGlobeVehicleGpu::PreparedPointer prepared = MapBgfxGlobeVehicleGpu::prepareFigure(asset);
        MapBgfxGlobeVehicleGpu gpu;
        expect(prepared && gpu.uploadPart(*prepared, 100000) == MapBgfxGlobeVehicleGpu::Upload::Continues, "begun");
    }
    expect(bgfx::mock::destroyed_textures == bgfx::mock::created_textures, "nothing left of half a figure");
    asset = photographed();
    bgfx::mock::reset();
    bgfx::mock::fail_texture_after = 0;
    {
        const MapBgfxGlobeVehicleGpu::PreparedPointer prepared = MapBgfxGlobeVehicleGpu::prepareFigure(asset);
        MapBgfxGlobeVehicleGpu gpu;
        MapBgfxGlobeVehicleGpu::Upload state = MapBgfxGlobeVehicleGpu::Upload::Continues;
        while (prepared && state == MapBgfxGlobeVehicleGpu::Upload::Continues)
            state = gpu.uploadPart(*prepared, 1000000);
        expect(state == MapBgfxGlobeVehicleGpu::Upload::Failed && draw(gpu) == 0, "a full graphics card is said");
    }
    bgfx::mock::fail_texture_after = -1;
}
}
int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    uploadInParts();
    const MapGlobeVehicleAsset asset = fixture();
    bgfx::mock::reset();
    {
        MapBgfxGlobeVehicleGpu gpu;
        expect(draw(gpu) == 0, "empty renderer");
        expect(gpu.upload(asset), "upload shared mesh nodes");
        expect(bgfx::mock::created_static_vertex_buffers == 4, "four node primitive batches");
        expect(draw(gpu) == 4, "draw all batches");
        const auto &submissions = bgfx::mock::submissions;
        expect(submissions.size() == 4, "four submissions");
        if (submissions.size() == 4) {
            for (unsigned i = 0; i < 4; ++i) {
                expect(bool(submissions[i].state & BGFX_STATE_WRITE_Z) == (i < 2), "opaque depth writes first");
                expect(bool(submissions[i].state & BGFX_STATE_BLEND_ALPHA) == (i >= 2), "transparent batches last");
            }
        }
        expect(draw(gpu) == 4 && bgfx::mock::created_static_vertex_buffers == 4 && bgfx::mock::created_textures == 4, "repeated draws reuse resources");
        bgfx::mock::submissions.clear();
        expect(gpu.draw(1,{1},{2},{3},QMatrix4x4{},nullptr,{4},QVector3D(0,0,1),{5})==2,
            "silhouette mask casts only opaque batches");
        expect(bgfx::mock::submissions.size()==2,"two mask submissions");
        for (const auto &submission : bgfx::mock::submissions)
            expect(submission.state == (BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A
                | BGFX_STATE_WRITE_Z | BGFX_STATE_DEPTH_TEST_LEQUAL),
                "silhouette overwrites alpha without blending and keeps the nearest depth");
        expect(gpu.draw(1,{1},{2},{3},QMatrix4x4{},nullptr,BGFX_INVALID_HANDLE,QVector3D(0,0,1),{5})==0,
            "mask requires black-albedo lighting path");
        expect(gpu.draw(0, {0xffff}, {2}, {3}, QMatrix4x4{}) == 0, "invalid program rejected");
        expect(gpu.upload(asset), "replacement upload");
        expect(bgfx::mock::destroyed_static_vertex_buffers == 4 && bgfx::mock::destroyed_textures == 4, "replacement releases old resources");
        gpu.clear();
        balanced();
        gpu.clear();
        balanced();
        expect(draw(gpu) == 0, "clear removes submissions");
        expect(gpu.upload(asset), "upload after clear");
    }
    balanced();
    for (int failure = 0; failure < 4; ++failure) {
        for (bool texture : {false, true}) {
            bgfx::mock::reset();
            if (texture) bgfx::mock::fail_texture_after = failure;
            else bgfx::mock::fail_static_vertex_after = failure;
            MapBgfxGlobeVehicleGpu gpu;
            expect(!gpu.upload(asset), "allocation failure rejected");
            balanced();
            expect(draw(gpu) == 0, "failed upload leaves no batches");
            bgfx::mock::fail_texture_after = -1;
            bgfx::mock::fail_static_vertex_after = -1;
            expect(gpu.upload(asset), "recovery after allocation failure");
            gpu.clear();
            balanced();
        }
    }
    bgfx::mock::reset();
    {
        MapBgfxGlobeVehicleGpu gpu;
        MapGlobeVehicleAsset invalid = asset;
        invalid.meshes[0][1].indices[0] = 999;
        expect(!gpu.upload(invalid), "invalid index rejected after partial upload");
        balanced();
        expect(draw(gpu) == 0, "invalid asset leaves no batches");
    }
    bgfx::mock::reset();
    {
        const auto model = wheelFixture();
        const auto rig = mapGlobeVehicleWheelRig(model);
        expect(bool(rig), "four named wheel subtrees recognized");
        if (!rig) return 1;
        expect(rig->nodeWheel[2] == 3 && rig->nodeWheel[4] == 0 &&
            rig->nodeWheel[6] == 2 && rig->nodeWheel[8] == 1, "named wheel order independent of scene order");
        expect(std::abs(rig->collisionShape.wheels[0].radius-0.8)<1e-5 &&
            std::abs(rig->collisionShape.wheels[0].halfWidth-0.3)<1e-5, "tire geometry derived from indexed vertices");
        MapGlobeVehicleAsset incomplete = model;
        incomplete.nodes[1].name = QStringLiteral("missing");
        expect(!mapGlobeVehicleWheelRig(incomplete), "incomplete rig is rigid fallback");
        MapGlobeVehicleAsset duplicate = model;
        duplicate.nodes[1].name = QStringLiteral("wheel_FL");
        expect(!mapGlobeVehicleWheelRig(duplicate), "duplicate wheel name rejected");
        MapBgfxGlobeVehicleGpu gpu;
        expect(gpu.upload(model) && gpu.wheelRig().has_value(), "rigged GPU upload");
        bgfx::mock::capture_matrix_uniform = 2;
        aowis::physics::VehicleWheelStates wheels;
        for (std::size_t i=0; i<wheels.size(); ++i)
            wheels[i].suspensionLength = aowis::physics::vehicleWheelSuspension(rig->collisionShape.wheels[i].radius).nominalLength;
        wheels[0].rotationAngle = std::numbers::pi / 2;
        wheels[0].suspensionLength -= 0.05;
        wheels[1].rotationAngle = -std::numbers::pi / 2;
        expect(gpu.draw(0,{1},{2},{3},QMatrix4x4{},&wheels)==5,"one chassis and four independently submitted wheels");
        const auto &matrices = bgfx::mock::captured_matrices;
        expect(matrices.size()==5, "one matrix per batch");
        if (matrices.size()==5)
        {
            const auto mapped = [](const std::array<float,16> &m, QVector3D p) {
                return QVector3D(m[0]*p.x()+m[4]*p.y()+m[8]*p.z()+m[12],
                    m[1]*p.x()+m[5]*p.y()+m[9]*p.z()+m[13],
                    m[2]*p.x()+m[6]*p.y()+m[10]*p.z()+m[14]);
            };
            const QVector3D fl(-0.95f,0.9f,0.8f), fr(0.95f,0.9f,0.8f);
            expect((mapped(matrices[2],fl)-fl-QVector3D(0,0,0.05f)).length()<1e-5f,"mirrored left pivot travels vertically");
            expect((mapped(matrices[2],fl+QVector3D(0,0,0.8f))-fl-QVector3D(0,0.8f,0.05f)).length()<1e-5f,"forward rolling moves tire top forward");
            expect((mapped(matrices[4],fr+QVector3D(0,0,0.8f))-fr-QVector3D(0,-0.8f,0)).length()<1e-5f,"reverse right wheel independently rotates");
            expect(mapped(matrices[0],fl)==fl && mapped(matrices[1],fl)==fl,"chassis and stationary rear wheel stay fixed");
        }
        const auto visibleMatrices = bgfx::mock::captured_matrices;
        bgfx::mock::captured_matrices.clear();
        expect(gpu.draw(1,{1},{2},{3},QMatrix4x4{},&wheels,{4},QVector3D(0,0,1),{5})==5,
            "chassis and all four wheels cast");
        expect(bgfx::mock::captured_matrices==visibleMatrices,
            "mask and visible vehicle share exactly the articulated transforms");
        expect(draw(gpu)==5 && bgfx::mock::created_static_vertex_buffers==5,"per-vehicle transforms never reupload meshes");
        // Drawing a different, unsimulated instance must not inherit the previous wheels.
        expect(bgfx::mock::captured_matrices.back()[0]==1 &&
               bgfx::mock::captured_matrices.back()[13]==0,"no wheel state means rest pose");
        gpu.clear();
        expect(!gpu.wheelRig(),"clear removes rig");
        balanced();
    }
    bgfx::mock::reset();
    {
        const MapGlobeVehicleAsset model = entranceFixture();
        const auto rig = mapGlobeVehicleEntranceRig(model);
        expect(bool(rig),"complete named entrance rig");
        if (!rig) return 1;
        expect(!rig->rearAvailable,"older front-only rig stays compatible");
        expect(rig->nodePart[0]==-1 && rig->nodePart[3]==2 && rig->nodePart[4]==2
            && rig->nodePart[5]==3,"named subtree inherits the moving part");
        MapGlobeVehicleAsset incomplete = model;
        incomplete.nodes[9].name = QStringLiteral("missing");
        expect(!mapGlobeVehicleEntranceRig(incomplete),"missing strut disables whole entrance");
        MapGlobeVehicleAsset misplaced = model;
        misplaced.nodes[5].parent = 0;
        expect(!mapGlobeVehicleEntranceRig(misplaced),"extension must descend from ladder");
        MapGlobeVehicleAsset nonplanar = model;
        nonplanar.nodes[7].transform.translate(.1f,0,0);
        expect(!mapGlobeVehicleEntranceRig(nonplanar),"incompatible strut plane rejected");
        const auto bounds = mapGlobeVehicleBounds(model);
        expect(bool(bounds),"rest bounds exist");
        if (!bounds) return 1;
        const MapGlobeEntrancePose open = mapGlobeEntrancePose(MapGlobeEntranceTimes.back());
        const MapGlobeVehicleBounds extended = mapGlobeVehicleEntranceBounds(*bounds,*rig,open);
        expect(extended.maximum.z > bounds->maximum.z,"deployed geometry enlarges shadow receiver bounds");
        const MapGlobeEntranceTransforms motion = mapGlobeEntranceTransforms(rig->pivots,open);
        for (std::size_t i=0;i<mapGlobeEntranceIndex(MapGlobeEntrancePart::RearUpper);++i)
        {
            const auto &b = rig->enuBounds[i];
            for (double x : {b.minimum.x,b.maximum.x})
                for (double y : {b.minimum.y,b.maximum.y})
                    for (double z : {b.minimum.z,b.maximum.z})
                    {
                        const auto v = motion[i].map({x,y,z});
                        expect(v.x >= extended.minimum.x-1e-6 && v.x <= extended.maximum.x+1e-6
                            && v.z >= extended.minimum.y-1e-6 && v.z <= extended.maximum.y+1e-6
                            && v.y >= extended.minimum.z-1e-6 && v.y <= extended.maximum.z+1e-6,
                            "shadow bounds contain transformed entrance corner");
                    }
        }
        MapBgfxGlobeVehicleGpu gpu;
        expect(gpu.upload(model) && gpu.entranceRig().has_value(),"entrance GPU upload");
        bgfx::mock::capture_matrix_uniform = 2;
        expect(gpu.draw(0,{1},{2},{3},QMatrix4x4{},nullptr,{4},QVector3D(0,0,1),BGFX_INVALID_HANDLE,open)==9,
            "static hull and eight articulated mesh batches");
        const auto visible = bgfx::mock::captured_matrices;
        expect(visible.size()==9,"one matrix per batch");
        if (visible.size()==9)
        {
            expect(visible[0][0]==1 && visible[0][5]==1 && visible[0][10]==1
                && visible[0][12]==0 && visible[0][13]==0 && visible[0][14]==0,"fixed hull matrix");
            for (std::size_t i=0;i<mapGlobeEntranceIndex(MapGlobeEntrancePart::RearUpper);++i)
            {
                const auto &m = visible[i+1];
                const auto p = motion[i].map({.1,.2,.3});
                expect(std::abs(m[0]*.1+m[4]*.2+m[8]*.3+m[12]-p.x)<1e-5
                    && std::abs(m[1]*.1+m[5]*.2+m[9]*.3+m[13]-p.y)<1e-5
                    && std::abs(m[2]*.1+m[6]*.2+m[10]*.3+m[14]-p.z)<1e-5,
                    "GPU matrix maps rest vertex with the correct articulated transform");
            }
        }
        bgfx::mock::captured_matrices.clear();
        expect(gpu.draw(1,{1},{2},{3},QMatrix4x4{},nullptr,{4},QVector3D(0,0,1),{5},open)==9,
            "animated silhouette");
        expect(bgfx::mock::captured_matrices==visible,"visible and shadow entrance poses match");
        bgfx::mock::captured_matrices.clear();
        expect(draw(gpu)==9,"different instance in rest pose");
        for (const auto &m : bgfx::mock::captured_matrices)
            expect(m[0]==1 && m[5]==1 && m[10]==1 && m[12]==0 && m[13]==0 && m[14]==0,
                "closed instance does not inherit animated matrices");
        expect(bgfx::mock::created_static_vertex_buffers==9,"motion did not reupload geometry");
        expect(gpu.upload(incomplete) && !gpu.entranceRig(),"partial rig uploads statically");
        bgfx::mock::captured_matrices.clear();
        expect(gpu.draw(0,{1},{2},{3},QMatrix4x4{},nullptr,{4},QVector3D(0,0,1),BGFX_INVALID_HANDLE,open)==9,
            "partial rig still renders");
        for (const auto &m : bgfx::mock::captured_matrices)
            expect(m[0]==1 && m[5]==1 && m[10]==1 && m[12]==0 && m[13]==0 && m[14]==0,
                "incomplete rig is entirely static");
        // A complete classic split rear rig; named subtrees include
        // the nested ladder and four independent support cable segments.
        MapGlobeVehicleAsset rearModel = model;
        const auto rearNode = [&](const char *name,int parent,QVector3D pivot) {
            MapGlobeVehicleNode node;
            node.name=QString::fromLatin1(name);
            node.parent=parent;
            node.mesh=0;
            node.transform.translate(pivot);
            rearModel.nodes.append(node);
        };
        rearNode("door_rear_upper",0,{0,2.273f,-1.625f});
        rearNode("door_rear_lower",0,{0,1.300f,-1.635f});
        rearNode("door_rear_ladder",11,{0,1.815f,-1.680f});
        rearNode("door_rear_ladder_extension",12,{0,1.355f,-1.735f});
        rearNode("door_rear_strut_left_body",0,{-.603f,1.86f,-1.52f});
        rearNode("door_rear_strut_left_rod",0,{-.603f,2.11f,-1.585f});
        rearNode("door_rear_strut_right_body",0,{.603f,1.86f,-1.52f});
        rearNode("door_rear_strut_right_rod",0,{.603f,2.11f,-1.585f});
        rearNode("door_rear_cable_left_fixed",0,{-.565f,1.805f,-1.53f});
        rearNode("door_rear_cable_left_moving",0,{-.565f,1.805f,-1.57f});
        rearNode("door_rear_cable_right_fixed",0,{.565f,1.805f,-1.53f});
        rearNode("door_rear_cable_right_moving",0,{.565f,1.805f,-1.57f});
        const auto rearRig = mapGlobeVehicleEntranceRig(rearModel);
        expect(rearRig && rearRig->rearAvailable,"split rear rig detected");
        if (!rearRig || !rearRig->rearAvailable) return 1;
        MapGlobeVehicleAsset partialRear = rearModel;
        partialRear.nodes.back().name = QStringLiteral("missing_cable");
        const auto partialRig = mapGlobeVehicleEntranceRig(partialRear);
        expect(partialRig && !partialRig->rearAvailable,"partial rear rig stays static");
        const auto rearBounds = mapGlobeVehicleBounds(rearModel);
        if (!rearBounds) return 1;
        const auto rearPose = mapGlobeRearEntrancePose(MapGlobeRearEntranceSeconds);
        const auto rearMotion = mapGlobeEntranceTransforms(rearRig->pivots,rearPose);
        const auto extendedRear = mapGlobeVehicleEntranceBounds(*rearBounds,*rearRig,rearPose);
        expect(extendedRear.minimum.z < rearBounds->minimum.z,"deployed rear rig expands shadow bounds");
        expect(gpu.upload(rearModel),"rear rig GPU upload");
        bgfx::mock::captured_matrices.clear();
        constexpr std::size_t batches=1+MapGlobeEntrancePartCount;
        expect(gpu.draw(0,{1},{2},{3},QMatrix4x4{},nullptr,{4},QVector3D(0,0,1),BGFX_INVALID_HANDLE,rearPose)==batches,
            "all rear parts rendered separately");
        const auto rearMatrices = bgfx::mock::captured_matrices;
        if (rearMatrices.size()!=batches) return 1;
        for (std::size_t i=0;i<MapGlobeEntrancePartCount;++i)
        {
            const auto &m=rearMatrices[i+1];
            const auto p=rearMotion[i].map({.1,.2,.3});
            expect(std::abs(m[0]*.1+m[4]*.2+m[8]*.3+m[12]-p.x)<1e-5
                && std::abs(m[1]*.1+m[5]*.2+m[9]*.3+m[13]-p.y)<1e-5
                && std::abs(m[2]*.1+m[6]*.2+m[10]*.3+m[14]-p.z)<1e-5,"split rig GPU matrix");
        }
        bgfx::mock::captured_matrices.clear();
        expect(gpu.draw(1,{1},{2},{3},QMatrix4x4{},nullptr,{4},QVector3D(0,0,1),{5},rearPose)==batches,
            "rear shadow geometry submitted");
        expect(bgfx::mock::captured_matrices==rearMatrices,"rear visible and shadow transforms match");
        expect(gpu.upload(rearModel, false) && !gpu.entranceRig() && !gpu.wheelRig(),
            "visual-only vehicle upload does not create SHERP articulation");
        bgfx::mock::captured_matrices.clear();
        expect(gpu.draw(0,{1},{2},{3},QMatrix4x4{},nullptr,{4},QVector3D(0,0,1),BGFX_INVALID_HANDLE,rearPose)>0,
            "visual-only vehicle draws");
        for (const auto &m : bgfx::mock::captured_matrices)
            expect(m[0]==1 && m[5]==1 && m[10]==1 && m[12]==0 && m[13]==0 && m[14]==0,
                "visual-only vehicle ignores SHERP entrance motion");
        gpu.clear();
        expect(!gpu.entranceRig(),"clear releases entrance rig");
        balanced();
    }
    bgfx::mock::reset();
    {
        // With lighting: its own program, the shadow map next to the colour,
        // and a comparing sampler that always has a depth texture.
        const MapGlobeVehicleAsset wheeled = wheelFixture();
        MapBgfxGlobeVehicleGpu gpu;
        expect(gpu.upload(wheeled),"upload for lighting");
        MapBgfxGlobeVehicleLighting lighting;
        MapBgfxGlobeVehicleLighting::Scene scene;
        expect(gpu.draw(0,{1},{2},{3},QMatrix4x4{},nullptr,{4},QVector3D(0,0,1),BGFX_INVALID_HANDLE,{},&lighting,scene) > 0
            && bgfx::mock::submissions.back().program == 1,"lighting that is not ready falls back");
        expect(!lighting.initialize(nullptr) && !lighting.ready(),"no loader");
        expect(lighting.initialize(&loadLightingProgram) && lighting.ready(),"lighting ready");
        bgfx::mock::texture_bindings.clear();
        bgfx::mock::submissions.clear();
        const unsigned draws = gpu.draw(0,{1},{2},{3},QMatrix4x4{},nullptr,{4},QVector3D(0,0,1),BGFX_INVALID_HANDLE,{},&lighting,scene);
        expect(draws > 0 && bgfx::mock::submissions.size() == draws,"lit draws");
        for (const bgfx::mock::Submission &submission : bgfx::mock::submissions)
            expect(submission.program == 777,"lighting program");
        unsigned compared = 0;
        for (const bgfx::mock::TextureBinding &binding : bgfx::mock::texture_bindings)
            if (binding.stage == 1 && binding.texture != 0xffff && (binding.flags & std::uint32_t(BGFX_SAMPLER_COMPARE_LEQUAL)))
                ++compared;
        expect(compared == draws,"a depth texture for every draw");
        scene.shadow_count = 2;
        scene.shadow_depth = {55};
        bgfx::mock::texture_bindings.clear();
        gpu.draw(0,{1},{2},{3},QMatrix4x4{},nullptr,{4},QVector3D(0,0,1),BGFX_INVALID_HANDLE,{},&lighting,scene);
        expect(bgfx::mock::texture_bindings.front().texture == 55 || bgfx::mock::texture_bindings.back().texture == 55
            || bgfx::mock::texture_bindings[1].texture == 55,"shadow map bound");
        // The mask pass keeps the plain program.
        bgfx::mock::submissions.clear();
        gpu.draw(0,{1},{2},{3},QMatrix4x4{},nullptr,{4},QVector3D(0,0,1),{5},{},&lighting,scene);
        expect(bgfx::mock::submissions.front().program == 1,"silhouette with the plain program");
        const unsigned programs = bgfx::mock::destroyed_programs;
        lighting.release();
        expect(bgfx::mock::destroyed_programs == programs+1 && bgfx::mock::created_uniforms == bgfx::mock::destroyed_uniforms,
            "lighting resources released");
    }
    bgfx::mock::reset();
    {
        // A skinned triangle: up and forward swap between GLB and GPU axes.
        MapGlobeVehicleAsset figure;
        MapGlobeVehiclePrimitive skinned;
        skinned.vertices = {{{0,1,0},{0,1,0},{}},{{1,0,0},{0,1,0},{}},{{0,0,2},{0,0,1},{}}};
        skinned.indices = {0,1,2};
        skinned.joints = {{0,1,0,0},{0,0,0,0},{1,0,0,0}};
        skinned.weights = {{.5f,.5f,0,0},{1,0,0,0},{1,0,0,0}};
        figure.meshes = {{skinned}};
        MapGlobeVehicleNode node;
        node.mesh = 0;
        node.transform.translate(9,9,9); // not applied to a skinned mesh
        figure.nodes = {node};
        MapBgfxGlobeVehicleGpu gpu;
        expect(gpu.upload(figure,false),"skinned upload");
        expect(bgfx::mock::created_static_vertex_buffers == 0 && bgfx::mock::created_vertex_buffers == 1
            && bgfx::mock::created_static_index_buffers == 1,"skinned vertices are dynamic and indexed");
        QMatrix4x4 still, moved;
        moved.translate(0,4,2);
        moved.rotate(90,1,0,0); // GLB: up turns to forward
        const std::array<QMatrix4x4,2> joints{still,moved};
        gpu.pose(joints);
        expect(bgfx::mock::vertex_update_history.size() == 1,"one update per batch");
        std::array<float,27> values{};
        expect(bgfx::mock::vertex_update_history.back().bytes.size() == sizeof(values),"all vertices updated");
        std::memcpy(values.data(),bgfx::mock::vertex_update_history.back().bytes.data(),sizeof(values));
        const std::function<bool(std::size_t,float)> at = [&](std::size_t i,float v) { return std::abs(values[i]-v) < 1e-5f; };
        // Vertex 0: half (0,1,0), half (0,4,3) in GLB; vertex 2: (0,2,2).
        expect(at(0,0) && at(1,1.5f) && at(2,2.5f),"blended position in GPU axes");
        expect(at(4,std::sqrt(.5f)) && at(5,std::sqrt(.5f)),"blended normal has unit length");
        expect(at(9,1) && at(10,0) && at(11,0),"vertex on the resting joint stays");
        expect(at(18,0) && at(19,2) && at(20,2),"vertex on the moving joint");
        expect(draw(gpu) == 1 && bgfx::mock::submissions.back().indexed,"indexed draw");
        // Simulated cloth replaces the skinned places, if it is complete.
        figure.meshes[0][0].clothFreedom = {0,.1f,.2f};
        expect(gpu.upload(figure,false),"cloth upload");
        const std::array<MapBgfxGlobeVehicleGpu::PosedVertex,3> cloth{{{{1,2,3},{0,1,0}},{{4,5,6},{0,0,1}},{{7,8,9},{1,0,0}}}};
        gpu.pose(joints,cloth);
        std::memcpy(values.data(),bgfx::mock::vertex_update_history.back().bytes.data(),sizeof(values));
        expect(at(0,1) && at(1,3) && at(2,2) && at(5,1) && at(9,4) && at(10,6) && at(11,5) && at(20,8),"cloth in GPU axes");
        gpu.pose(joints,std::span<const MapBgfxGlobeVehicleGpu::PosedVertex>(cloth.data(),2));
        std::memcpy(values.data(),bgfx::mock::vertex_update_history.back().bytes.data(),sizeof(values));
        expect(at(9,1) && at(19,2) && at(20,2),"incomplete cloth stays on the skeleton");
        {
            // The same figure again: its own pose, everything else shared.
            const unsigned int textures = bgfx::mock::created_textures, released = bgfx::mock::destroyed_textures;
            MapBgfxGlobeVehicleGpu twin;
            expect(twin.uploadLike(gpu),"twin upload");
            expect(bgfx::mock::created_textures == textures && bgfx::mock::created_static_index_buffers == 2
                && bgfx::mock::created_vertex_buffers == 3,"a twin shares images and indices");
            twin.pose(joints);
            expect(draw(twin) == 1,"twin draw");
            gpu.clear();
            expect(bgfx::mock::destroyed_textures == released && draw(twin) == 1,"shared images outlive the first one");
            twin.clear();
            expect(bgfx::mock::destroyed_textures > released,"and go with the last");
        }
        expect(bgfx::mock::destroyed_vertex_buffers == 3 && bgfx::mock::destroyed_static_index_buffers == 2,"skinned buffers released");
    }
    bgfx::mock::reset();
    {
        // The graphics card moves the vertices: only matrices and simulated cloth are sent.
        MapBgfxFigurePosing posing;
        expect(posing.initialize([](const char *vertex, const char *) {
            return bgfx::ProgramHandle{std::uint16_t(QString::fromLatin1(vertex) == QStringLiteral("vs_globe_vehicle_posed") ? 71 : 72)}; }) && posing.ready(),
            "posing programs");
        MapGlobeVehicleAsset figure;
        MapGlobeVehiclePrimitive body;
        body.vertices = {{{0,1,0},{0,1,0},{}},{{1,0,0},{0,1,0},{}},{{0,0,2},{0,0,1},{}}};
        body.indices = {0,1,2};
        body.joints = {{0,1,0,0},{0,0,0,0},{1,0,0,0}};
        body.weights = {{.5f,.5f,0,0},{1,0,0,0},{1,0,0,0}};
        body.material = 0;
        MapGlobeVehiclePrimitive coat = body, strands = body;
        coat.clothFreedom = {0,.1f,.2f};
        // Ten strands of a triangle each around one middle line of three points.
        strands.vertices.clear();
        strands.indices.clear();
        strands.joints.clear();
        strands.weights.clear();
        for (int i = 0; i < 30; ++i) {
            strands.vertices.append({{float(i),0,0},{0,1,0},{}});
            strands.indices.append(quint32(i));
            strands.joints.push_back({0,0,0,0});
            strands.weights.push_back({1,0,0,0});
            strands.fibrePoint.push_back(float(i%3));
        }
        strands.material = 1;
        figure.materials.resize(2);
        figure.materials[1].fibres = true;
        figure.materials[1].alphaMode = QStringLiteral("MASK");
        figure.meshes = {{body,coat,strands}};
        for (int i = 0; i < 2; ++i) {
            MapGlobeVehicleNode node;
            node.mesh = i == 0 ? 0 : -1;
            figure.nodes.append(node);
            figure.skin.nodes.push_back(i);
        }
        figure.skin.fibres.resize(3);
        figure.skin.fibreLengths = {3};
        MapBgfxGlobeVehicleGpu gpu;
        gpu.poseWith(&posing);
        expect(gpu.upload(figure,false) && gpu.posedByCard(),"upload for the graphics card");
        expect(bgfx::mock::created_static_vertex_buffers == 3 && bgfx::mock::created_vertex_buffers == 1,"resting vertices stay, only cloth is sent");
        QMatrix4x4 still, moved;
        moved.translate(0,4,2);
        const std::array<QMatrix4x4,2> joints{still,moved};
        std::vector<MapBgfxGlobeVehicleGpu::PosedVertex> loose(33,{{7,8,9},{0,1,0}});
        const std::array<MapBgfxGlobeVehicleGpu::Bend,3> bends{{{1,0,0,10, 0,1,0,20, 0,0,1,30},{},{}}};
        gpu.pose(joints,loose,bends);
        expect(bgfx::mock::vertex_update_history.size() == 1 && bgfx::mock::vertex_update_history.back().bytes.size() == 3*36,"cloth only");
        expect(bgfx::mock::texture_updates.size() == 1 && bgfx::mock::texture_updates.back().width == 192
            && bgfx::mock::texture_updates.back().height == 1,"one row of matrices");
        std::vector<float> rows(bgfx::mock::texture_updates.back().bytes.size()/sizeof(float));
        std::memcpy(rows.data(),bgfx::mock::texture_updates.back().bytes.data(),rows.size()*sizeof(float));
        // Joint 1 and then, after both joints, the first bend: up and forward swapped.
        expect(rows[12+3] == 0 && rows[12+7] == 2 && rows[12+11] == 4,"joint in GPU axes");
        expect(rows[24+3] == 10 && rows[24+7] == 30 && rows[24+11] == 20,"bend in GPU axes");
        const std::function<std::vector<std::uint16_t>(bool)> programs = [&gpu](bool head) {
            bgfx::mock::submissions.clear();
            gpu.draw(0,{1},{2},{3},QMatrix4x4{},nullptr,{4},QVector3D(0,0,1),BGFX_INVALID_HANDLE,{},nullptr,{},false,head);
            std::vector<std::uint16_t> result;
            for (const bgfx::mock::Submission &one : bgfx::mock::submissions) result.push_back(one.program);
            return result;
        };
        expect(programs(false) == std::vector<std::uint16_t>({72,1,72}),"simulated cloth is drawn as it was sent");
        gpu.poseAgain(joints);
        expect(bgfx::mock::vertex_update_history.size() == 1 && bgfx::mock::texture_updates.size() == 2,"again without cloth");
        gpu.setFibreShare(.3f);
        programs(false);
        expect(bgfx::mock::last_index_count == 9,"three of ten strands");
        gpu.pose(joints);
        expect(programs(false) == std::vector<std::uint16_t>({72,72,72}) && bgfx::mock::vertex_update_history.size() == 1,"carried by the skeleton");
        {
            MapBgfxGlobeVehicleGpu twin;
            expect(twin.uploadLike(gpu) && twin.posedByCard() && bgfx::mock::created_static_vertex_buffers == 3,"a twin shares the vertices");
            MapGlobeFigureOutfit outfit;
            outfit.without = {1};
            outfit.colors[0] = {.5f,.25f,0};
            MapBgfxGlobeVehicleGpu other_twin;
            expect(other_twin.uploadLike(gpu,outfit) && bgfx::mock::created_static_vertex_buffers == 3,"another variant as well");
            bgfx::mock::submissions.clear();
            const unsigned parts = other_twin.draw(0,{1},{2},{3},QMatrix4x4{});
            expect(parts == 2 && bgfx::mock::submissions.size() == 2,"without the part that it does not wear");
            gpu.clear();
            expect(bgfx::mock::destroyed_static_vertex_buffers == 0,"which outlive the first one");
        }
        expect(bgfx::mock::destroyed_static_vertex_buffers == 3 && bgfx::mock::destroyed_textures == bgfx::mock::created_textures
            && bgfx::mock::destroyed_vertex_buffers == bgfx::mock::created_vertex_buffers,"all released");
        posing.release();
        expect(bgfx::mock::destroyed_programs == 2 && bgfx::mock::destroyed_uniforms == 2,"posing released");
    }
    bgfx::mock::reset();
    {
        // A photo-textured figure: colour and detail (relief, roughness, skin)
        // with all smaller sizes, the detail on its own stage.
        MapGlobeVehicleAsset photo;
        MapGlobeVehiclePrimitive triangle;
        triangle.vertices = {{{0,1,0},{0,1,0},{}},{{1,0,0},{0,1,0},{}},{{0,0,2},{0,0,1},{}}};
        triangle.indices = {0,1,2};
        triangle.material = 0;
        QImage colour(128,64,QImage::Format_RGBA8888), relief(16,16,QImage::Format_RGBA8888), rough(8,8,QImage::Format_RGBA8888);
        colour.fill(Qt::red);
        relief.fill(QColor(128,128,255));
        rough.fill(QColor(0,90,0,200));
        photo.images = {colour,relief,rough};
        MapGlobeVehicleMaterial material;
        material.baseColorImage = 0;
        material.normalImage = 1;
        material.roughnessImage = 2;
        material.skinInRoughnessAlpha = true;
        photo.materials = {material};
        photo.meshes = {{triangle}};
        MapGlobeVehicleNode node;
        node.mesh = 0;
        photo.nodes = {node};
        MapBgfxGlobeVehicleGpu gpu;
        expect(gpu.upload(photo,false),"photo upload");
        // 128x64 down to 1x1 and 16x16 down to 1x1, four bytes each.
        const unsigned expected = 4*(128*64+64*32+32*16+16*8+8*4+4*2+2*1+1) + 4*(256+64+16+4+1);
        expect(bgfx::mock::created_textures == 2 && bgfx::mock::texture_mips == 2
            && bgfx::mock::created_texture_bytes == expected,"complete mip chains");
        // Skin and its thinness share a channel: its share below the middle,
        // how thin it is above. Only skin can be thin.
        const std::function<int(int,int,bool)> packed = [&photo](int skin, int red, bool measured) {
            QImage surface(8,8,QImage::Format_RGBA8888);
            surface.fill(QColor(red,90,0,skin));
            photo.images[2] = surface;
            photo.materials[0].thinnessInRoughnessRed = measured;
            MapBgfxGlobeVehicleGpu other;
            expect(other.upload(photo,false),"skin upload");
            return bgfx::mock::last_texture.size() > 3 ? int(bgfx::mock::last_texture[3]) : -1;
        };
        expect(packed(255,255,false) == 127 && packed(100,255,false) == 50,"thinness only if it was measured");
        expect(packed(255,200,true) == 228 && packed(255,255,true) == 255,"thin skin");
        expect(packed(255,0,true) == 127 && packed(100,255,true) == 50,"thick skin and cloth");
        photo.images[2] = rough;
        photo.materials[0].thinnessInRoughnessRed = false;
        MapBgfxGlobeVehicleLighting lighting;
        expect(lighting.initialize(&loadLightingProgram),"lighting for photos");
        for (int pass = 0; pass < 2; ++pass) {
            bgfx::mock::texture_bindings.clear();
            gpu.draw(0,{1},{2},{3},QMatrix4x4{},nullptr,{4},QVector3D(0,0,1),BGFX_INVALID_HANDLE,{},&lighting,{});
            std::uint16_t albedo = 0xffff, detail = 0xffff;
            for (const bgfx::mock::TextureBinding &binding : bgfx::mock::texture_bindings) {
                if (binding.stage == 0) albedo = binding.texture;
                if (binding.stage == 2) detail = binding.texture;
            }
            // Without own detail a neutral texture is bound instead.
            expect(detail != 0xffff && (pass == 0) == (detail == albedo+1),"detail texture bound");
            if (pass > 0) break;
            photo.materials[0].normalImage = photo.materials[0].roughnessImage = -1;
            expect(gpu.upload(photo,false),"plain upload");
        }
        // Fibres with a soft edge are drawn as coverage and keep it out of the
        // window's alpha; without the lighting shader it is cut as usual.
        photo.materials[0].fibres = true;
        photo.materials[0].alphaMode = QStringLiteral("MASK");
        expect(gpu.upload(photo,false),"fibres upload");
        for (bool lit : {true,false}) {
            bgfx::mock::submissions.clear();
            gpu.draw(0,{1},{2},{3},QMatrix4x4{},nullptr,{4},QVector3D(0,0,1),BGFX_INVALID_HANDLE,{},lit ? &lighting : nullptr,{});
            expect(bgfx::mock::submissions.size() == 1
                && bool(bgfx::mock::submissions[0].state & BGFX_STATE_BLEND_ALPHA_TO_COVERAGE) == lit
                && bool(bgfx::mock::submissions[0].state & BGFX_STATE_WRITE_A) != lit
                && bool(bgfx::mock::submissions[0].state & BGFX_STATE_WRITE_Z),"fibres coverage");
        }
        gpu.clear();
        lighting.release();
        expect(bgfx::mock::created_textures == bgfx::mock::destroyed_textures,"photo textures released");
    }
    return failures == 0 ? 0 : 1;
}
