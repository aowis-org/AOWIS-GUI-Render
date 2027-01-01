#ifndef MAP_GLOBE_VEHICLE_ASSET_H
#define MAP_GLOBE_VEHICLE_ASSET_H

#include "map/render/map_globe_figure_config.h"
#include "map/render/map_globe_vehicle_collision.h"

#include <functional>
#include <vector>
#include <array>

#include <QImage>
#include <QMatrix4x4>
#include <QQuaternion>
#include <QString>
#include <QVector>
#include <QVector2D>
#include <QVector3D>
#include <QVector4D>

struct MapGlobeVehicleVertex {
    QVector3D position;
    QVector3D normal;
    QVector2D uv;
};
struct MapGlobeVehiclePrimitive {
    QVector<MapGlobeVehicleVertex> vertices;
    QVector<quint32> indices;
    int material = -1;
    // Per vertex for a skinned mesh, otherwise empty: up to four slots of
    // the asset's skin with weights adding up to one.
    std::vector<std::array<quint8,4>> joints;
    std::vector<std::array<float,4>> weights;
    // Per vertex for a cloth, otherwise empty: how many metres it may get
    // away from where the skeleton carries it, 0 where it is fixed.
    std::vector<float> clothFreedom;
    std::vector<float> clothSoftness; // empty, or 0..1 per vertex
    // After mapGlobeRefineCloth(): the last vertices lie between two of the others
    // each, and these are the triangles without them. Otherwise empty.
    std::vector<std::array<quint32,2>> clothBetween;
    std::vector<quint32> clothTriangles;
    // Per vertex for fibres, otherwise empty: place along the points of the
    // skin's fibres, between two of them if fractional; negative if it is fixed.
    std::vector<float> fibrePoint;
};
struct MapGlobeVehicleMaterial {
    QString name;
    QVector4D baseColor{1,1,1,1};
    int baseColorImage = -1;
    QString alphaMode = QStringLiteral("OPAQUE");
    float alphaCutoff = 0.5f;
    bool doubleSided = false;
    float metallic = 1.0f;
    float roughness = 1.0f;
    QVector3D emission;
    // KHR_materials_iridescence, without its textures: a thin film whose
    // colours change with the angle. Strength, thinnest and thickest [nm], index.
    QVector4D film{0.0f, 100.0f, 400.0f, 1.3f};
    // Photo-textured materials only, -1 without: tangent-space relief, and
    // roughness (green) as a factor of the one above.
    int normalImage = -1;
    int roughnessImage = -1;
    // The alpha of the roughness image is the share of living skin.
    bool skinInRoughnessAlpha = false;
    // Its red says how thin the skin is there: exp(-thickness / 10 mm).
    bool thinnessInRoughnessRed = false;
    // Fibres along v of the texture. Its roughness image holds how
    // each strand differs (green) and how open it lies (alpha).
    bool fibres = false;
    // An eyeball: radius of the iris around the middle of the texture, 0 for
    // everything else, -1 for the shade that the lids throw on it.
    float eye = 0.0f;
};
struct MapGlobeVehicleNode {
    QString name;
    int mesh = -1;
    QMatrix4x4 transform;
    int parent = -1; // index in flattened, parent-before-child scene
    // The same transform relative to the parent, the pose without a clip.
    QVector3D translation;
    QQuaternion rotation;
    QVector3D scale{1,1,1};
};
// Skeleton of a skinned figure, slots as used by the primitives.
struct MapGlobeVehicleSkin {
    std::vector<int> nodes; // index into the flattened nodes
    std::vector<QMatrix4x4> inverseBind;
    // Parts of the body that keep cloth out, ends in the rest pose.
    struct Collider {
        int slot = 0;
        QVector3D from, to;
        float radius = 0;
        bool fibres = false; // keeps out fibres instead of cloth
    };
    std::vector<Collider> clothColliders;
    float clothStiffness = 0.5f; // 0 falls softly to 1 stiff like canvas
    // Middle lines of the strands of fibres, root to tip, one after the other.
    struct FibrePoint {
        QVector3D position;
        std::array<quint8,4> joints{};
        std::array<float,4> weights{};
        float freedom = 0;
    };
    std::vector<FibrePoint> fibres;
    std::vector<quint32> fibreLengths;
};
struct MapGlobeVehicleClipChannel {
    enum class Path { Translation, Rotation, Scale };
    int node = -1;
    Path path = Path::Rotation;
    bool step = false;
    std::vector<float> times; // seconds from the start of the clip
    std::vector<QVector4D> values; // rotations as x, y, z, w
};
struct MapGlobeVehicleClip {
    QString name;
    float duration = 0;
    float stride = 0; // ground covered by one loop of a gait [m], 0 if unknown
    float takeoff = 0; // when a jump leaves the ground and touches it again [s], 0 if unknown
    float landing = 0;
    std::vector<MapGlobeVehicleClipChannel> channels;
};
struct MapGlobeVehicleAsset {
    QVector<QVector<MapGlobeVehiclePrimitive>> meshes;
    QVector<MapGlobeVehicleNode> nodes;
    QVector<MapGlobeVehicleMaterial> materials;
    QVector<QImage> images;
    MapGlobeVehicleSkin skin; // empty without a skeleton
    std::vector<MapGlobeVehicleClip> clips;
    MapGlobeFigureConfig config; // what some of them are for, from another file
};
// Part of a visible suspension that follows one wheel, in the GPU's ENU
// convention. A point p rises by (share + dot(shareGradient, p)) times the
// travel of the wheel: nothing at the frame, all of it at the wheel. So arms
// swing and springs compress with a single matrix per part.
struct MapGlobeSuspensionPart {
    int wheel = -1;
    float share = 1;
    QVector3D shareGradient;
    QMatrix4x4 transform(double wheel_up_m) const;
};
// Full four-wheel rig, in physics order FL, FR, RL, RR. A missing or
// ambiguous named wheel disables articulation for the whole asset.
struct MapGlobeVehicleWheelRig {
    QVector<int> nodeWheel; // -1 for chassis, otherwise wheel slot
    std::array<QVector3D, 4> pivots; // accumulated GLB coordinates
    aowis::physics::VehicleCollisionShape collisionShape;
    // Bike steering subtree, and lower fork subtree following suspension.
    QVector<bool> nodeSteering;
    QVector<bool> nodeFrontSuspension;
    QVector3D steeringPivot;
    QVector3D steeringAxis;
    // Moving suspension of a buggy or motorcycle whose model provides it (see
    // docs/host-integration.md); -1 for all other nodes.
    QVector<int> nodeSuspension;
    std::vector<MapGlobeSuspensionPart> suspensionParts;
};
std::optional<MapGlobeVehicleWheelRig> mapGlobeVehicleWheelRig(const MapGlobeVehicleAsset &asset);
std::optional<MapGlobeVehicleWheelRig> mapGlobeBuggyWheelRig(const MapGlobeVehicleAsset &asset);
std::optional<MapGlobeVehicleWheelRig> mapGlobeMotorbikeWheelRig(const MapGlobeVehicleAsset &asset);
// A complete front entrance with an optional split rear rig. Node slots include each named part's
// descendants, not just its root mesh. Pivots and per-part rest bounds
// are in the GPU's ENU convention; absent/ambiguous rigs stay static.
struct MapGlobeVehicleEntranceRig
{
    QVector<int> nodePart;
    MapGlobeEntrancePivots pivots{};
    std::array<MapGlobeVehicleBounds, MapGlobeEntrancePartCount> enuBounds{};
    bool rearAvailable = false;
};
std::optional<MapGlobeVehicleEntranceRig> mapGlobeVehicleEntranceRig(const MapGlobeVehicleAsset &asset);
// Conservative visual-only bounds (GLB axes) for the animated shadow.
// Physics must continue to use the original closed asset bounds.
MapGlobeVehicleBounds mapGlobeVehicleEntranceBounds(const MapGlobeVehicleBounds &closed,
    const MapGlobeVehicleEntranceRig &rig, const MapGlobeEntrancePose &pose);
// Loads embedded, uncompressed GLB 2.0 triangle meshes. Node transforms are
// accumulated in asset space; mesh data is shared between node instances.
bool mapGlobeLoadVehicleAsset(const QString &path, MapGlobeVehicleAsset &asset, QString &error);
// `progress` hears from 0 to 1 how far it is, from several threads, and returns
// false to give up.
bool mapGlobeLoadVehicleAsset(const QByteArray &glb, MapGlobeVehicleAsset &asset, QString &error,
                              const std::function<bool(double)> &progress = {});
// Exact bounds of the indexed, node-transformed model vertices; unreferenced
// vertices and non-mesh scene nodes cannot enlarge the collider.
std::optional<MapGlobeVehicleBounds> mapGlobeVehicleBounds(const MapGlobeVehicleAsset &asset);
#endif
