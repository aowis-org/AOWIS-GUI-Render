#ifndef MAP_BGFX_GLOBE_VEHICLE_GPU_H
#define MAP_BGFX_GLOBE_VEHICLE_GPU_H

#include "map/render/map_globe_character_cloth.h"
#include "map/render/map_globe_figure_variant.h"
#include "map/render/map_globe_vehicle_asset.h"
#include "map/bgfx/map_bgfx_figure_posing.h"
#include "map/bgfx/map_bgfx_globe_vehicle_lighting.h"
#include <bgfx/bgfx.h>
#include <array>
#include <functional>
#include <memory>
#include <span>
#include <vector>

// Owns static vehicle GPU resources. Create and clear on the render thread,
// before bgfx shutdown. The caller supplies the existing globe model program.
class MapBgfxGlobeVehicleGpu final
{
public:
    MapBgfxGlobeVehicleGpu() = default;
    ~MapBgfxGlobeVehicleGpu();
    MapBgfxGlobeVehicleGpu(const MapBgfxGlobeVehicleGpu &) = delete;
    MapBgfxGlobeVehicleGpu &operator=(const MapBgfxGlobeVehicleGpu &) = delete;
    // Before a figure is uploaded: from then on the graphics card moves its vertices, if this
    // is ready. It has to live as long.
    void poseWith(const MapBgfxFigurePosing *card) { this->posing = card; }
    bool upload(const MapGlobeVehicleAsset &asset, bool articulateSherp = true, bool articulateMotorbike = false, bool articulateBuggy = false);
    // The same figure again: with its own pose, but the images and everything
    // else that never changes only once on the graphics card. Parts that this one does
    // not wear are left out, as mapGlobeLeaveOut() does with its asset.
    bool uploadLike(const MapBgfxGlobeVehicleGpu &other, const MapGlobeFigureOutfit &outfit = {});
    // The same in two parts, so that a large figure does not stop the map. What takes
    // long works in any thread and never touches bgfx; `asset` loses its images on the
    // way. `progress` as in mapGlobeLoadVehicleAsset(). Null if it is unusable.
    struct Prepared;
    struct PreparedDeleter { void operator()(Prepared *prepared) const; };
    using PreparedPointer = std::unique_ptr<Prepared, PreparedDeleter>;
    static PreparedPointer prepareFigure(MapGlobeVehicleAsset &asset, const std::function<bool(double)> &progress = {});
    // Then, frame by frame on the render thread, about `most_bytes` at a time.
    enum class Upload { Continues, Done, Failed };
    Upload uploadPart(Prepared &prepared, std::size_t most_bytes);
    static double uploadedShare(const Prepared &prepared);
    void clear();
    // Moves a skinned figure's vertices (one matrix per slot of the asset's
    // skin, GLB axes) before it is drawn in this frame. No effect without skin.
    // Vertices of cloth and fibre primitives come from `cloth` instead, one after the
    // other in the order of the asset, unless it is empty. Where the graphics card
    // moves the vertices, fibres come from `bends` (MapGlobeCharacterCloth::fibreBends()).
    using PosedVertex = MapGlobeCharacterCloth::Vertex; // GLB axes
    using Bend = MapGlobeCharacterCloth::Bend;
    void pose(std::span<const QMatrix4x4> skinMatrices, std::span<const PosedVertex> cloth = {}, std::span<const Bend> bends = {});
    // The same with cloth and fibres as they were the last time.
    void poseAgain(std::span<const QMatrix4x4> skinMatrices);
    // What the graphics card needs no vertices for (pose()).
    bool posedByCard() const { return bgfx::isValid(this->matrices); }
    // Draws only this share of the strands of fibres, evenly spread.
    void setFibreShare(float share) { this->fibre_share = share; }
    const std::optional<MapGlobeVehicleWheelRig> &wheelRig() const { return this->wheel_rig; }
    const std::optional<MapGlobeVehicleEntranceRig> &entranceRig() const { return this->entrance_rig; }
    // Matrix maps vehicle-local east/north/up metres to clip space.
    // With a valid shadowMask, submit opaque geometry into a silhouette
    // target without lighting or blending; its depth is the shadow map. Wheel motion
    // uses exactly the same transforms as the normal model. A ready lighting
    // replaces program and modelLight for the visible model. A depthOnly mask
    // writes no colour and leaves out hair, which is no closed surface.
    // withoutHead: a figure as seen out of its own eyes (mapGlobeIndicesWithoutHead()).
    unsigned draw(bgfx::ViewId view, bgfx::ProgramHandle program,
                  bgfx::UniformHandle viewProjection, bgfx::UniformHandle sampler,
                  const QMatrix4x4 &clipFromVehicle,
                  const aowis::physics::VehicleWheelStates *wheels = nullptr,
                  bgfx::UniformHandle modelLight = BGFX_INVALID_HANDLE,
                  const QVector3D &lightLocal = QVector3D(0, 0, 1),
                  bgfx::TextureHandle shadowMask = BGFX_INVALID_HANDLE,
                  const MapGlobeEntrancePose &entrance = {},
                  const MapBgfxGlobeVehicleLighting *lighting = nullptr,
                  const MapBgfxGlobeVehicleLighting::Scene &scene = {},
                  bool depthOnly = false, bool withoutHead = false) const;
private:
    // At rest, in the GPU's east/north/up axes.
    struct SkinVertex {
        std::array<float,3> position;
        std::array<float,3> normal;
        std::array<float,2> uv;
        std::array<quint8,4> joints;
        std::array<float,4> weights;
        std::array<float,3> strand{-1.0f,0.0f,0.0f}; // as in figure_pose.sh
    };
    // Destroyed with the last batch that draws them.
    struct Lasting {
        bgfx::IndexBufferHandle indices = BGFX_INVALID_HANDLE;
        // Without the head, invalid if that changes nothing.
        bgfx::IndexBufferHandle headless_indices = BGFX_INVALID_HANDLE;
        bool only_head = false;
        // The vertices at rest, if the graphics card moves them.
        bgfx::VertexBufferHandle resting = BGFX_INVALID_HANDLE;
        quint32 index_count = 0;
        bgfx::TextureHandle texture = BGFX_INVALID_HANDLE;
        bgfx::TextureHandle detail = BGFX_INVALID_HANDLE;
        Lasting() = default;
        ~Lasting();
        Lasting(const Lasting &) = delete;
        Lasting &operator=(const Lasting &) = delete;
    };
    struct Batch {
        bgfx::VertexBufferHandle vertices = BGFX_INVALID_HANDLE;
        // A skinned batch has indexed, dynamic vertices instead.
        bgfx::DynamicVertexBufferHandle skinned_vertices = BGFX_INVALID_HANDLE;
        std::shared_ptr<const std::vector<SkinVertex>> skin;
        std::shared_ptr<Lasting> lasting;
        bool cloth = false;
        bool strands = false; // cloth of fibres, its triangles in an order that suits setFibreShare()
        bool simulated = false; // skinned_vertices hold cloth in its current place
        MapBgfxGlobeVehicleLighting::Material material;
        int asset_material = -1;
        float mean_luminance = 1.0f; // of the texture
        bool blend = false;
        int wheel = -1;
        int entrance_part = -1;
        int suspension = -1;
        bool steering = false;
        bool frontSuspension = false;
    };
    static PreparedPointer prepare(const MapGlobeVehicleAsset &asset, const MapGlobeVehicleWheelRig *wheels,
                                   const MapGlobeVehicleEntranceRig *entrance, const std::function<bool(double)> &progress,
                                   QImage *release);
    bool createSkinned(Batch &batch, const bgfx::VertexLayout &layout);
    void sendMatrices(std::span<const QMatrix4x4> skinMatrices);
    std::vector<Batch> batches;
    const MapBgfxFigurePosing *posing = nullptr;
    bgfx::TextureHandle matrices = BGFX_INVALID_HANDLE; // of this figure's pose
    int matrix_rows = 0;
    int joints = 0;
    std::size_t fibre_points = 0;
    std::vector<Bend> bent; // fibres, in the GPU's axes; empty: as the joints carry them
    float fibre_share = 1.0f;
    std::optional<MapGlobeVehicleWheelRig> wheel_rig;
    std::optional<MapGlobeVehicleEntranceRig> entrance_rig;
};
#endif
