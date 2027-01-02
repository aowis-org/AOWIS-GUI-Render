#ifndef MAP_GLOBE_CHARACTER_CLOTH_H
#define MAP_GLOBE_CHARACTER_CLOTH_H

#include "map/render/map_globe_vehicle_asset.h"

#include <array>
#include <memory>
#include <optional>
#include <span>
#include <vector>

// Moves the cloth and fibres of a figure (primitives with clothFreedom or
// fibrePoint) with Jolt: they hang from the skeleton, keep off the body and
// swing when it moves. Without physics, or without either in the figure,
// vertices() stays empty and the skeleton alone carries them.
class MapGlobeCharacterCloth final
{
public:
    struct Vertex
    {
        QVector3D position;
        QVector3D normal;
    };
    MapGlobeCharacterCloth();
    ~MapGlobeCharacterCloth();
    MapGlobeCharacterCloth(const MapGlobeCharacterCloth &) = delete;
    MapGlobeCharacterCloth &operator=(const MapGlobeCharacterCloth &) = delete;
    MapGlobeCharacterCloth(MapGlobeCharacterCloth &&other) noexcept;
    MapGlobeCharacterCloth &operator=(MapGlobeCharacterCloth &&other) noexcept;

    // Works in any thread, as long as only one uses this object.
    void build(const MapGlobeVehicleAsset &asset);
    void clear();
    // Something solid to sit on or to keep away from, its axes those of the model.
    struct Support
    {
        QVector3D middle;
        QVector3D half;
    };
    // Sitting down, cloth is limp, follows the legs and lies over them and on
    // the supports; astride it is split in the middle. There is no ground at the
    // origin, and the pose is one of mapGlobeSeatedPose(). Restarts.
    void sit(bool seated, bool astride = false, std::span<const Support> supports = {});
    // On hands and knees or flat on the ground it is limp in the same way and lies on
    // the ground. It goes over from one to the other without a break.
    // pressing: one-sided contact with the forearms and hands.
    void lie(bool lying, bool pressing = false);
    // Somebody is thrown about, maybe down a slope, faster than the origin of his
    // model follows: cloth and fibres then move with the hips, and up is not always
    // the model's. Ground as a point and the direction away from it, none while it is
    // unknown; all in the model's axes.
    struct Ground
    {
        QVector3D place;
        QVector3D upwards{0, 1, 0};
    };
    void tumble(const QVector3D &hips, const QVector3D &up, const std::optional<Ground> &ground);
    void stopTumbling();
    // Ground plane through the origin, model axes; default level.
    void setGround(const QVector3D &ground_normal);
    // Somebody else close by, in the same axes as the pose of the next advance(): cloth
    // and fibres give way to his body, and overlapping cloth of both is pushed apart.
    struct Neighbour
    {
        struct Limb
        {
            QVector3D from, to;
            float radius = 0.0f;
        };
        std::vector<Limb> limbs;
        QVector3D feet;
        std::vector<float> hanging; // his hangingWidths()
    };
    // Until the next call.
    void setNeighbours(std::vector<Neighbour> neighbours);
    // Extent of the cloth of an upright figure, by height; nothing while he
    // lies, sits or falls.
    std::vector<float> hangingWidths() const;
    // The next pose is a new beginning, not a movement.
    void restart();
    // Skin matrices of the pose to be shown, in the model's (GLB) axes, and
    // the figure's movement over the ground since the last one.
    void advance(double seconds, std::span<const QMatrix4x4> skin, double heading_deg,
                 double east_mps, double north_mps, double up_mps, bool airborne, double crouch_share = 0.0);
    // Same axes; all their vertices one after the other, in the order of the
    // nodes, primitives and vertices of the asset.
    std::span<const Vertex> vertices() const;
    // One per point of the asset's fibres, rows of an affine matrix in the same axes: how the
    // simulation moves what the skeleton has carried around that point. A vertex
    // mixes three of them (figure_pose.sh). Empty without simulated fibres.
    using Bend = std::array<float, 12>;
    std::span<const Bend> fibreBends() const;
    // Somebody else moves the fibres by these: vertices() need not follow them.
    void leaveFibresToOthers(bool leave);

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

// Between the vertices of its cloth a figure gets others, so that folds look
// round that are simulated with few. Before anything else is made of the asset.
void mapGlobeRefineCloth(MapGlobeVehicleAsset &asset);

#endif // MAP_GLOBE_CHARACTER_CLOTH_H
