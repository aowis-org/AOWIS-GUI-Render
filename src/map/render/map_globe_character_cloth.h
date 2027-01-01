#ifndef MAP_GLOBE_CHARACTER_CLOTH_H
#define MAP_GLOBE_CHARACTER_CLOTH_H

#include "map/render/map_globe_vehicle_asset.h"

#include <memory>
#include <optional>
#include <span>
#include <vector>

// Moves loose clothing and fibres of a figure (primitives with clothFreedom or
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
    // Sitting down gathers long clothing around the legs, and there is no ground at
    // the origin; the pose then is one of mapGlobeSeatedPose(). Restarts.
    void sit(bool seated);
    // On hands and knees or flat on the ground it is gathered in the same way, but
    // above the ground: from 0 as it hangs when standing to 1 gathered.
    void lie(double share);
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
    // The next pose is a new beginning, not a movement.
    void restart();
    // Skin matrices of the pose to be shown, in the model's (GLB) axes, and
    // the figure's movement over the ground since the last one.
    void advance(double seconds, std::span<const QMatrix4x4> skin, double heading_deg,
                 double east_mps, double north_mps, double up_mps, bool airborne, double crouch_share = 0.0);
    // Same axes; all their vertices one after the other, in the order of the
    // nodes, primitives and vertices of the asset.
    std::span<const Vertex> vertices() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

#endif // MAP_GLOBE_CHARACTER_CLOTH_H
