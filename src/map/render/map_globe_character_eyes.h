#ifndef MAP_GLOBE_CHARACTER_EYES_H
#define MAP_GLOBE_CHARACTER_EYES_H

#include "map/render/map_globe_vehicle_asset.h"

#include <array>
#include <optional>
#include <vector>

// Looking out of a figure's own eyes. Neck and head turn with the view, so
// whoever looks down bends the head forwards and has the neck behind the eyes,
// not below them. All in the figure's (GLB) axes: +X right, +Y up, +Z forwards.
// Independent of physics, input and the GPU.
class MapGlobeCharacterEyes
{
public:
    // Needs the joints "neck" and "head"; "eye_L" and "eye_R" tell where the
    // eyes are, otherwise a usual place in the head is taken.
    void bind(const MapGlobeVehicleAsset &asset);
    void clear() { *this = {}; }
    bool usable() const { return this->neck.slot >= 0 && this->head.slot >= 0; }
    // Turns neck and head of a pose (skin matrices) to look in this direction,
    // as far as they can.
    void look(std::vector<QMatrix4x4> &skin, const QVector3D &direction) const;
    // Between the eyes of that pose. Beyond what the neck can do the eyes keep
    // going round it: whoever looks back does not look through himself.
    // upright: 1 for somebody standing. Looking down he shifts his hips back to see
    // his feet; here the eyes go forwards instead, by up to ForwardsM.
    std::optional<QVector3D> eye(const std::vector<QMatrix4x4> &skin, const QVector3D &direction, double upright) const;

    static constexpr double MostYawDeg = 75.0;
    static constexpr double MostUpDeg = 50.0;
    static constexpr double MostDownDeg = 68.0;
    static constexpr double ForwardsM = 0.07;
    // Of every turn, the rest is the head's.
    static constexpr double NeckShare = 0.45;

private:
    struct Joint
    {
        int slot = -1;
        QVector3D place;        // at rest
        std::vector<int> moved; // slots of the joint and all it carries
    };
    struct Turn { QMatrix4x4 neck, head; };
    std::optional<Turn> turn(const std::vector<QMatrix4x4> &skin, const QVector3D &direction, double most_yaw_deg) const;
    Joint neck;
    Joint head;
    QVector3D between_eyes; // at rest
};

// The triangles of a skinned primitive that remain for whoever looks out of the
// figure: without face, scalp and all else on the head, but with the hair and
// cloth that hang loose and may get into view.
std::vector<quint32> mapGlobeIndicesWithoutHead(const MapGlobeVehicleAsset &asset, const MapGlobeVehiclePrimitive &primitive);

#endif // MAP_GLOBE_CHARACTER_EYES_H
