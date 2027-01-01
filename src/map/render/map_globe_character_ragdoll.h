#ifndef MAP_GLOBE_CHARACTER_RAGDOLL_H
#define MAP_GLOBE_CHARACTER_RAGDOLL_H

#include "map/render/map_globe_vehicle_asset.h"
#include "physics/physics_world.h"

#include <array>
#include <span>
#include <vector>

// A figure as the sixteen parts that fall about on their own, and back. The
// parts are in the figure's place: X right, Y up, Z backwards, from where its
// model stands.
class MapGlobeCharacterRagdoll
{
public:
    enum Part { Pelvis, Belly, Chest, Head, UpperArmL, ForearmL, HandL, UpperArmR, ForearmR, HandR,
                ThighL, CalfL, FootL, ThighR, CalfR, FootR, PartCount };
    using Parts = std::vector<aowis::physics::RagdollPart>;
    using Poses = std::span<const aowis::physics::BodyState>;

    void bind(const MapGlobeVehicleAsset &asset);
    bool ready() const { return this->bound; }
    // Posed by these skin matrices. Empty if the skeleton lacks something.
    Parts parts(std::span<const QMatrix4x4> skin) const;
    // Ends of a part, in the model's axes.
    static std::array<QVector3D, 2> ends(const aowis::physics::RagdollPart &part);
    // Somebody of the usual build, standing.
    static Parts standing();
    // Skin matrices for the parts as they lie. Fingers, face and toes stay as
    // they were in `start`, the pose in which the fall began.
    std::vector<QMatrix4x4> skin(Poses poses, std::span<const QMatrix4x4> start) const;
    // Share 0 is `from`, 1 is `to`: every joint turns, no limb gets shorter.
    std::vector<QMatrix4x4> blend(std::span<const QMatrix4x4> from, std::span<const QMatrix4x4> to, double share) const;
    // Height of the lowest joint.
    float lowest(std::span<const QMatrix4x4> skin) const;
    // Of the pelvis, in a pose.
    QVector3D pelvis(std::span<const QMatrix4x4> skin) const;

private:
    struct Bone
    {
        int carrier = -1; // the slot it hangs on, an earlier one in `order`
        int part = -1;    // or between two parts, or along with its carrier
        int between = -1;
        QVector3D rest;
    };
    std::vector<Bone> bones;
    std::vector<int> order; // carriers first
    std::array<int, PartCount> slot_of{};
    std::array<QVector3D, 2> knuckles, toes; // at rest, left first
    bool bound = false;
};

#endif // MAP_GLOBE_CHARACTER_RAGDOLL_H
