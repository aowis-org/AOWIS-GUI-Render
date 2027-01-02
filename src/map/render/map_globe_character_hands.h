#ifndef MAP_GLOBE_CHARACTER_HANDS_H
#define MAP_GLOBE_CHARACTER_HANDS_H

#include "map/render/map_globe_vehicle_asset.h"

#include <array>
#include <cstdint>
#include <vector>

// Avoids arm clipping: turns the arms of an upright figure so that forearms and hands do
// not go through its simulated cloth farther than that gives way (clothFreedom). Works on
// the finished pose. Nothing changes without cloth or the joint names of the shipped figure.
class MapGlobeCharacterHands final
{
public:
    void bind(const MapGlobeVehicleAsset &asset);
    bool needed() const { return !this->cloth.empty(); }
    // Skin matrices in the model's (GLB) axes.
    void keepOut(std::vector<QMatrix4x4> &skin) const;

private:
    struct Point
    {
        QVector3D position;
        std::array<quint8, 4> joints{};
        std::array<float, 4> weights{};
        float freedom = 0.0f;
    };
    std::vector<Point> cloth;
    std::vector<std::array<std::uint32_t, 2>> edges; // between two of these
    struct Arm
    {
        std::size_t upper = 0, lower = 0, hand = 0;
        QVector3D shoulder, elbow, wrist, knuckles, tips; // at rest
        std::vector<std::size_t> all, fingers; // slots from the upper arm on, and from the hand on
    };
    std::vector<Arm> arms;
    std::size_t pelvis = 0;
    QVector3D hips;
};

#endif // MAP_GLOBE_CHARACTER_HANDS_H
