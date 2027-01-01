#ifndef MAP_GLOBE_FIGURE_CONTACT_H
#define MAP_GLOBE_FIGURE_CONTACT_H

#include "map/render/map_globe_character_cloth.h"
#include "map/render/map_globe_vehicle_asset.h"

#include <QVector2D>

#include <array>
#include <functional>
#include <optional>
#include <span>
#include <vector>

// How close two figures can stand without touching, by their meshes as they are
// posed, with or without clothes and hair where they hang.

// Places all over the surface of a figure, about 2 cm apart.
class MapGlobeFigureSurface
{
public:
    void build(const MapGlobeVehicleAsset &asset);
    bool empty() const { return this->samples.empty(); }
    std::size_t size() const { return this->samples.size(); }
    // So many of places() come first and are not of cloth or fibres.
    std::size_t bodyPlaces() const { return this->body_count; }
    // From his feet, x east, y north, z up, metres. loose: the cloth's
    // vertices(); without them the skeleton alone carries everything.
    std::vector<QVector3D> places(std::span<const QMatrix4x4> skin, std::span<const MapGlobeCharacterCloth::Vertex> loose,
                                  double heading_deg) const;

private:
    struct Sample
    {
        QVector3D position; // at rest, in the model's axes
        std::array<quint8, 4> joints{};
        std::array<float, 4> weights{};
        int loose = -1; // or the nearest vertex among the cloth's
    };
    std::vector<Sample> samples;
    std::size_t loose_count = 0;
    std::size_t body_count = 0;
};

// The distance between the feet of two at which they touch, if the second one
// comes closer along `direction` (unit vector, east and north, from the first to
// the second) and stands `higher_m` above the first. 0 if they pass each other.
double mapGlobeFigureContactM(std::span<const QVector3D> first, std::span<const QVector3D> second,
                              const QVector2D &direction, double higher_m = 0.0);

// Where a line of sight is aim_m above the ground for the first time, as the way
// along it. clearance: height above the ground at a way, nothing if unknown.
// Starting lower than that it aims lower. Nothing if it never gets there.
std::optional<double> mapGlobeAimAboveGround(const std::function<std::optional<double>(double)> &clearance,
                                             double aim_m, double farthest_m);

// The wind that somebody feels who is carried along: his speed, but never more
// than most_mps, and gradually. Then a flick of the hand does not tear at hair
// and clothes.
QVector3D mapGlobeCarriedWind(const QVector3D &before, const QVector3D &speed, double most_mps, double seconds);

#endif // MAP_GLOBE_FIGURE_CONTACT_H
