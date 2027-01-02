#ifndef MAP_GLOBE_CHARACTER_SEAT_H
#define MAP_GLOBE_CHARACTER_SEAT_H

#include "map/render/map_globe_vehicle_asset.h"
#include "map/render/map_globe_vehicle_kind.h"

#include <array>
#include <optional>
#include <vector>

// Where a driver sits in one of the vehicle models: seat, grips and pedals in
// the model's (GLB) axes, metres. Left side first, as he sees it.
struct MapGlobeSeat
{
    struct Hand
    {
        QVector3D grip;    // middle of what the hand holds
        QVector3D thumb;   // along it, towards the thumb
        QVector3D reach;   // from the wrist to the knuckles
        float fist = 1.0f; // 1 closed around a bar, 0 flat
        QVector3D elbow;   // side the elbow points to
    };
    struct Foot
    {
        QVector3D ball;     // under the ball of the foot
        float toe_up_deg = 0.0f;
        QVector3D knee;     // side the knee points to
    };
    QVector3D hip;          // middle between the hip joints
    // Turned to the right about the vertical through the hips, for benches along the
    // sides. Everything else here is as if he looked ahead (mapGlobeTurnToSeat()).
    float facing_deg = 0.0f;
    float lean_deg = 0.0f;  // of the back, forwards positive
    float most_lean_deg = 0.0f; // back, to get under the roof
    float twist_deg = 0.0f;     // of the shoulders, the right one back positive
    float headroom_y = 10.0f;   // the figure stays below this
    float most_wind_mps = 5.0f;  // behind the screen or in the cabin
    std::array<Hand, 2> hands;
    std::array<Foot, 2> feet;
};
MapGlobeSeat mapGlobeSeat(MapGlobeVehicleKind kind);
// Next to him or behind him, best seat first. The SHERP also has two benches in the rear.
std::vector<MapGlobeSeat> mapGlobePassengerSeats(MapGlobeVehicleKind kind);
// The place of the vehicle, turned so that the seat looks ahead. `basis`: right, ahead and up
// of the vehicle in its columns. Returns by how much the origin moves.
QVector3D mapGlobeTurnToSeat(const MapGlobeSeat &seat, QMatrix4x4 &basis);
// Boxes that cloth lies on or keeps away from, in the same axes: cushion, floor
// and the room to the sides, or what somebody sits astride.
struct MapGlobeSeatSupport
{
    QVector3D middle;
    QVector3D half;
};
bool mapGlobeSitsAstride(MapGlobeVehicleKind kind);
std::vector<MapGlobeSeatSupport> mapGlobeSeatSupports(const MapGlobeSeat &seat, MapGlobeVehicleKind kind);
// The grips of a handlebar turned with it (axis and pivot in GLB axes, angle
// as in the wheel states of the physics). The shoulders go along a good part of the way.
void mapGlobeTurnHandlebar(MapGlobeSeat &seat, const QVector3D &pivot, const QVector3D &axis, double steer_radians);

// A figure sitting there. Works for every figure with the joint names of the
// shipped one, whatever its size: arms and legs are solved from their own
// lengths. One matrix per slot of the skin, from the rest pose to the vehicle
// model's axes. Empty if joints are missing.
std::vector<QMatrix4x4> mapGlobeSeatedPose(const MapGlobeVehicleAsset &asset, const MapGlobeSeat &seat, float figure_height_m);

#endif // MAP_GLOBE_CHARACTER_SEAT_H
