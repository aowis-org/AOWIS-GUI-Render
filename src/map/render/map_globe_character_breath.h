#ifndef MAP_GLOBE_CHARACTER_BREATH_H
#define MAP_GLOBE_CHARACTER_BREATH_H

#include "map/render/map_globe_exertion.h"
#include "map/render/map_globe_vehicle_asset.h"

#include <vector>

// Breathing on top of any pose, standing, seated or lying: chest and belly widen,
// the shoulders rise, head and back go along, and who is worn out lets them hang.
// Needs the joint names of the shipped figure; without them nothing changes.
// Skin matrices in the model's (GLB) axes; `held` is 1 for who supports himself on his
// arms, holds on to something or lies: then only the chest moves.
void mapGlobeBreathe(const MapGlobeVehicleAsset &asset, std::vector<QMatrix4x4> &skin, const MapGlobeExertion &exertion, double held);

// Somebody who stands still out of breath, world matrices of all nodes: bent over with
// his hands on his knees, and upright with them on his hips. The feet stay.
void mapGlobeCatchBreath(const MapGlobeVehicleAsset &asset, std::vector<QMatrix4x4> &world, double on_knees, double on_hips);

#endif // MAP_GLOBE_CHARACTER_BREATH_H
