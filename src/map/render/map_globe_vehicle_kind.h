#ifndef MAP_GLOBE_VEHICLE_KIND_H
#define MAP_GLOBE_VEHICLE_KIND_H

// Stable placement and spawn choices. Each kind has its own physics rig.
enum class MapGlobeVehicleKind { Sherp = 0, Motorbike = 1, Buggy = 2, DesertBuggy = 3 };

// Both buggies share the driver, physics tuning and boarding.
constexpr bool mapGlobeVehicleIsBuggy(MapGlobeVehicleKind kind)
{
    return kind == MapGlobeVehicleKind::Buggy || kind == MapGlobeVehicleKind::DesertBuggy;
}

#endif
