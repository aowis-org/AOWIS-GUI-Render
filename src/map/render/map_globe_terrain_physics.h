#ifndef MAP_GLOBE_TERRAIN_PHYSICS_H
#define MAP_GLOBE_TERRAIN_PHYSICS_H

#include <cstddef>
#include <memory>

class MapGlobeSurfacePreparation;
struct MapGlobeEyePose;

// Per-map-view terrain-only physics session. No physics type or build option
// changes the public map-view ABI. All operations run on the map frame thread.
class MapGlobeTerrainPhysics
{
public:
    MapGlobeTerrainPhysics();
    ~MapGlobeTerrainPhysics();
    MapGlobeTerrainPhysics(const MapGlobeTerrainPhysics &) = delete;
    MapGlobeTerrainPhysics &operator=(const MapGlobeTerrainPhysics &) = delete;

    // Call after final retained topology (including GPU fallback) is known.
    // True requests another frame to finish the bounded body build budget.
    // The disabled-physics implementation is a no-op.
    bool sync(const MapGlobeSurfacePreparation &surface, const MapGlobeEyePose &eye);
    void reset();
    std::size_t bodyCount() const;
    // True only when the complete reserved footprint has colliders and
    // any expected native DEM has replaced temporary stand-ins.
    bool coverageReady() const { return this->coverage_ready; }

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
    bool initialization_failed = false;
    bool coverage_ready = false;
};

#endif // MAP_GLOBE_TERRAIN_PHYSICS_H
