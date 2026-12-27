#ifndef MAP_GLOBE_CHASE_DIAGNOSTICS_H
#define MAP_GLOBE_CHASE_DIAGNOSTICS_H

// Latest camera-solver decision, per terrain-physics session. No Qt or
// Jolt dependency: geometry-only tests can inspect transition outcomes.
enum class MapGlobeChaseMode { Inactive, Waiting, Chase, Retracted, Raised, Emergency, SeatFallback, Cockpit };
enum class MapGlobeChaseTransitionResult {
    None, Arrived, InvalidExterior, VehicleClearance, PreviousOccluded,
    IntermediateOccluded, SweepBlocked, Animated
};

inline const char *mapGlobeChaseModeName(MapGlobeChaseMode mode)
{
    switch (mode)
    {
        case MapGlobeChaseMode::Inactive: return "inactive";
        case MapGlobeChaseMode::Waiting: return "waiting";
        case MapGlobeChaseMode::Chase: return "chase";
        case MapGlobeChaseMode::Retracted: return "terrain-retracted";
        case MapGlobeChaseMode::Raised: return "terrain-raised";
        case MapGlobeChaseMode::Emergency: return "emergency";
        case MapGlobeChaseMode::SeatFallback: return "seat fallback";
        case MapGlobeChaseMode::Cockpit: return "cockpit";
    }
    return "unknown";
}

inline const char *mapGlobeChaseTransitionName(MapGlobeChaseTransitionResult result)
{
    switch (result)
    {
        case MapGlobeChaseTransitionResult::None: return "none";
        case MapGlobeChaseTransitionResult::Arrived: return "arrived";
        case MapGlobeChaseTransitionResult::InvalidExterior: return "cut: invalid exterior";
        case MapGlobeChaseTransitionResult::VehicleClearance: return "cut: vehicle clearance";
        case MapGlobeChaseTransitionResult::PreviousOccluded: return "cut: previous occluded";
        case MapGlobeChaseTransitionResult::IntermediateOccluded: return "cut: intermediate occluded";
        case MapGlobeChaseTransitionResult::SweepBlocked: return "cut: swept path blocked";
        case MapGlobeChaseTransitionResult::Animated: return "animated";
    }
    return "unknown";
}

inline bool mapGlobeChaseTransitionWasCut(MapGlobeChaseTransitionResult result)
{
    return result != MapGlobeChaseTransitionResult::None &&
           result != MapGlobeChaseTransitionResult::Arrived &&
           result != MapGlobeChaseTransitionResult::Animated;
}

struct MapGlobeChaseDiagnostics
{
    MapGlobeChaseMode mode = MapGlobeChaseMode::Inactive;
    MapGlobeChaseTransitionResult transition = MapGlobeChaseTransitionResult::None;
    bool coverage_ready = false;
    bool sweep_unknown_terrain = false;
    double requested_distance_m = 0.0;
    double radial_limit_m = 0.0; // Target sightline (requested sightline on seat fallback)
    double published_distance_m = 0.0;
    double minimum_distance_m = 0.0;
    double requested_orbit_deg = 0.0; // Degrees above horizontal
    double published_orbit_deg = 0.0;
    double emergency_yaw_deg = 0.0;
    unsigned radial_casts = 0;
    unsigned sweep_casts = 0;
    unsigned physics_hits = 0;
    unsigned terrain_samples = 0;
    unsigned unknown_samples = 0;
};

#endif // MAP_GLOBE_CHASE_DIAGNOSTICS_H
