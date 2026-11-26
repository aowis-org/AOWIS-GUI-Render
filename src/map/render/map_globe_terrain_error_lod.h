#ifndef MAP_GLOBE_TERRAIN_ERROR_LOD_H
#define MAP_GLOBE_TERRAIN_ERROR_LOD_H

#include "map/data/terrain_lod_metadata.h"
#include <algorithm>
#include <cmath>
#include <optional>

// An estimated vertical screen-space error, not a certified bound on the
// continuous ECEF mesh. The source residuals were sampled at DEM centres.
namespace MapGlobeTerrainErrorLod
{
inline constexpr int MaximumExtraSplits = 128;
inline constexpr double MergeRatio = 0.5;

inline std::optional<double> observedErrorM(
    const std::optional<Aowis::TerrainWire::TerrainGeometricError> &error)
{
    if (!error || !Aowis::TerrainWire::valid(*error)) return std::nullopt;
    return std::max(error->maximum_underestimation_m, error->maximum_overestimation_m);
}

inline bool partial(const Aowis::TerrainWire::TerrainGeometricError &error)
{
    return error.no_data_pixel_count != 0 || error.missing_surface_pixel_count != 0
        || error.missing_source_cells != 0;
}

inline double projectedErrorPx(double error_m, double distance_m, double radius_m,
                               double viewport_height_px, double tan_half_fov,
                               double vertical_exaggeration)
{
    // Estimate at the nearest point of the visibility sphere, rather than
    // the tile centre. Do not apply imagery foreshortening to vertical error.
    // The 1 m floor avoids singularities for spheres containing the camera.
    if (!std::isfinite(error_m) || error_m <= 0.0 || !std::isfinite(distance_m)
        || distance_m < 0.0 || !std::isfinite(radius_m) || radius_m < 0.0
        || !std::isfinite(viewport_height_px) || viewport_height_px <= 0.0
        || !std::isfinite(tan_half_fov) || tan_half_fov <= 0.0
        || !std::isfinite(vertical_exaggeration) || vertical_exaggeration <= 0.0)
        return 0.0;
    return error_m * vertical_exaggeration * viewport_height_px
        / (2.0 * tan_half_fov * std::max(1.0, distance_m - radius_m));
}

inline bool needsSplit(double threshold_px, double estimated_px, bool previously_split)
{
    return threshold_px > 0.0 && estimated_px > threshold_px * (previously_split ? MergeRatio : 1.0);
}
} // namespace MapGlobeTerrainErrorLod
#endif
