#ifndef MAP_GLOBE_TERRAIN_ERROR_LOD_H
#define MAP_GLOBE_TERRAIN_ERROR_LOD_H

#include "map/data/terrain_lod_metadata.h"
#include <algorithm>
#include <cmath>
#include <optional>
#include <cstddef>
#include <cstdint>
#include <queue>
#include <vector>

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
// Ranking, not an acceptance threshold or a certified skyline test. Avoid
// the near-sphere singularity dominating the budget. A grazing sightline
// is a proxy for silhouette relevance, not a guarantee of skyline visibility.
inline double refinementPriorityPx(double under_m, double over_m, double distance_m,
                                   double radius_m, double viewport_height_px,
                                   double tan_half_fov, double exaggeration,
                                   double absolute_radial_facing)
{
    if (!std::isfinite(absolute_radial_facing)) return 0.0;
    const double grazing = std::clamp(1.0 - std::abs(absolute_radial_facing) / 0.25, 0.0, 1.0);
    const double error = std::max(over_m, under_m * (1.0 + 3.0 * grazing));
    return projectedErrorPx(error, distance_m, std::min(radius_m, distance_m * 0.5),
                            viewport_height_px, tan_half_fov, exaggeration);
}

struct Candidate
{
    double priority_px;
    std::uint64_t key;
    std::size_t leaf_index;
};
struct LowerPriority
{
    bool operator()(const Candidate &a, const Candidate &b) const
    {
        if (a.priority_px != b.priority_px) return a.priority_px < b.priority_px;
        return a.key > b.key; // deterministic ties, independent of traversal order
    }
};
using CandidateQueue = std::priority_queue<Candidate, std::vector<Candidate>, LowerPriority>;

// Leaves are replaced atomically: a failed split leaves the original leaf
// intact. A child may enter the queue only after its parent is replaced.
inline bool replacementFits(std::size_t leaves, std::size_t children, std::size_t max_leaves)
{
    return leaves > 0 && leaves <= max_leaves && children > 0
        && children - 1 <= max_leaves - leaves;
}
} // namespace MapGlobeTerrainErrorLod
#endif
