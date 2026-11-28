#ifndef MAP_GLOBE_ADAPTIVE_POLICY_H
#define MAP_GLOBE_ADAPTIVE_POLICY_H

#include <algorithm>
#include <array>
#include <cmath>

namespace MapGlobeAdaptivePolicy
{
constexpr double NearDistanceM = 2000.0;
constexpr double NearExitDistanceM = 2400.0;
constexpr double MaximumToleranceM = 32.0;
constexpr double PixelBudget = 0.5;
constexpr double CoarsenMargin = 1.25;
constexpr std::array<double, 6> Levels{1, 2, 4, 8, 16, 32};
using Point = std::array<double, 3>;

// The AABB contains every retained reference vertex (not the skirts). Both
// triangulations lie inside it. Work in the same relative ECEF frame as the
// GPU; use the nearest point of the box, not the tile centre or orbit range.
inline double tolerance(Point minimum, Point maximum, Point eye, Point forward,
                        double viewport_height_px, double tan_half_fov,
                        double cap_m, double previous_m)
{
    if (!std::isfinite(cap_m) || cap_m < Levels.front()
        || !std::isfinite(viewport_height_px) || viewport_height_px <= 0.0
        || !std::isfinite(tan_half_fov) || tan_half_fov <= 0.0)
        return 0.0;
    double nearest_squared = 0.0;
    double depth_min = 0.0;
    double center_depth = 0.0;
    double center_squared = 0.0;
    double radius_squared = 0.0;
    double forward_squared = 0.0;
    for (int i = 0; i < 3; ++i)
    {
        if (!std::isfinite(minimum[i]) || !std::isfinite(maximum[i])
            || !std::isfinite(eye[i]) || !std::isfinite(forward[i])
            || minimum[i] > maximum[i])
            return 0.0;
        const double lo = minimum[i] - eye[i];
        const double hi = maximum[i] - eye[i];
        const double nearest = std::clamp(0.0, lo, hi);
        nearest_squared += nearest * nearest;
        depth_min += std::min(lo * forward[i], hi * forward[i]);
        const double center = (lo + hi) * 0.5;
        const double radius = (hi - lo) * 0.5;
        center_depth += center * forward[i];
        center_squared += center * center;
        radius_squared += radius * radius;
        forward_squared += forward[i] * forward[i];
    }
    const double distance_m = std::sqrt(nearest_squared);
    if (!std::isfinite(distance_m) || std::abs(forward_squared - 1.0) > 1e-5
        || distance_m < (previous_m > 0.0 ? NearDistanceM : NearExitDistanceM)
        || depth_min <= 0.0)
        return 0.0;

    // Perspective projection has a larger derivative off axis. Bound the
    // transverse distance with the box's enclosing sphere and the depth
    // with its nearest support plane. This can be conservative on big tiles.
    const double lateral = std::sqrt(std::max(0.0, center_squared - center_depth * center_depth))
        + std::sqrt(radius_squared);
    const double perspective_factor = std::hypot(1.0, lateral / depth_min);
    const double allowed = PixelBudget * 2.0 * tan_half_fov * depth_min
        / (viewport_height_px * perspective_factor);
    if (!std::isfinite(allowed))
        return 0.0;
    double selected = 0.0;
    for (double level : Levels)
    {
        if (level > std::min(cap_m, MaximumToleranceM) || level > allowed)
            break;
        // Never retain an out-of-budget level. Only coarsening has a margin.
        if (level > previous_m && level * CoarsenMargin > allowed)
            break;
        selected = level;
    }
    return selected;
}

inline bool canApply(double built_m, double desired_m)
{
    return built_m > 0.0 && built_m <= desired_m;
}

inline bool needsBuild(double evaluated_m, double desired_m)
{
    return desired_m > 0.0 && evaluated_m != desired_m;
}
}
#endif
