#ifndef MAP_GLOBE_CAMERA_CLEARANCE_H
#define MAP_GLOBE_CAMERA_CLEARANCE_H

#include "map/render/map_globe_posture.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <vector>

// Keeps a following camera out of people. They may stand between it and the
// player, but it is never inside one of them. Metres, y is up.
namespace MapGlobeCameraClearance
{
using Point = std::array<double, 3>;

// An ellipsoid of revolution around somebody, with room for the camera.
struct Body
{
    Point centre{};
    double across = 0.0;
    double upwards = 0.0;
};

inline Body body(const Point &feet, MapGlobeStance stance, bool crouched)
{
    // Whoever is on the ground may lie in any direction.
    if (stance != MapGlobeStance::Upright)
        return {{feet[0], feet[1] + 0.30, feet[2]}, 1.13, 0.85};
    if (crouched)
        return {{feet[0], feet[1] + 0.60, feet[2]}, 0.70, 0.90};
    return {{feet[0], feet[1] + 0.90, feet[2]}, 0.66, 1.25};
}

// Distances from .. to at which the camera would be inside.
struct Range
{
    double from = 0.0;
    double to = 0.0;
};

// Along the ray from the point the camera looks at; direction is a unit vector.
inline std::optional<Range> range(const Point &origin, const Point &direction, const Body &body)
{
    const Point scale{body.across, body.upwards, body.across};
    double a = 0.0, b = 0.0, c = -1.0;
    for (std::size_t k = 0; k < 3; ++k)
    {
        const double start = (origin[k] - body.centre[k]) / scale[k];
        const double way = direction[k] / scale[k];
        a += way * way;
        b += start * way;
        c += start * start;
    }
    const double root = b * b - a * c;
    if (!(a > 0.0) || !(root > 0.0))
        return std::nullopt;
    const Range result{(-b - std::sqrt(root)) / a, (-b + std::sqrt(root)) / a};
    return result.to > 0.0 ? std::optional<Range>(result) : std::nullopt;
}

// Overlapping ones become one, in ascending order.
inline std::vector<Range> merged(std::vector<Range> ranges)
{
    std::sort(ranges.begin(), ranges.end(), [](const Range &a, const Range &b) { return a.from < b.from; });
    std::vector<Range> result;
    for (const Range &range : ranges)
        if (!result.empty() && range.from <= result.back().to)
            result.back().to = std::max(result.back().to, range.to);
        else
            result.push_back(range);
    return result;
}

inline std::optional<Range> around(const std::vector<Range> &ranges, double distance)
{
    for (const Range &range : ranges)
        if (distance > range.from + 1e-9 && distance < range.to - 1e-9)
            return range;
    return std::nullopt;
}
}

#endif // MAP_GLOBE_CAMERA_CLEARANCE_H
