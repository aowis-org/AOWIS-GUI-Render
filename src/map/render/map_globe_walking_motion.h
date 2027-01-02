#ifndef MAP_GLOBE_WALKING_MOTION_H
#define MAP_GLOBE_WALKING_MOTION_H

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>

// Horizontal metric movement, independent of Qt, the GPU and geodesy.
// Heading is clockwise from geographic north. The geographic controller
// applies this local offset to its current WGS84 position.
namespace MapGlobeWalkingMotion
{
// A brisk walk and a fast run: a stroll feels slow on open terrain.
inline constexpr double WalkSpeedMps = 2.2;
inline constexpr double RunSpeedMps = 7.0;
inline constexpr double CrouchSpeedMps = 1.3;
// On hands and knees and flat on the ground; the second one in a hurry.
inline constexpr double AllFoursSpeedMps = 0.9;
inline constexpr double AllFoursHurryMps = 1.4;
inline constexpr double ProneSpeedMps = 0.7;
inline constexpr double ProneHurryMps = 1.1;
inline constexpr double ReferenceDistanceM = 30.0;
// A camera on its way down is so near that the render origin follows it closely enough
// for exact ground below: walking can begin.
inline constexpr double NearGroundM = 3000.0;

struct Offset
{
    double east_m;
    double north_m;
};

inline std::optional<Offset> offset(double heading_deg, double right, double forward,
                                    double seconds, bool running)
{
    if (!std::isfinite(heading_deg) || !std::isfinite(right) || !std::isfinite(forward)
        || !std::isfinite(seconds) || seconds <= 0.0)
        return std::nullopt;
    const double length = std::hypot(right, forward);
    if (!std::isfinite(length) || length <= 1e-9)
        return std::nullopt;
    const double distance = (running ? RunSpeedMps : WalkSpeedMps) * seconds
        / std::max(1.0, length);
    const double heading = std::remainder(heading_deg, 360.0) * std::numbers::pi / 180.0;
    const Offset result{
        distance * (right * std::cos(heading) + forward * std::sin(heading)),
        distance * (forward * std::cos(heading) - right * std::sin(heading))};
    if (!std::isfinite(result.east_m) || !std::isfinite(result.north_m))
        return std::nullopt;
    return result;
}
}

#endif // MAP_GLOBE_WALKING_MOTION_H
