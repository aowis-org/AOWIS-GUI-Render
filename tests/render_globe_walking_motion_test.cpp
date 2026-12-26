#include "map/render/map_globe_walking_motion.h"

#include <cmath>
#include <cstdio>
#include <limits>

namespace
{
int failures = 0;
void check(bool condition, const char *description)
{
    if (!condition)
    {
        ++failures;
        std::fprintf(stderr, "FAIL: %s\n", description);
    }
}
bool near(double actual, double expected)
{
    return std::isfinite(actual) && std::abs(actual - expected) < 1e-10;
}
}

int main()
{
    namespace motion = MapGlobeWalkingMotion;
    const std::optional<motion::Offset> north = motion::offset(0, 0, 1, 1, false);
    check(north && near(north->east_m, 0) && near(north->north_m, motion::WalkSpeedMps),
          "forward at zero heading moves north");
    const std::optional<motion::Offset> right = motion::offset(0, 1, 0, 1, false);
    check(right && near(right->east_m, motion::WalkSpeedMps) && near(right->north_m, 0),
          "right strafes east");
    const std::optional<motion::Offset> back = motion::offset(0, 0, -1, 1, false);
    check(back && near(back->east_m, 0) && near(back->north_m, -motion::WalkSpeedMps),
          "reverse walks south");
    const std::optional<motion::Offset> east = motion::offset(90, 0, 1, 1, true);
    check(east && near(east->east_m, motion::RunSpeedMps) && near(east->north_m, 0),
          "running follows heading");
    const std::optional<motion::Offset> west = motion::offset(-90, 0, 1, 1, false);
    check(west && near(west->east_m, -motion::WalkSpeedMps) && near(west->north_m, 0),
          "leftward heading moves west");
    const std::optional<motion::Offset> diagonal = motion::offset(0, 1, 1, 1, false);
    check(diagonal && near(std::hypot(diagonal->east_m, diagonal->north_m), motion::WalkSpeedMps)
              && diagonal->east_m > 0 && diagonal->north_m > 0,
          "diagonal input normalizes speed");
    const std::optional<motion::Offset> analog = motion::offset(0, 0, 0.5, 1, false);
    check(analog && near(analog->north_m, motion::WalkSpeedMps * 0.5), "partial input scales speed");
    const std::optional<motion::Offset> step = motion::offset(30, 0, 1, 0.02, false);
    const std::optional<motion::Offset> full = motion::offset(30, 0, 1, 1, false);
    check(step && full && near(step->east_m * 50, full->east_m)
              && near(step->north_m * 50, full->north_m),
          "metric movement is time based");
    check(!motion::offset(0, 0, 0, 1, false), "zero input");
    check(!motion::offset(0, 1, 1, -1, false), "negative time");
    check(!motion::offset(std::numeric_limits<double>::quiet_NaN(), 1, 1, 1, false), "invalid heading");
    check(!motion::offset(0, 1, 1, std::numeric_limits<double>::infinity(), false), "invalid time");
    if (failures == 0)
        std::puts("Walking movement tests passed");
    return failures == 0 ? 0 : 1;
}
