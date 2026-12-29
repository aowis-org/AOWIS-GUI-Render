#include "map/render/map_globe_walking_motion.h"
#include "map/render/map_globe_walk_transition_motion.h"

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
    namespace flight = MapGlobeWalkTransitionMotion;
    for (double distance : {0.0, 0.001, 10.0, 100.0, 10000.0, 12000000.0})
    {
        check(flight::remainingFraction(0.0, distance) == 1.0, "flight starts at the orbit");
        check(flight::remainingFraction(1.0, distance) == 0.0, "flight lands at the eye");
        double previous = 1.0;
        for (int i = 1; i <= 1000; ++i)
        {
            const double fraction = flight::remainingFraction(i / 1000.0, distance);
            check(std::isfinite(fraction) && fraction >= 0.0 && fraction <= previous,
                "flight descends monotonically without overshoot");
            previous = fraction;
        }
        check(1.0 - flight::remainingFraction(0.0001, distance) < 1e-8,
            "flight leaves the orbit at rest");
        check(flight::remainingFraction(0.9999, distance) < 1e-8,
            "flight arrives at rest");
        check(flight::duration(distance) >= 1.35 && flight::duration(distance) <= 3.8,
            "flight duration stays bounded even at planetary zoom");
    }
    check(flight::duration(100000.0) > flight::duration(100.0),
        "longer journeys get more time");
    check(flight::remainingFraction(0.5, 12000000.0) < flight::remainingFraction(0.5, 100.0),
        "long flights approach the ground logarithmically");
    if (failures == 0)
        std::puts("Walking movement tests passed");
    return failures == 0 ? 0 : 1;
}
