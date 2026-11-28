#include "map/render/map_globe_adaptive_policy.h"

#include <cstdio>
#include <limits>

namespace
{
using namespace MapGlobeAdaptivePolicy;
constexpr Point Eye{0, 0, 0};
constexpr Point Forward{0, 0, 1};
constexpr double TanHalfFov = 0.414213562373095;

bool expect(double actual, double expected, const char *name)
{
    if (actual == expected)
        return true;
    std::fprintf(stderr, "%s: got %g, expected %g\n", name, actual, expected);
    return false;
}

double at(double distance, double previous = 0, double cap = 32,
          double height = 1080, double tan_half_fov = TanHalfFov)
{
    return tolerance({0, 0, distance}, {0, 0, distance}, Eye, Forward,
                     height, tan_half_fov, cap, previous);
}
}

int main()
{
    bool ok = true;
    ok &= expect(at(1106, 32), 0, "near field restores immediately");
    ok &= expect(at(10000), 2, "10 km");
    ok &= expect(at(25000), 4, "25 km conservative coarsening");
    ok &= expect(at(50000), 8, "50 km conservative coarsening");
    ok &= expect(at(200000), 32, "far field cap");
    ok &= expect(at(200000, 0, 8), 8, "environment cap");
    ok &= expect(at(200000, 0, 1000), 32, "hard cap");
    ok &= expect(at(200000, 0, 0), 0, "disabled");
    ok &= expect(at(10000, 0, 32, 2160), 1, "higher pixel density");
    ok &= expect(at(10000, 0, 32, 1080, 0.2), 1, "narrow FOV");
    ok &= expect(at(5500, 1), 1, "coarsening margin");
    ok &= expect(at(5500, 2), 2, "retain within budget");
    ok &= expect(at(5000, 2), 1, "refine immediately beyond budget");
    ok &= expect(at(7000, 1), 2, "cross coarsening margin");
    ok &= expect(at(2200, 0, 32, 100), 0, "near exit hysteresis");
    ok &= expect(at(2200, 8, 32, 100), 8, "near exit retain");
    ok &= expect(at(1999, 8, 32, 100), 0, "near entry immediate");
    ok &= expect(tolerance({-50,-50,1000}, {50,50,90000}, Eye, Forward,
                           1080, TanHalfFov, 32, 32), 0, "near edge not center");
    ok &= expect(tolerance({80000,0,25000}, {80000,0,25000}, Eye, Forward,
                           1080, TanHalfFov, 32, 0), 2, "off axis projection");
    ok &= expect(at(-10000, 32), 0, "behind camera");
    ok &= expect(at(std::numeric_limits<double>::infinity()), 0, "invalid bounds");
    ok &= expect(at(10000, 0, 32, 0), 0, "invalid viewport");
    ok &= expect(canApply(8, 0), false, "reject stale near result");
    ok &= expect(canApply(8, 4), false, "reject stale coarse result");
    ok &= expect(canApply(4, 8), true, "accept safe finer result");
    ok &= expect(needsBuild(8, 8), false, "no repeated build after evaluation");
    ok &= expect(needsBuild(8, 0), false, "regular path needs no build");
    ok &= expect(needsBuild(4, 8), true, "new level needs build");
    return ok ? 0 : 1;
}
