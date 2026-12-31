#include "map/render/map_globe_stroller.h"

#include <cmath>
#include <cstdio>
#include <vector>

namespace
{
int failures = 0;
void check(bool ok, const char *what, double value = 0.0)
{
    if (ok)
        return;
    std::fprintf(stderr, "FAIL: %s (%.3f)\n", what, value);
    ++failures;
}
double apart(const MapGlobeStroller::Point &a, const MapGlobeStroller::Point &b)
{
    return std::hypot(a.x - b.x, a.y - b.y);
}
}

int main()
{
    using Point = MapGlobeStroller::Point;
    constexpr double Step = 1.0 / 60.0;
    // Five people for ten minutes, the player far away.
    std::vector<MapGlobeStroller> minds;
    std::vector<Point> places, homes;
    for (unsigned i = 0; i < 5; ++i)
    {
        minds.emplace_back(100 + i);
        homes.push_back({4.0 * i, 0.0, 0.0});
    }
    places = homes;
    double farthest = 0.0, closest = 100.0, fastest = 0.0, together_s = 0.0, standing_s = 0.0;
    std::vector<double> way(5, 0.0);
    for (int frame = 0; frame < 36000; ++frame)
    {
        std::vector<Point> next = places;
        for (std::size_t i = 0; i < minds.size(); ++i)
        {
            std::vector<Point> others;
            for (std::size_t k = 0; k < places.size(); ++k)
                if (k != i)
                    others.push_back(places[k]);
            const MapGlobeStroller::Decision decision = minds[i].advance({places[i], homes[i], {500.0, 0.0, 0.0}, others}, Step);
            const double speed = std::hypot(decision.x_mps, decision.y_mps);
            next[i].x += decision.x_mps * Step;
            next[i].y += decision.y_mps * Step;
            way[i] += speed * Step;
            fastest = std::max(fastest, speed);
            standing_s += speed < 0.05 ? Step : 0.0;
            together_s += decision.look && speed < 0.05 ? Step : 0.0;
            farthest = std::max(farthest, apart(places[i], homes[i]));
            for (const Point &other : others)
                closest = std::min(closest, apart(places[i], other));
        }
        places = next;
    }
    std::printf("farthest from home %.1f m, closest to each other %.2f m, standing %.0f %%, in company %.0f %%\n",
                farthest, closest, standing_s / 30.0, together_s / 30.0);
    check(farthest < MapGlobeStroller::RadiusM + 2.0, "stays around", farthest);
    check(closest > 0.45, "nobody walks through another", closest);
    check(fastest <= MapGlobeStroller::PaceMps + 1e-6, "strolls", fastest);
    for (double one : way)
        check(one > 60.0, "everybody gets about", one);
    check(standing_s > 0.25 * 3000.0 && standing_s < 0.9 * 3000.0, "stands and walks", standing_s);
    check(together_s > 100.0, "keeps company", together_s);
    {
        // A wall: he gives up instead of walking against it for ever.
        MapGlobeStroller mind(3);
        Point self;
        double pushing_s = 0.0, longest_s = 0.0;
        for (int frame = 0; frame < 18000; ++frame)
        {
            const MapGlobeStroller::Decision decision = mind.advance({self, {}, {500.0, 0.0, 0.0}, {}}, Step);
            const double x = self.x + decision.x_mps * Step;
            const bool stopped = x > 1.0;
            self.x = stopped ? self.x : x;
            self.y += stopped ? 0.0 : decision.y_mps * Step;
            pushing_s = stopped ? pushing_s + Step : 0.0;
            longest_s = std::max(longest_s, pushing_s);
        }
        check(longest_s < 3.0, "gives up at a wall", longest_s);
    }
    if (failures == 0)
        std::puts("Stroller tests passed");
    return failures == 0 ? 0 : 1;
}
