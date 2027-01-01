#include "map/render/map_globe_walk_coverage.h"

#include <iostream>
#include <limits>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Walk coverage failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return 1; \
} } while (false)

int main()
{
    // At zoom 4 this synthetic world has 100 m square tiles. The eye is
    // exactly at an intersection; all adjacent tiles, including behind
    // the eye, must be selected by rectangle distance rather than centre.
    const auto footprint = MapGlobeWalkCoverage::fromMercator(0.5, 0.5, 1600.0);
    CHECK(footprint);
    CHECK(footprint->intersects(4, 7, 7));
    CHECK(footprint->intersects(4, 8, 8));
    CHECK(footprint->intersects(4, 5, 8));
    CHECK(footprint->intersects(4, 10, 8));
    CHECK(!footprint->intersects(4, 4, 8));
    CHECK(!footprint->intersects(4, 11, 8));
    CHECK(footprint->distanceM(4, 10, 8) == 200.0);
    // A tile near the diagonal far corner is outside the circle.
    CHECK(!footprint->intersects(4, 10, 10));

    // Along somebody's way the footprint reaches further ahead and no further behind.
    const MapGlobeWalkCoverage north_east = footprint->along(300.0, 300.0);
    CHECK(north_east.intersects(4, 11, 4) && !footprint->intersects(4, 11, 4));
    CHECK(!north_east.intersects(4, 4, 11) && north_east.intersects(4, 5, 8));
    CHECK(footprint->along(0.0, 0.0).distanceM(4, 10, 8) == 200.0);
    CHECK(footprint->along(std::numeric_limits<double>::infinity(), 0.0).distanceM(4, 10, 8) == 200.0);

    const auto seam = MapGlobeWalkCoverage::fromMercator(1.0, 0.5, 1600.0);
    CHECK(seam);
    CHECK(seam->intersects(4, 15, 7));
    CHECK(seam->intersects(4, 0, 8));
    CHECK(!seam->intersects(4, 8, 8));
    CHECK(!seam->intersects(4, -1, 8));
    const auto north = MapGlobeWalkCoverage::fromMercator(0.5, 0.0, 1600.0);
    CHECK(north && north->intersects(4, 8, 0));
    CHECK(!north->intersects(4, 8, 15)); // no vertical wrap

    const auto earth = MapGlobeWalkCoverage::fromMercator(0.5, 0.5, 40075016.0);
    CHECK(earth && earth->minimumZoom(20) == 15);
    CHECK(earth->minimumZoom(10) == 10);
    CHECK(!earth->intersects(-1, 0, 0));
    CHECK(!earth->intersects(31, 0, 0));
    CHECK(!MapGlobeWalkCoverage::fromMercator(0.5, -0.01, 1600.0));
    CHECK(!MapGlobeWalkCoverage::fromMercator(0.5, 0.5, 0.0));
    CHECK(!MapGlobeWalkCoverage::fromMercator(std::numeric_limits<double>::quiet_NaN(), 0.5, 1600.0));
    return 0;
}
