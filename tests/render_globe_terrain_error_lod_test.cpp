#include "map/render/map_globe_terrain_error_lod.h"
#include <cstdio>
#include <cstdlib>
#include <limits>

using namespace MapGlobeTerrainErrorLod;
using Aowis::TerrainWire::TerrainGeometricError;
static void check(bool condition, const char *message)
{
    if (!condition) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
int main()
{
    check(!observedErrorM(std::nullopt), "absent metadata is unknown");
    TerrainGeometricError e{500, 200, 40, 100, 0, 0, 0};
    check(observedErrorM(e) == 500, "summit loss controls maximum");
    check(!partial(e), "complete observations");
    e.maximum_overestimation_m = 700;
    check(observedErrorM(e) == 700, "valley filling controls maximum");
    e.no_data_pixel_count = 1;
    check(partial(e) && observedErrorM(e) == 700, "partial observations retain positive evidence");
    e.no_data_pixel_count = 0; e.missing_surface_pixel_count = 1;
    check(partial(e), "missing surface coverage");
    e.missing_surface_pixel_count = 0; e.missing_source_cells = 1;
    check(partial(e), "missing source cell");
    e.compared_pixel_count = 0;
    check(!observedErrorM(e), "no comparisons is unknown");
    e.compared_pixel_count = 100; e.maximum_overestimation_m = -1;
    check(!observedErrorM(e), "negative errors rejected");
    e.maximum_overestimation_m = std::numeric_limits<double>::infinity();
    check(!observedErrorM(e), "nonfinite errors rejected");
    const double px = projectedErrorPx(500,100000,0,1080,std::sqrt(1.0/3.0),1);
    check(std::abs(px-4.67653718)<1e-6, "500 m at 100 km, 60 degree FOV");
    check(projectedErrorPx(500,200000,0,1080,std::sqrt(1.0/3.0),1)==px/2, "distance halves error");
    check(projectedErrorPx(500,100000,50000,1080,std::sqrt(1.0/3.0),1)==2*px, "near sphere edge");
    check(projectedErrorPx(500,100000,0,1080,std::sqrt(1.0/3.0),2)==2*px, "exaggeration");
    check(projectedErrorPx(0,0,100,1080,1,1)==0, "flat near terrain remains flat");
    check(std::isfinite(projectedErrorPx(1,0,100,1080,1,1)), "eye inside sphere avoids singularity");
    check(projectedErrorPx(1,100,0,1080,0,1)==0, "invalid FOV");
    check(!needsSplit(0,1000,false), "zero disables");
    check(!needsSplit(4,3,false) && needsSplit(4,3,true), "separate merge hysteresis");
    check(needsSplit(4,5,false) && !needsSplit(4,2,true), "refine and merge thresholds");
    std::puts("Globe terrain error LOD passed");
}
