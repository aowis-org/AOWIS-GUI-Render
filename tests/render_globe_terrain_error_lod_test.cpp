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
    // Ranking is independent of the threshold and traversal order.
    const double head_on = refinementPriorityPx(500, 100, 100000, 0, 1080, 1, 1, 1);
    const double grazing = refinementPriorityPx(500, 100, 100000, 0, 1080, 1, 1, 0);
    check(head_on > 0 && grazing == 4 * head_on, "grazing summit loss receives bounded priority boost");
    check(refinementPriorityPx(0, 500, 100000, 0, 1080, 1, 1, 0) == head_on,
          "grazing valley fill is not boosted");
    check(refinementPriorityPx(500, 100, 100000, 200000, 1080, 1, 1, 1) == 2 * head_on,
          "a large visibility sphere cannot create singular ranking");
    CandidateQueue queue;
    queue.push({head_on, 10, 0}); // visited first
    queue.push({grazing, 20, 1}); // visited later
    queue.push({grazing, 15, 2}); // deterministic tie
    check(queue.top().key == 15, "highest priority first, stable key breaks ties");
    queue.pop();
    check(queue.top().key == 20, "later candidate outranks earlier candidate");
    queue.pop();
    queue.push({2 * head_on, 30, 1}); // newly exposed child, reusing parent slot
    check(queue.top().key == 30, "new child competes globally with remaining leaves");
    queue.pop();
    check(queue.top().key == 10 && queue.top().leaf_index == 0, "original candidate retained");
    check(replacementFits(297, 4, 300), "exact leaf budget fits");
    check(!replacementFits(298, 4, 300), "partial replacement forbidden");
    check(!replacementFits(298, 0, 300), "keep parent when no children visible");
    check(replacementFits(300, 1, 300), "one visible child does not increase leaf count");
    check(!replacementFits(301, 1, 300), "invalid existing budget rejected");
    std::puts("Globe terrain error LOD passed");
}
