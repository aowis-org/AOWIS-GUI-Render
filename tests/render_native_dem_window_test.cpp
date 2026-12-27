#include "map/data/map_native_dem_window.h"

#include <cstdio>
#include <cstdlib>

namespace {
void require(bool ok,const char *message)
{
    if (!ok) {std::fprintf(stderr,"FAIL: %s\n",message);std::exit(1);}
}
}
int main()
{
    require(!mapNativeDemWindowAt(180,0) && !mapNativeDemWindowAt(0,86),"coverage limits");
    const auto a=*mapNativeDemWindowAt(18.001,12.001);
    const auto same=*mapNativeDemWindowAt(18.002,12.002);
    require(a.x==same.x && a.y==same.y,"stable geographical window key");
    auto b=a; ++b.x;
    const auto core_a=mapNativeDemWindowBounds(a,false),core_b=mapNativeDemWindowBounds(b,false);
    require(core_a.east==core_b.west,"nonoverlapping core ownership");
    const auto pad_a=mapNativeDemWindowBounds(a),pad_b=mapNativeDemWindowBounds(b);
    require(pad_a.east-pad_b.west>=2.0/512,"overlapping native sample halo");
    const auto edge=mapNativeDemWindowBounds(*mapNativeDemWindowAt(-180,-85));
    require(edge.west==-180 && edge.south==-85,"bounds within server coverage");
    const auto bounds=mapNativeDemWindowBounds(a);
    constexpr double step=1.0/3600;
    const double x=std::floor(bounds.west/step+0.5), y=std::floor(-bounds.north/step+0.5);
    MapNativeDemGeometry g{x*step,-y*step,step,step,
        int(std::ceil(bounds.east/step+0.5)-x),int(std::ceil(-bounds.south/step+0.5)-y)};
    require(mapNativeDemCoversWindow(g,a),"native sample footprint covers request");
    require(!mapNativeDemCoversWindow(g,b),"other native window rejected");
    --g.columns;
    require(!mapNativeDemCoversWindow(g,a),"truncated window rejected");
    std::puts("Native DEM stable window bounds, overlap and coverage passed.");
}
