#include "map/data/map_native_dem_mosaic.h"
#include "map/render/map_native_dem_tile_clip.h"

#include <array>
#include <cstdio>
#include <cstdlib>

namespace {
void require(bool ok,const char *message)
{
    if(!ok){std::fprintf(stderr,"FAIL: %s\n",message);std::exit(1);}
}
}
int main()
{
    const auto addresses=mapNativeDemWindowsForBounds({18.025,11.995,18.045,12.015});
    require(addresses.size()==4,"four core windows at an intersection");
    require(mapNativeDemWindowsForBounds({-180,-85,-179.99,-84.99}).size()==1,"coverage edge");
    require(mapNativeDemWindowsForBounds({-180,-85,180,85}).empty(),"global window enumeration rejected");
    constexpr double dx=.001,dy=.002;
    const MapNativeDemGeometry a{18,12.04,dx,dy,37,22};
    const MapNativeDemGeometry b{18.032,12.04,dx,dy,37,22};
    const MapNativeDemGeometry c{18,12.004,dx,dy,37,22};
    const MapNativeDemGeometry d{18.032,12.004,dx,dy,37,22};
    const auto sourceValues=[](const MapNativeDemGeometry &g) {
        std::vector<float> z;
        for(int r=0;r<g.rows;++r)
            for(int col=0;col<g.columns;++col)
                z.push_back(float(std::round((g.longitude(col)-18)/dx)*3+
                    std::round((12.04-g.latitude(r))/dy)*7-125));
        return z;
    };
    auto za=sourceValues(a),zb=sourceValues(b),zc=sourceValues(c),zd=sourceValues(d);
    const std::array<MapNativeDemWindowView,4> views{{{a,za},{b,zb},{c,zc},{d,zd}}};
    const MapNativeDemBounds bounds{18.0254,11.9904,18.0463,12.0151};
    const auto merged=mapNativeDemMosaic(views,bounds);
    require(bool(merged),"four windows merged without resampling");
    const auto &g=merged->geometry;
    require(g.step_lon_deg==dx&&g.step_lat_deg==dy,"source steps retained");
    for(int r=0;r<g.rows;++r)
        for(int col=0;col<g.columns;++col)
        {
            const float expected=float(std::round((g.longitude(col)-18)/dx)*3+
                    std::round((12.04-g.latitude(r))/dy)*7-125);
            require(merged->elevations[std::size_t(r)*g.columns+col]==expected,"exact native sample");
        }
    auto reversed=views;
    std::reverse(reversed.begin(),reversed.end());
    auto reverse_result=mapNativeDemMosaic(reversed,bounds);
    require(reverse_result&&reverse_result->elevations==merged->elevations,"source order independent");
    require(!mapNativeDemMosaic(std::span(views).first(3),bounds),"missing core samples rejected");
    auto incompatible=views;
    incompatible[1].geometry.step_lon_deg*=2;
    require(!mapNativeDemMosaic(incompatible,bounds),"mixed native lattice rejected");
    incompatible=views;
    incompatible[1].geometry.first_longitude_deg+=dx*.25;
    require(!mapNativeDemMosaic(incompatible,bounds),"misaligned grid rejected");
    // Conflict inside overlap and requested core.
    zb[std::size_t(17)*b.columns]+=1;
    require(!mapNativeDemMosaic(views,bounds),"conflicting duplicate samples rejected");
    zb[std::size_t(17)*b.columns]-=1;
    const auto project=[](double lon,double lat,double h){return MapNativeDemPosition{lon,lat,h};};
    const auto texture=[bounds](double lon,double lat) {
        return MapNativeDemUv{float((lon-bounds.west)/(bounds.east-bounds.west)),
                             float((bounds.north-lat)/(bounds.north-bounds.south))};
    };
    const auto native=buildMapNativeDemMesh(g,merged->elevations,{0,0,g.columns,g.rows},project,texture);
    require(native && mapNativeDemClipToTile(*native),"merged native quads cover tile once");
    // The clipping fast path must retain indexed vertices for a full
    // regular source mesh instead of allocating three vertices per face.
    const MapNativeDemGeometry large{0,2,.001,.001,65,65};
    const auto full=buildMapNativeDemMesh(large,std::vector<float>(large.sampleCount(),5),
        {0,0,65,65},project,[](double lon,double lat) {
            return MapNativeDemUv{float(lon/.064),float((2-lat)/.064)};
        });
    const auto clipped=mapNativeDemClipToTile(*full);
    require(clipped && clipped->vertices.size()==large.sampleCount()
        && clipped->indices.size()==64*64*6,"shared interior vertex path");
    std::puts("Native DEM mosaic, overlap identity, missing data and indexed clipping passed.");
}
