#include "map/render/map_native_dem_tile_clip.h"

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
    // One source grid crossing tile boundaries; centre sample is inside the
    // tile, with intentionally nonplanar elevations to test triangle clipping.
    const MapNativeDemGeometry geometry{0,2,1,1,3,3};
    const std::vector<float> z{1,2,3,4,50,6,7,8,9};
    const auto position=[](double lon,double lat,double h){return MapNativeDemPosition{lon,lat,h};};
    const auto uv=[](double lon,double lat){return MapNativeDemUv{float(lon-.5),float(1.5-lat)};};
    const auto source=buildMapNativeDemMesh(geometry,z,{0,0,3,3},position,uv);
    require(bool(source),"native source mesh");
    const auto clipped=mapNativeDemClipToTile(*source);
    require(bool(clipped),"complete tile can replace normalized mesh");
    bool center_found=false;
    for(const auto &v:clipped->vertices)
    {
        require(v.u>=0&&v.u<=1&&v.v>=0&&v.v<=1,"clipped imagery UVs");
        if(v.u==.5f&&v.v==.5f)
        {
            require(v.x==1&&v.y==1&&v.z==50,"interior native sample unchanged");
            center_found=true;
        }
    }
    require(center_found,"native peak remains a mesh vertex");
    for(auto i:clipped->indices) require(i<clipped->vertices.size(),"valid 16-bit indices");

    // Boundary interpolated values from each side of the same source
    // triangle agree when clipping adjacent imagery tiles.
    const auto left_uv=[](double lon,double lat){return MapNativeDemUv{float(lon),float(2-lat)};};
    const auto right_uv=[](double lon,double lat){return MapNativeDemUv{float(lon-1),float(2-lat)};};
    auto left=mapNativeDemClipToTile(*buildMapNativeDemMesh(geometry,z,{0,0,3,3},position,left_uv));
    auto right=mapNativeDemClipToTile(*buildMapNativeDemMesh(geometry,z,{0,0,3,3},position,right_uv));
    require(left&&right,"adjacent native tiles");
    for(const auto &a:left->vertices) if(a.u==1)
    {
        bool found=false;
        for(const auto &b:right->vertices) if(b.u==0 && a.v==b.v && a.x==b.x&&a.y==b.y&&a.z==b.z)
            found=true;
        require(found,"native tile shared edge");
    }
    auto hole=*source;
    hole.indices.erase(hole.indices.begin(),hole.indices.begin()+6);
    require(!mapNativeDemClipToTile(hole),"partial coverage falls back");
    hole=*source;
    hole.indices[0]=65535;
    require(!mapNativeDemClipToTile(hole),"invalid index rejected");
    std::puts("Native DEM tile clipping, native sample preservation, seams and fallback passed.");
}
