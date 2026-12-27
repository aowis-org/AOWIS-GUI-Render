#include "map/render/map_native_dem_mesh.h"

#include <cstdio>
#include <limits>
#include <cstdlib>

namespace {
void require(bool condition, const char *description)
{
    if (!condition) { std::fprintf(stderr,"FAIL: %s\n",description); std::exit(1); }
}
}
int main()
{
    // Deliberately unequal native steps, non-square grid. Pixel edges and
    // actual sample centres must not be conflated.
    const MapNativeDemGeometry g{18.000125, 12.00025, 0.00025, 0.0005, 130, 67};
    require(g.valid(), "valid native lattice");
    require(std::abs(g.westEdge()-18.0)<1e-12 && std::abs(g.northEdge()-12.0005)<1e-12,
            "half-cell footprint is not the vertex coordinate");
    auto patches=mapNativeDemPatches(g);
    require(patches.size()==6, "bounded rectangular grid partition");
    std::vector<int> visits(std::size_t((g.columns-1)*(g.rows-1)));
    for (const auto &p:patches)
    {
        require(p.valid(g),"patch limits");
        for (int r=0;r<p.rows-1;++r)
            for (int c=0;c<p.columns-1;++c)
                ++visits[std::size_t(p.first_row+r)*(g.columns-1)+p.first_column+c];
    }
    for (int v:visits) require(v==1,"every source quad exactly once");
    std::vector<float> z(g.sampleCount(),-3.25f);
    const auto project=[](double lon,double lat,double h){return MapNativeDemPosition{lon,lat,h};};
    const auto texture=[](double lon,double lat){return MapNativeDemUv{float(lon),float(lat)};};
    auto a=buildMapNativeDemMesh(g,z,patches[0],project,texture);
    auto b=buildMapNativeDemMesh(g,z,patches[1],project,texture);
    require(a && b,"built patches");
    require(a->indices.size()==64*64*6,"full resolution triangles");
    require(a->indices[0]==0 && a->indices[1]==65 && a->indices[2]==1,"existing winding");
    require(a->vertices[0].x==float(g.longitude(0)) && a->vertices[0].y==float(g.latitude(0))
            && a->vertices[0].z==-3.25f,"unmodified sample centre and signed native elevation");
    for(int r=0;r<65;++r)
    {
        const auto &v=a->vertices[std::size_t(r)*65+64], &w=b->vertices[std::size_t(r)*65];
        require(v.x==w.x && v.y==w.y && v.z==w.z && v.u==w.u && v.v==w.v
                && v.normal.x==w.normal.x && v.normal.y==w.normal.y && v.normal.z==w.normal.z,
                "shared edge including normals");
    }
    z[1]=std::numeric_limits<float>::quiet_NaN();
    auto hole=buildMapNativeDemMesh(g,z,patches[0],project,texture);
    require(hole && hole->indices.size()<a->indices.size(),"no-data removes faces");
    for (auto index:hole->indices) require(index!=1,"no invented height for no-data");
    require(!buildMapNativeDemMesh(g,z,{0,0,66,2},project,texture),"16-bit patch bound");
    require(!buildMapNativeDemMesh(g,std::span<const float>(z).first(3),patches[0],project,texture),
            "truncated samples rejected");
    auto invalid=g;
    invalid.step_lat_deg=-1;
    require(mapNativeDemPatches(invalid).empty(),"reject invalid spacing");
    std::puts("Native DEM sample centres, patch coverage, seams and no-data passed.");
}
