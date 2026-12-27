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

    // Exactly six segments survive: two horizontal, two vertical, two
    // diagonal. Neither the rectangular cut boundary nor new triangulation
    // diagonals are original DEM edges.
    require(clipped->wire_indices.size()==12,"six original edge segments");
    double total_length=0;
    for(std::size_t i=0;i<clipped->wire_indices.size();i+=2)
    {
        const auto ia=clipped->wire_indices[i],ib=clipped->wire_indices[i+1];
        require(ia<clipped->vertices.size()&&ib<clipped->vertices.size(),"valid wire indices");
        const auto &a=clipped->vertices[ia],&b=clipped->vertices[ib];
        require((a.u==.5f&&b.u==.5f)||(a.v==.5f&&b.v==.5f)
            ||(a.u+a.v==1.f&&b.u+b.v==1.f),"no artificial tile or fan edge");
        total_length+=std::hypot(double(a.u-b.u),double(a.v-b.v));
    }
    require(std::abs(total_length-(2+std::sqrt(2.0)))<1e-6,
        "all original segments retained without duplicates");

    // Boundary interpolated values from each side of the same source
    // triangle agree when clipping adjacent imagery tiles.
    const auto left_uv=[](double lon,double lat){return MapNativeDemUv{float(lon),float(2-lat)};};
    const auto right_uv=[](double lon,double lat){return MapNativeDemUv{float(lon-1),float(2-lat)};};
    auto left=mapNativeDemClipToTile(*buildMapNativeDemMesh(geometry,z,{0,0,3,3},position,left_uv));
    auto right=mapNativeDemClipToTile(*buildMapNativeDemMesh(geometry,z,{0,0,3,3},position,right_uv));
    require(left&&right,"adjacent native tiles");
    // When a tile boundary really IS a native grid edge, keep it.
    for(const auto *tile:{&*left,&*right})
    {
        require(tile->wire_indices.size()==10,"one quad has five genuine edges");
        for(std::size_t i=0;i<tile->wire_indices.size();i+=2)
        {
            const auto &a=tile->vertices[tile->wire_indices[i]];
            const auto &b=tile->vertices[tile->wire_indices[i+1]];
            require(a.u==b.u || a.v==b.v || a.u+a.v==b.u+b.v,
                "original edge through exact tile boundary");
        }
    }

    for(const auto &a:left->vertices) if(a.u==1)
    {
        bool found=false;
        for(const auto &b:right->vertices) if(b.u==0 && a.v==b.v && a.x==b.x&&a.y==b.y&&a.z==b.z)
            found=true;
        require(found,"native tile shared edge");
    }
    // Exercise asymmetric UV boundaries (not just evenly split cells).
    // Compare total wire length with independently clipped source edges.
    for(double x:{0.0,0.17,0.51,0.89,1.0})
        for(double y:{0.0,0.23,0.64,0.97,1.0})
        {
            const auto offset_uv=[=](double lon,double lat){
                return MapNativeDemUv{float(lon-x),float(2-lat-y)};
            };
            const auto src=buildMapNativeDemMesh(geometry,z,{0,0,3,3},position,offset_uv);
            const auto tile=mapNativeDemClipToTile(*src);
            require(bool(tile),"asymmetric tile covered");
            std::set<std::pair<std::uint16_t,std::uint16_t>> unique;
            double expected=0;
            for(std::size_t i=0;i<src->indices.size();i+=3)
                for(int e=0;e<3;++e)
                {
                    const auto [a,b]=std::minmax(src->indices[i+e],src->indices[i+(e+1)%3]);
                    if(!unique.emplace(a,b).second) continue;
                    const auto &p=src->vertices[a],&q=src->vertices[b];
                    const double du=double(q.u)-p.u, dv=double(q.v)-p.v;
                    double lo=0,hi=1;
                    const auto limit=[&](double v,double delta) {
                        if(delta==0) return v>=0 && v<=1;
                        const double t0=-v/delta,t1=(1-v)/delta;
                        lo=std::max(lo,std::min(t0,t1));
                        hi=std::min(hi,std::max(t0,t1));
                        return hi>lo;
                    };
                    if(limit(p.u,du)&&limit(p.v,dv))
                        expected+=std::hypot(du,dv)*(hi-lo);
                }
            double actual=0;
            for(std::size_t i=0;i<tile->wire_indices.size();i+=2)
            {
                const auto &p=tile->vertices[tile->wire_indices[i]];
                const auto &q=tile->vertices[tile->wire_indices[i+1]];
                const auto onEdge=[](const auto &p,const auto &a,const auto &b) {
                    const double du=double(b.u)-a.u,dv=double(b.v)-a.v;
                    return std::abs((p.u-a.u)*dv-(p.v-a.v)*du)<1e-6
                        && p.u>=std::min(a.u,b.u)-1e-6 && p.u<=std::max(a.u,b.u)+1e-6
                        && p.v>=std::min(a.v,b.v)-1e-6 && p.v<=std::max(a.v,b.v)+1e-6;
                };
                bool genuine=false;
                for(const auto &[a,b]:unique)
                    if(onEdge(p,src->vertices[a],src->vertices[b]) &&
                       onEdge(q,src->vertices[a],src->vertices[b])) genuine=true;
                require(genuine,"asymmetric wire segment belongs to a source edge");
                actual+=std::hypot(double(q.u)-p.u,double(q.v)-p.v);
            }
            // Outer tile borders coincident with an original edge are
            // counted once, including exact boundary cases.
            require(std::abs(actual-expected)<1e-5,"complete asymmetric source wireframe");
        }
    auto hole=*source;
    hole.indices.erase(hole.indices.begin(),hole.indices.begin()+6);
    require(!mapNativeDemClipToTile(hole),"partial coverage falls back");
    hole=*source;
    hole.indices[0]=65535;
    require(!mapNativeDemClipToTile(hole),"invalid index rejected");
    std::puts("Native DEM tile clipping, native sample preservation, seams and fallback passed.");
}
