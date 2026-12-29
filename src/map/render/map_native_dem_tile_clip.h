#ifndef MAP_NATIVE_DEM_TILE_CLIP_H
#define MAP_NATIVE_DEM_TILE_CLIP_H

#include "map/render/map_native_dem_mesh.h"

#include <array>
#include <limits>
#include <set>
#include <utility>

namespace MapNativeDemClip
{
struct ClipVertex {
    MapGlobeSurfaceVertex vertex;
    unsigned edges; // bit i: lies on original triangle edge i
};

inline float lerp(double x,double y,double t) { return float(x+(y-x)*t); }

inline MapGlobeSurfaceVertex mix(const MapGlobeSurfaceVertex &a,const MapGlobeSurfaceVertex &b,double t)
{
    MapGlobeSurfaceVertex p{lerp(a.x,b.x,t),lerp(a.y,b.y,t),lerp(a.z,b.z,t),
                            lerp(a.u,b.u,t),lerp(a.v,b.v,t),{}};
    p.normal=mapGlobePackNormal(lerp(a.normal.x,b.normal.x,t)-127.5,
                                lerp(a.normal.y,b.normal.y,t)-127.5,
                                lerp(a.normal.z,b.normal.z,t)-127.5);
    return p;
}

// Twice the signed area in UV space.
inline double area2(const MapGlobeSurfaceVertex &a,const MapGlobeSurfaceVertex &b,
                    const MapGlobeSurfaceVertex &c)
{
    return (double(b.u)-a.u)*(double(c.v)-a.v)-(double(b.v)-a.v)*(double(c.u)-a.u);
}

inline bool insideTile(const MapGlobeSurfaceVertex &v)
{
    return v.u>=0&&v.u<=1&&v.v>=0&&v.v<=1;
}

inline float component(const MapGlobeSurfaceVertex &v,bool x_axis) { return x_axis?v.u:v.v; }

// Inside one of the four imagery boundaries: 0/1 = u min/max, 2/3 = v min/max.
inline bool insideEdge(const MapGlobeSurfaceVertex &v,int edge)
{
    return edge%2==0?component(v,edge<2)>=0.f:component(v,edge<2)<=1.f;
}

// Retains the clipped segment of an original triangle edge once per tile.
inline void emitEdge(MapNativeDemMesh &result,std::set<std::pair<std::uint16_t,std::uint16_t>> &emitted,
                     const std::uint16_t (&original)[3],unsigned mask,std::uint16_t from,std::uint16_t to)
{
    const MapGlobeSurfaceVertex &p=result.vertices[from], &q=result.vertices[to];
    if(p.u==q.u && p.v==q.v) return;
    for(unsigned edge=0;edge<3;++edge)
        if(mask & (1u<<edge))
        {
            const std::pair<std::uint16_t,std::uint16_t> key=
                std::minmax(original[edge],original[(edge+1)%3]);
            if(emitted.insert(key).second)
                result.wire_indices.insert(result.wire_indices.end(),{from,to});
            return;
        }
}
}

// Clip existing source triangles in their XYZ tile UV space. Interior source
// samples are copied unchanged; only the imagery tile boundaries add vertices.
// Interpolate along the original triangle, never resample the DEM heights.
inline std::optional<MapNativeDemMesh> mapNativeDemClipToTile(const MapNativeDemMesh &source)
{
    using namespace MapNativeDemClip;
    MapNativeDemMesh result;
    double covered_area=0;
    if (source.indices.size()%3) return std::nullopt;
    // Interior triangles reuse the original vertex once, rather than
    // expanding every face into three copies. Only clipped boundary
    // triangles need new vertices.
    constexpr std::uint32_t missing=std::numeric_limits<std::uint32_t>::max();
    std::vector<std::uint32_t> remap(source.vertices.size(),missing);
    // An original edge can be shared by two source triangles. Retain its
    // clipped segment once per tile, never the artificial UV cuts or fan
    // diagonals. The line indices refer to the unchanged surface vertices.
    std::set<std::pair<std::uint16_t,std::uint16_t>> emitted;
    for (std::size_t i=0;i<source.indices.size();i+=3)
    {
        const std::uint16_t a=source.indices[i],b=source.indices[i+1],c=source.indices[i+2];
        if(a>=source.vertices.size()||b>=source.vertices.size()||c>=source.vertices.size())
            return std::nullopt;
        const std::uint16_t original[3]={a,b,c};
        if(insideTile(source.vertices[a])&&insideTile(source.vertices[b])&&insideTile(source.vertices[c]))
        {
            const double area=std::abs(area2(source.vertices[a],source.vertices[b],source.vertices[c]))*.5;
            if(area<=1e-14) continue;
            for(std::uint16_t index:{a,b,c})
            {
                if(remap[index]==missing)
                {
                    if(result.vertices.size()>=65536) return std::nullopt;
                    remap[index]=std::uint32_t(result.vertices.size());
                    result.vertices.push_back(source.vertices[index]);
                }
                result.indices.push_back(std::uint16_t(remap[index]));
            }
            for(unsigned edge=0;edge<3;++edge)
                emitEdge(result,emitted,original,1u<<edge,std::uint16_t(remap[original[edge]]),
                    std::uint16_t(remap[original[(edge+1)%3]]));
            covered_area+=area;
            continue;
        }
        std::vector<ClipVertex> polygon;
        for (int j=0;j<3;++j) {
            if (source.indices[i+j]>=source.vertices.size()) return std::nullopt;
            const MapGlobeSurfaceVertex &v=source.vertices[source.indices[i+j]];
            if (!std::isfinite(v.u)||!std::isfinite(v.v)) return std::nullopt;
            polygon.push_back({v,(1u<<j)|(1u<<((j+2)%3))});
        }
        // Sutherland-Hodgman clipping against the four imagery boundaries.
        for(int edge=0;edge<4 && !polygon.empty();++edge)
        {
            const bool x_axis=edge<2;
            const float boundary=edge%2==0?0.f:1.f;
            std::vector<ClipVertex> next;
            ClipVertex previous=polygon.back();
            for(const ClipVertex &current:polygon)
            {
                if (insideEdge(previous.vertex,edge)!=insideEdge(current.vertex,edge))
                {
                    const double a=component(previous.vertex,x_axis), b=component(current.vertex,x_axis);
                    // Consistent ordering for a shared edge when neighbouring
                    // triangles traverse it in opposite directions.
                    MapGlobeSurfaceVertex intersection=a<b?mix(previous.vertex,current.vertex,(boundary-a)/(b-a))
                                         :mix(current.vertex,previous.vertex,(boundary-b)/(a-b));
                    if(x_axis) intersection.u=boundary; else intersection.v=boundary;
                    const unsigned edges=a==boundary?previous.edges:
                        b==boundary?current.edges:(previous.edges & current.edges);
                    next.push_back({intersection,edges});
                }
                if(insideEdge(current.vertex,edge)) next.push_back(current);
                previous=current;
            }
            polygon.swap(next);
        }
        if(polygon.size()<3) continue;
        // Compact triangle list. At close zoom a tile contains few original
        // samples; the 16-bit index bound is enforced before appending.
        for(std::size_t j=1;j+1<polygon.size();++j)
        {
            const ClipVertex &p=polygon[0],&q=polygon[j],&r=polygon[j+1];
            const MapGlobeSurfaceVertex &a=p.vertex,&b=q.vertex,&c=r.vertex;
            const double area=std::abs(area2(a,b,c))*.5;
            if(area<=1e-14) continue;
            if(result.vertices.size()+3>65536) return std::nullopt;
            const std::uint16_t base=std::uint16_t(result.vertices.size());
            result.vertices.insert(result.vertices.end(),{a,b,c});
            result.indices.insert(result.indices.end(),{base,std::uint16_t(base+1),std::uint16_t(base+2)});
            emitEdge(result,emitted,original,p.edges&q.edges,base,std::uint16_t(base+1));
            emitEdge(result,emitted,original,q.edges&r.edges,std::uint16_t(base+1),std::uint16_t(base+2));
            emitEdge(result,emitted,original,r.edges&p.edges,std::uint16_t(base+2),base);
            covered_area+=area;
        }
    }
    // Never replace a complete normalized tile with partial coverage or
    // missing-data holes. A mixed-lattice or sparse area stays on fallback.
    if(std::abs(covered_area-1.0)>1e-5) return std::nullopt;
    return result;
}
#endif
