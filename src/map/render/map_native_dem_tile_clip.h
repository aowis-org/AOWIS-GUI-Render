#ifndef MAP_NATIVE_DEM_TILE_CLIP_H
#define MAP_NATIVE_DEM_TILE_CLIP_H

#include "map/render/map_native_dem_mesh.h"

#include <array>
#include <limits>

// Clip existing source triangles in their XYZ tile UV space. Interior source
// samples are copied unchanged; only the imagery tile boundaries add vertices.
// Interpolate along the original triangle, never resample the DEM heights.
inline std::optional<MapNativeDemMesh> mapNativeDemClipToTile(const MapNativeDemMesh &source)
{
    MapNativeDemMesh result;
    double covered_area=0;
    const auto mix=[](const MapGlobeSurfaceVertex &a,const MapGlobeSurfaceVertex &b,double t) {
        const auto lerp=[t](double x,double y){return float(x+(y-x)*t);};
        MapGlobeSurfaceVertex p{lerp(a.x,b.x),lerp(a.y,b.y),lerp(a.z,b.z),
                                lerp(a.u,b.u),lerp(a.v,b.v),{}};
        p.normal=mapGlobePackNormal(lerp(a.normal.x,b.normal.x)-127.5,
                                    lerp(a.normal.y,b.normal.y)-127.5,
                                    lerp(a.normal.z,b.normal.z)-127.5);
        return p;
    };
    if (source.indices.size()%3) return std::nullopt;
    // Interior triangles reuse the original vertex once, rather than
    // expanding every face into three copies. Only clipped boundary
    // triangles need new vertices.
    constexpr auto missing=std::numeric_limits<std::uint32_t>::max();
    std::vector<std::uint32_t> remap(source.vertices.size(),missing);
    const auto area2=[](const MapGlobeSurfaceVertex &a,const MapGlobeSurfaceVertex &b,
                        const MapGlobeSurfaceVertex &c) {
        return (double(b.u)-a.u)*(double(c.v)-a.v)-(double(b.v)-a.v)*(double(c.u)-a.u);
    };
    for (std::size_t i=0;i<source.indices.size();i+=3)
    {
        const auto a=source.indices[i],b=source.indices[i+1],c=source.indices[i+2];
        if(a>=source.vertices.size()||b>=source.vertices.size()||c>=source.vertices.size())
            return std::nullopt;
        const auto inside=[](const MapGlobeSurfaceVertex &v) {
            return v.u>=0&&v.u<=1&&v.v>=0&&v.v<=1;
        };
        if(inside(source.vertices[a])&&inside(source.vertices[b])&&inside(source.vertices[c]))
        {
            const double area=std::abs(area2(source.vertices[a],source.vertices[b],source.vertices[c]))*.5;
            if(area<=1e-14) continue;
            for(auto index:{a,b,c})
            {
                if(remap[index]==missing)
                {
                    if(result.vertices.size()>=65536) return std::nullopt;
                    remap[index]=std::uint32_t(result.vertices.size());
                    result.vertices.push_back(source.vertices[index]);
                }
                result.indices.push_back(std::uint16_t(remap[index]));
            }
            covered_area+=area;
            continue;
        }
        std::vector<MapGlobeSurfaceVertex> polygon;
        for (int j=0;j<3;++j) {
            if (source.indices[i+j]>=source.vertices.size()) return std::nullopt;
            const auto &v=source.vertices[source.indices[i+j]];
            if (!std::isfinite(v.u)||!std::isfinite(v.v)) return std::nullopt;
            polygon.push_back(v);
        }
        // Sutherland-Hodgman clipping against the four imagery boundaries.
        for(int edge=0;edge<4 && !polygon.empty();++edge)
        {
            const bool x_axis=edge<2;
            const float boundary=edge%2==0?0.f:1.f;
            const auto component=[x_axis](const MapGlobeSurfaceVertex &v){return x_axis?v.u:v.v;};
            const auto inside=[&](const MapGlobeSurfaceVertex &v) {
                return edge%2==0?component(v)>=boundary:component(v)<=boundary;
            };
            std::vector<MapGlobeSurfaceVertex> next;
            auto previous=polygon.back();
            for(const auto &current:polygon)
            {
                if (inside(previous)!=inside(current))
                {
                    const double a=component(previous), b=component(current);
                    // Consistent ordering for a shared edge when neighbouring
                    // triangles traverse it in opposite directions.
                    auto intersection=a<b?mix(previous,current,(boundary-a)/(b-a))
                                         :mix(current,previous,(boundary-b)/(a-b));
                    if(x_axis) intersection.u=boundary; else intersection.v=boundary;
                    next.push_back(intersection);
                }
                if(inside(current)) next.push_back(current);
                previous=current;
            }
            polygon.swap(next);
        }
        if(polygon.size()<3) continue;
        // Compact triangle list. At close zoom a tile contains few original
        // samples; the 16-bit index bound is enforced before appending.
        for(std::size_t j=1;j+1<polygon.size();++j)
        {
            const auto &a=polygon[0],&b=polygon[j],&c=polygon[j+1];
            const double area=std::abs(area2(a,b,c))*.5;
            if(area<=1e-14) continue;
            if(result.vertices.size()+3>65536) return std::nullopt;
            const auto base=std::uint16_t(result.vertices.size());
            result.vertices.insert(result.vertices.end(),{a,b,c});
            result.indices.insert(result.indices.end(),{base,std::uint16_t(base+1),std::uint16_t(base+2)});
            covered_area+=area;
        }
    }
    // Never replace a complete normalized tile with partial coverage or
    // missing-data holes. A mixed-lattice or sparse area stays on fallback.
    if(std::abs(covered_area-1.0)>1e-5) return std::nullopt;
    return result;
}
#endif
