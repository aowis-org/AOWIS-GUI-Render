#ifndef MAP_GLOBE_VEHICLE_SHADOW_H
#define MAP_GLOBE_VEHICLE_SHADOW_H

#include "physics/physics_world.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

// Orthographic light space in metric coordinates relative to a vehicle.
// z increases toward the sun; points along a light ray share x/y.
struct MapGlobeVehicleShadowFrame
{
    using Vector = aowis::physics::Vector;
    Vector right, up, sun;

    static double dot(Vector a, Vector b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
    static Vector cross(Vector a, Vector b) {
        return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
    }
    static std::optional<Vector> unit(Vector v) {
        const double n = std::hypot(v.x,v.y,v.z);
        if (!std::isfinite(n) || n < 1e-8) return std::nullopt;
        return Vector{v.x/n,v.y/n,v.z/n};
    }
    static std::optional<MapGlobeVehicleShadowFrame> make(Vector towardSun, Vector vertical) {
        const auto sun = unit(towardSun);
        const auto zenith = unit(vertical);
        if (!sun || !zenith || dot(*sun,*zenith) < 0.1) return std::nullopt;
        auto right = unit(cross(*zenith,*sun));
        if (!right) right = unit(cross(Vector{1,0,0},*sun));
        if (!right) right = unit(cross(Vector{0,1,0},*sun));
        if (!right) return std::nullopt;
        return MapGlobeVehicleShadowFrame{*right,cross(*sun,*right),*sun};
    }
    Vector project(Vector v) const {
        return {dot(this->right,v),dot(this->up,v),dot(this->sun,v)};
    }
    Vector unproject(Vector v) const {
        return {this->right.x*v.x+this->up.x*v.y+this->sun.x*v.z,
                this->right.y*v.x+this->up.y*v.y+this->sun.y*v.z,
                this->right.z*v.x+this->up.z*v.y+this->sun.z*v.z};
    }
};

// Clip real terrain triangles to the bounded shadow prism in light space.
// One triangle clipped by six planes has at most nine vertices. No skirt
// or invented ground plane is used; interpolation preserves its plane.
struct MapGlobeVehicleShadowPolygon
{
    std::array<aowis::physics::Vector,12> points{};
    std::size_t count = 0;
};

inline MapGlobeVehicleShadowPolygon mapGlobeVehicleShadowClip(
    const std::array<aowis::physics::Vector,3> &triangle,
    double radius, double nearSun, double farSun)
{
    using Vector = aowis::physics::Vector;
    MapGlobeVehicleShadowPolygon polygon;
    if (!std::isfinite(radius) || radius <= 0 ||
        !std::isfinite(nearSun) || !std::isfinite(farSun) || farSun >= nearSun)
        return polygon;
    for (Vector p : triangle)
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            return polygon;
    const auto component = [](Vector p,int axis) {
        return axis == 0 ? p.x : (axis == 1 ? p.y : p.z);
    };
    const std::array<double,3> low{-radius,-radius,farSun}, high{radius,radius,nearSun};
    // Cheap reject for the great majority of retained triangles.
    for (int axis=0;axis<3;++axis) {
        const double a = component(triangle[0],axis), b = component(triangle[1],axis), c = component(triangle[2],axis);
        if (std::min({a,b,c}) > high[axis] || std::max({a,b,c}) < low[axis])
            return polygon;
    }
    std::copy(triangle.begin(),triangle.end(),polygon.points.begin());
    polygon.count = 3;
    for (int axis=0;axis<3;++axis) {
        for (bool upper : {false,true}) {
            if (polygon.count == 0) return polygon;
            MapGlobeVehicleShadowPolygon clipped;
            const double plane = upper ? high[axis] : low[axis];
            const auto signedDistance = [&](Vector p) {
                return upper ? plane-component(p,axis) : component(p,axis)-plane;
            };
            Vector previous = polygon.points[polygon.count-1];
            double d0 = signedDistance(previous);
            for (std::size_t i=0;i<polygon.count;++i) {
                const Vector current = polygon.points[i];
                const double d1 = signedDistance(current);
                if ((d0 > 0 && d1 < 0) || (d0 < 0 && d1 > 0)) {
                    const double t = d0/(d0-d1);
                    clipped.points[clipped.count++] = {std::lerp(previous.x,current.x,t),
                        std::lerp(previous.y,current.y,t),std::lerp(previous.z,current.z,t)};
                }
                if (d1 >= 0) clipped.points[clipped.count++] = current;
                previous = current;
                d0 = d1;
            }
            polygon = clipped;
        }
    }
    return polygon;
}

// Cell layout is expressed in texture UV coordinates, not in framebuffer
// row coordinates. The caster clip matrix uses the same mapping with an
// origin flip on renderers whose render-target textures start at the top.
struct MapGlobeVehicleShadowAtlas
{
    static constexpr int Columns = 4;
    static constexpr int Rows = 2;
    static constexpr int Slots = Columns*Rows;
    static constexpr int CellSize = 128;
    static constexpr int Width = Columns*CellSize;
    static constexpr int Height = Rows*CellSize;
    static std::array<double,2> uv(int slot,double x,double y,double radius) {
        return {(double(slot%Columns)+0.5+0.5*x/radius)/Columns,
                (double(slot/Columns)+0.5+0.5*y/radius)/Rows};
    }
    static std::array<double,2> clip(int slot,double x,double y,double radius,bool bottomLeft) {
        const auto tex = uv(slot,x,y,radius);
        return {2*tex[0]-1,(bottomLeft ? 1.0 : -1.0)*(2*tex[1]-1)};
    }
};

// Entire contiguous map-view reservation: main, heatmaps, mask, minimap.
// Reorder only this client's views, never borrow another client's view.
template<std::size_t HeatmapPages>
inline std::array<std::uint16_t,HeatmapPages+3> mapGlobeVehicleShadowViewOrder(std::uint16_t first)
{
    std::array<std::uint16_t,HeatmapPages+3> order{};
    order[0] = std::uint16_t(first+HeatmapPages+1);
    for (std::size_t i=0;i<HeatmapPages;++i)
        order[i+1] = std::uint16_t(first+i+1);
    order[HeatmapPages+1] = first;
    order[HeatmapPages+2] = std::uint16_t(first+HeatmapPages+2);
    return order;
}

#endif
