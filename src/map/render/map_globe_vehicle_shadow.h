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
        const std::optional<Vector> sun = unit(towardSun);
        const std::optional<Vector> zenith = unit(vertical);
        if (!sun || !zenith || dot(*sun,*zenith) < 0.1) return std::nullopt;
        std::optional<Vector> right = unit(cross(*zenith,*sun));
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

// Cell layout is expressed in texture UV coordinates, not in framebuffer
// row coordinates. The caster clip matrix uses the same mapping with an
// origin flip on renderers whose render-target textures start at the top.
struct MapGlobeVehicleShadowAtlas
{
    static constexpr int Columns = 4;
    static constexpr int Rows = 2;
    static constexpr int Slots = Columns*Rows;
    // Desktop: four times the original linear resolution. A mobile or
    // limited device can use the same normalized atlas layout at lower cost.
    static constexpr int CellSize = 1024;
    static constexpr int MinCellSize = 256;
    static int chooseCellSize(int maxTextureSize, int preferred = CellSize) {
        for (int size = CellSize; size >= MinCellSize; size /= 2)
            if (size <= preferred && Columns * size <= maxTextureSize &&
                Rows * size <= maxTextureSize)
                return size;
        return 0;
    }
    static constexpr int Width = Columns*CellSize;
    static constexpr int Height = Rows*CellSize;
    static std::array<double,2> uv(int slot,double x,double y,double radius) {
        return {(double(slot%Columns)+0.5+0.5*x/radius)/Columns,
                (double(slot/Columns)+0.5+0.5*y/radius)/Rows};
    }
    static std::array<double,2> clip(int slot,double x,double y,double radius,bool bottomLeft) {
        const std::array<double, 2> tex = uv(slot,x,y,radius);
        return {2*tex[0]-1,(bottomLeft ? 1.0 : -1.0)*(2*tex[1]-1)};
    }
};

// Shader parameters in metres relative to a shared nearby caster anchor.
// The anchor itself is relative to the sticky terrain origin. ECEF origin
// subtraction is performed in double BEFORE the values are narrowed.
struct MapGlobeVehicleShadowSampling
{
    using Vector = aowis::physics::Vector;
    using Atlas = MapGlobeVehicleShadowAtlas;
    static constexpr int VectorsPerCaster = 4;
    static constexpr int VectorCount = Atlas::Slots*VectorsPerCaster;
    // xyz: anchor relative to the terrain origin; w: populated caster count.
    std::array<float,4> anchor_count{};
    std::array<std::array<float,4>,VectorCount> casters{};

    int count() const { return static_cast<int>(this->anchor_count[3]); }
    void setAnchor(Vector relative) {
        this->anchor_count = {float(relative.x),float(relative.y),float(relative.z),0};
    }
    bool append(Vector relative, const MapGlobeVehicleShadowFrame &light,
                double radius, double nearSun, double farSun, int cellSize = Atlas::CellSize) {
        const int slot = count();
        if (slot < 0 || slot >= Atlas::Slots || !(radius > 0) || !(nearSun > farSun) ||
            !std::isfinite(radius) || !std::isfinite(nearSun) || !std::isfinite(farSun) ||
            cellSize < Atlas::MinCellSize || cellSize > Atlas::CellSize)
            return false;
        const int base = slot*VectorsPerCaster;
        this->casters[base] = {float(relative.x),float(relative.y),float(relative.z),float(radius)};
        this->casters[base+1] = {float(light.right.x),float(light.right.y),float(light.right.z),float(nearSun)};
        this->casters[base+2] = {float(light.up.x),float(light.up.y),float(light.up.z),float(farSun)};
        this->casters[base+3] = {float(light.sun.x),float(light.sun.y),float(light.sun.z),1.0f/float(cellSize)};
        this->anchor_count[3] = float(slot+1);
        return true;
    }

    // CPU reference of the fragment shader mapping for regression tests.
    std::optional<std::array<double,2>> sampleUv(int slot, Vector position) const {
        if (slot < 0 || slot >= count()) return std::nullopt;
        const int base = slot*VectorsPerCaster;
        const std::array<float,4> &o = this->casters[base];
        const std::array<float,4> &r = this->casters[base+1];
        const std::array<float,4> &u = this->casters[base+2];
        const std::array<float,4> &s = this->casters[base+3];
        const Vector v{position.x-this->anchor_count[0]-o[0],
                       position.y-this->anchor_count[1]-o[1],
                       position.z-this->anchor_count[2]-o[2]};
        const double x = v.x*r[0]+v.y*r[1]+v.z*r[2];
        const double y = v.x*u[0]+v.y*u[1]+v.z*u[2];
        const double z = v.x*s[0]+v.y*s[1]+v.z*s[2];
        if (std::abs(x)>o[3] || std::abs(y)>o[3] || z>r[3] || z<u[3])
            return std::nullopt;
        return Atlas::uv(slot,x,y,o[3]);
    }
};

// Entire contiguous map-view reservation: main, heatmaps, mask, minimap.
// Reorder only this client's views, never borrow another client's view.
template<std::size_t HeatmapPages>
inline std::array<std::uint16_t,HeatmapPages+6> mapGlobeVehicleShadowViewOrder(std::uint16_t first)
{
    std::array<std::uint16_t,HeatmapPages+6> order{};
    order[0] = std::uint16_t(first+HeatmapPages+1);
    for (std::size_t i=0;i<HeatmapPages;++i)
        order[i+1] = std::uint16_t(first+i+1);
    // Depth and ambient occlusion, then the map, which uses all of them.
    order[HeatmapPages+1] = std::uint16_t(first+HeatmapPages+3);
    order[HeatmapPages+2] = std::uint16_t(first+HeatmapPages+4);
    // The scene, where it is not drawn into the map directly.
    order[HeatmapPages+3] = std::uint16_t(first+HeatmapPages+5);
    order[HeatmapPages+4] = first;
    order[HeatmapPages+5] = std::uint16_t(first+HeatmapPages+2);
    return order;
}

#endif
