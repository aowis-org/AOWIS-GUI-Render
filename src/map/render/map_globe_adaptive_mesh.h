#ifndef MAP_GLOBE_ADAPTIVE_MESH_H
#define MAP_GLOBE_ADAPTIVE_MESH_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <span>
#include <vector>
#include <utility>

// CPU-only adaptive quadtree triangulation of an existing regular globe grid.
// Every leaf keeps every perimeter sample. This deliberately trades a few
// extra triangles for exact edge compatibility, even with unbalanced leaves
// and neighbouring regular tiles. Indices address the unchanged vertex grid.
namespace MapGlobeAdaptiveMesh
{
struct Point
{
    double x = 0.0, y = 0.0, z = 0.0;
};

inline Point mix(Point a, Point b, double t)
{
    return {a.x + (b.x-a.x)*t, a.y + (b.y-a.y)*t, a.z + (b.z-a.z)*t};
}

inline double distance(Point a, Point b)
{
    return std::hypot(a.x-b.x, a.y-b.y, a.z-b.z);
}

struct Result
{
    std::vector<std::uint16_t> indices;
    double maximum_error_m = 0.0;
    int adaptive_leaves = 0;
    int regular_cells = 0;
    bool valid = false;
};

namespace Detail
{
struct GridPoint { int x; int y; };

class Builder
{
public:
    Builder(int cells, std::span<const Point> positions, double tolerance)
        : cells(cells), positions(positions), tolerance(tolerance) {}

    Result run()
    {
        this->result.indices.reserve(std::size_t(this->cells)*this->cells*6);
        this->visit(0, 0, this->cells);
        this->result.valid = true;
        return std::move(this->result);
    }

private:
    std::uint16_t index(int x, int y) const
    {
        return std::uint16_t(y*(this->cells+1)+x);
    }
    Point point(int x, int y) const { return this->positions[this->index(x,y)]; }
    Point point(GridPoint p) const { return this->point(p.x,p.y); }

    // Exact reference surface in the common grid parameter domain. Same
    // NW-SW-NE / NE-SW-SE topology as mapGlobeTileIndices().
    Point reference(double x, double y) const
    {
        const int ix = std::clamp(int(std::floor(x)),0,this->cells-1);
        const int iy = std::clamp(int(std::floor(y)),0,this->cells-1);
        const double u = std::clamp(x-ix,0.0,1.0), v = std::clamp(y-iy,0.0,1.0);
        const Point a = this->point(ix,iy), b = this->point(ix+1,iy);
        const Point c = this->point(ix,iy+1), d = this->point(ix+1,iy+1);
        if (u+v <= 1.0)
            return {a.x+(b.x-a.x)*u+(c.x-a.x)*v,
                    a.y+(b.y-a.y)*u+(c.y-a.y)*v,
                    a.z+(b.z-a.z)*u+(c.z-a.z)*v};
        return {d.x+(c.x-d.x)*(1-u)+(b.x-d.x)*(1-v),
                d.y+(c.y-d.y)*(1-u)+(b.y-d.y)*(1-v),
                d.z+(c.z-d.z)*(1-u)+(b.z-d.z)*(1-v)};
    }

    // Perimeter order is NW -> SW -> SE -> NE, matching the regular winding.
    static GridPoint perimeter(int x, int y, int s, int i)
    {
        if (i < s) return {x,y+i};
        if (i < 2*s) return {x+i-s,y+s};
        if (i < 3*s) return {x+s,y+3*s-i};
        return {x+4*s-i,y};
    }

    // Evaluate a candidate fan at a grid point: project the centre ray to
    // the square perimeter, then interpolate its two adjacent edge samples.
    Point fanAt(int x, int y, int s, int gx, int gy) const
    {
        const int cx = x+s/2, cy = y+s/2;
        const int dx = gx-cx, dy = gy-cy;
        const int radius = std::max(std::abs(dx),std::abs(dy));
        const Point centre = this->point(cx,cy);
        if (radius == 0) return centre;
        const double t = double(radius)/(s/2);
        const double bx = std::clamp(cx+dx/t,double(x),double(x+s));
        const double by = std::clamp(cy+dy/t,double(y),double(y+s));
        Point edge;
        if (std::abs(dx) >= std::abs(dy))
        {
            const int ex = dx < 0 ? x : x+s;
            const int iy = std::min(int(std::floor(by)),y+s-1);
            edge = mix(this->point(ex,iy),this->point(ex,iy+1),by-iy);
        }
        else
        {
            const int ey = dy < 0 ? y : y+s;
            const int ix = std::min(int(std::floor(bx)),x+s-1);
            edge = mix(this->point(ix,ey),this->point(ix+1,ey),bx-ix);
        }
        return mix(centre,edge,t);
    }

    // In exact arithmetic the maximum norm of the piecewise-affine
    // difference occurs at a vertex of the overlay of both triangulations.
    // Those vertices are reference grid samples, fan vertices (also grid
    // samples), and intersections of fan spokes with x=k, y=k, x+y=k
    // reference edges. Check all three families, not just DEM samples.
    // Returns early on rejection; accepted leaves retain the measured maximum.
    double fanError(int x, int y, int s) const
    {
        double error = 0.0;
        for (int gy=y+1; gy<y+s; ++gy)
            for (int gx=x+1; gx<x+s; ++gx)
            {
                error = std::max(error,distance(this->point(gx,gy),this->fanAt(x,y,s,gx,gy)));
                if (error > this->tolerance) return error;
            }
        const GridPoint centre{x+s/2,y+s/2};
        const Point a = this->point(centre);
        for (int i=0; i<4*s; ++i)
        {
            const GridPoint edge = perimeter(x,y,s,i);
            const Point b = this->point(edge);
            const int from[3] = {centre.x,centre.y,centre.x+centre.y};
            const int to[3] = {edge.x,edge.y,edge.x+edge.y};
            for (int axis=0; axis<3; ++axis)
            {
                for (int k=std::min(from[axis],to[axis])+1; k<std::max(from[axis],to[axis]); ++k)
                {
                    const double t = double(k-from[axis])/(to[axis]-from[axis]);
                    const double gx = centre.x+(edge.x-centre.x)*t;
                    const double gy = centre.y+(edge.y-centre.y)*t;
                    error = std::max(error,distance(mix(a,b,t),this->reference(gx,gy)));
                    if (error > this->tolerance) return error;
                }
            }
        }
        return error;
    }

    void triangle(GridPoint a, GridPoint b, GridPoint c)
    {
        this->result.indices.push_back(this->index(a.x,a.y));
        this->result.indices.push_back(this->index(b.x,b.y));
        this->result.indices.push_back(this->index(c.x,c.y));
    }
    void regular(int x, int y, int s)
    {
        for (int gy=y; gy<y+s; ++gy)
            for (int gx=x; gx<x+s; ++gx)
            {
                this->triangle({gx,gy},{gx,gy+1},{gx+1,gy});
                this->triangle({gx+1,gy},{gx,gy+1},{gx+1,gy+1});
                ++this->result.regular_cells;
            }
    }
    void visit(int x, int y, int s)
    {
        // A 2x2 fan would save no triangles. Keep the reference diagonal.
        if (s <= 2 || this->tolerance == 0.0)
        {
            this->regular(x,y,s);
            return;
        }
        const double error = this->fanError(x,y,s);
        if (error <= this->tolerance)
        {
            const GridPoint centre{x+s/2,y+s/2};
            for (int i=0; i<4*s; ++i)
                this->triangle(centre,perimeter(x,y,s,i),perimeter(x,y,s,(i+1)%(4*s)));
            this->result.maximum_error_m = std::max(this->result.maximum_error_m,error);
            ++this->result.adaptive_leaves;
            return;
        }
        const int half = s/2;
        this->visit(x,y,half);
        this->visit(x+half,y,half);
        this->visit(x,y+half,half);
        this->visit(x+half,y+half,half);
    }

    int cells;
    std::span<const Point> positions;
    double tolerance;
    Result result;
};
}

// Only power-of-two grids of 1..64 cells are supported (current globe ABI).
// Positions must be finite and in metres, preferably relative to a local
// origin. Error is relative to the EXISTING triangulated grid, not native
// DEM accuracy or screen-space error. No skirts are generated here; all
// original perimeter vertices remain available for the existing skirts.
inline Result build(int cells, std::span<const Point> positions, double tolerance_m)
{
    if (cells < 1 || cells > 64 || (cells & (cells-1)) != 0
        || positions.size() != std::size_t(cells+1)*(cells+1)
        || !std::isfinite(tolerance_m) || tolerance_m < 0.0)
        return {};
    for (const Point &p : positions)
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return {};
    return Detail::Builder(cells,positions,tolerance_m).run();
}
}
#endif
