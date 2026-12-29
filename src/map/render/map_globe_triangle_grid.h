#ifndef MAP_GLOBE_TRIANGLE_GRID_H
#define MAP_GLOBE_TRIANGLE_GRID_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <vector>

// Finds the triangles of an irregular tile surface (native DEM or adaptive
// mesh) near a position in the tile. Such a tile has up to some ten thousand
// triangles in no useful order, and overlays drape thousands of points on it.
// Only the (u, v) of the vertices matter, so moving the tile's vertices to
// another render origin keeps the grid valid.
class MapGlobeTriangleGrid
{
public:
    // position(i) returns the {u, v} of the vertex that indices[i] refers to.
    // count: indices, three per triangle.
    template <typename Position>
    void rebuild(std::size_t count, const Position &position)
    {
        const std::size_t triangles = count / 3;
        this->side = std::clamp(int(std::sqrt(double(triangles) / 2.0)), 1, MaximumSide);
        this->starts.assign(std::size_t(this->side) * std::size_t(this->side) + 1, 0);
        // Counts first, then the entries themselves, in one flat list.
        visitCells(triangles, position, [this](std::size_t cell, std::uint32_t) { ++this->starts[cell + 1]; });
        for (std::size_t cell = 1; cell < this->starts.size(); ++cell)
            this->starts[cell] += this->starts[cell - 1];
        this->entries.resize(this->starts.back());
        std::vector<std::uint32_t> next(this->starts.begin(), this->starts.end() - 1);
        visitCells(triangles, position, [this, &next](std::size_t cell, std::uint32_t first_index)
        {
            this->entries[next[cell]++] = first_index;
        });
    }

    // Calls visit(first_index) for every triangle that can contain (u, v), and
    // for some around it. ring 1 adds the neighbouring cells.
    template <typename Visit>
    void visitNear(double u, double v, int ring, const Visit &visit) const
    {
        if (this->side == 0)
            return;
        const int column = cellOf(u), row = cellOf(v);
        for (int y = std::max(0, row - ring); y <= std::min(this->side - 1, row + ring); ++y)
            for (int x = std::max(0, column - ring); x <= std::min(this->side - 1, column + ring); ++x)
            {
                const std::size_t cell = std::size_t(y) * std::size_t(this->side) + std::size_t(x);
                for (std::uint32_t entry = this->starts[cell]; entry < this->starts[cell + 1]; ++entry)
                    visit(this->entries[entry]);
            }
    }

private:
    static constexpr int MaximumSide = 96;
    // Float coordinates, and a straight triangle under the curved tile.
    static constexpr double Tolerance = 1e-4;

    int cellOf(double coordinate) const
    {
        return std::clamp(int(std::floor(coordinate * this->side)), 0, this->side - 1);
    }

    template <typename Position, typename Visit>
    void visitCells(std::size_t triangles, const Position &position, const Visit &visit) const
    {
        using Corner = std::decay_t<std::invoke_result_t<const Position &, std::size_t>>;
        for (std::size_t triangle = 0; triangle < triangles; ++triangle)
        {
            const std::size_t first = triangle * 3;
            const Corner a = position(first), b = position(first + 1), c = position(first + 2);
            const int left = cellOf(std::min({double(a.u), double(b.u), double(c.u)}) - Tolerance);
            const int right = cellOf(std::max({double(a.u), double(b.u), double(c.u)}) + Tolerance);
            const int top = cellOf(std::min({double(a.v), double(b.v), double(c.v)}) - Tolerance);
            const int bottom = cellOf(std::max({double(a.v), double(b.v), double(c.v)}) + Tolerance);
            for (int y = top; y <= bottom; ++y)
                for (int x = left; x <= right; ++x)
                    visit(std::size_t(y) * std::size_t(this->side) + std::size_t(x), std::uint32_t(first));
        }
    }

    int side = 0;
    std::vector<std::uint32_t> starts;
    std::vector<std::uint32_t> entries;
};

#endif // MAP_GLOBE_TRIANGLE_GRID_H
