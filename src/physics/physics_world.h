#pragma once
#include <memory>
#include <cstdint>
#include <vector>

namespace aowis::physics {
// Local metric coordinates, Y up. Handles are scoped to one world.
struct Vector { double x = 0, y = 0, z = 0; };
class World final {
public:
    using Body = std::uint64_t;
    World();
    ~World();
    World(const World &) = delete;
    World &operator=(const World &) = delete;
    Body addBox(Vector center, Vector halfExtent, bool dynamic);
    // Static triangle mesh, local metres relative to origin; winding faces the collidable side.
    Body addTerrainMesh(Vector origin, const std::vector<Vector> &vertices,
                        const std::vector<std::uint32_t> &indices);
    bool remove(Body body);
    bool position(Body body, Vector &result) const;
    // Advances at 60 Hz, with at most eight steps per call. Excess time is dropped.
    bool advance(double seconds);
private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
}
