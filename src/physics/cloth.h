#pragma once
#include "physics/physics_world.h"
#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace aowis::physics {
// Garment on an animated figure, simulated as a Jolt soft body in a small
// world of its own. Y is up, metres; the origin stays at the figure's feet
// and the axes do not turn with it. Whether they are right-handed does not
// matter, as long as everything handed over is in the same ones.
class Cloth final {
public:
    using Point = std::array<float, 3>;
    // Rows of a rigid or affine transform.
    using Transform = std::array<float, 12>;
    struct Vertex {
        Point position{}; // at rest
        std::array<std::uint8_t, 4> joints{};
        std::array<float, 4> weights{};
        // How far it may get away from where the joints carry it; 0 is sewn on.
        float freedom = 0;
    };
    // Part of the body the cloth cannot enter, ends at rest.
    struct Capsule {
        std::uint8_t joint = 0;
        Vector from, to;
        double radius = 0;
    };
    // Vertices at the same place are one, so seams stay closed. Throws
    // std::invalid_argument if the description is unusable.
    Cloth(std::span<const Vertex> vertices, std::span<const std::uint32_t> triangles,
          std::span<const Capsule> capsules, std::size_t joints);
    ~Cloth();
    Cloth(const Cloth &) = delete;
    Cloth &operator=(const Cloth &) = delete;
    struct Motion {
        Vector velocity;        // of the figure over the ground [m/s]
        bool grounded = true;   // the ground is at y = 0
        bool restart = false;   // placed anew: hang as at rest, no swing
    };
    // Transforms from rest to the current pose, one per joint. Returns false
    // and leaves the cloth as it was for unusable input.
    bool advance(double seconds, std::span<const Transform> joints, const Motion &motion);
    // Current places, in the order of the vertices handed over.
    void positions(std::vector<Point> &result) const;
private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
}
