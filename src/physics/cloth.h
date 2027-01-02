#pragma once
#include "physics/physics_world.h"
#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace aowis::physics {
// Loose cloth or fibres on an animated figure, simulated as a Jolt soft body in a small
// world of its own. Y is up, metres; the origin stays at the figure's feet
// and the axes do not turn with it. Whether they are right-handed does not
// matter, as long as everything handed over is in the same ones.
class Cloth final {
public:
    using Point = std::array<float, 3>;
    // Rows of a rigid or affine transform.
    using Transform = std::array<float, 12>;
    struct Vertex {
        Point position{}; // at rest, which also is the size of the fabric
        std::array<std::uint8_t, 4> joints{};
        std::array<float, 4> weights{};
        // How far it may get away from where the joints carry it; 0 is fixed.
        float freedom = 0;
        // 0: folds as the material says; 1: limp, folds and creases freely.
        float softness = 0;
        // Share of the pull back to where the joints carry it: 1 as the material says.
        float hold = 1;
        // Where the joints carry it from instead, for instance gathered around the legs.
        std::optional<Point> carried;
    };
    // Part of the body the cloth cannot enter, ends at rest.
    struct Capsule {
        std::uint8_t joint = 0;
        Vector from, to;
        double radius = 0;
    };
    struct Material {
        double mass_kg = 1.4;
        // The smaller, the more it resists folding.
        float bend_compliance = 1.0e-4f;
        // Pull back into the shape at rest [1/s2]; `spread` is added to cloth
        // where it sinks in towards the body, so a wide cut stays wide.
        float shape_rate = 6.0f;
        float spread_rate = 45.0f;
        // Share of the air rushing past it feels, and how fast it follows [1/s].
        float air_share = 0.6f;
        float air_rate = 2.4f;
        // Instead of air_rate and shape_rate while the figure stands, so that
        // breathing and shifting the weight hardly stir it.
        float still_air_rate = 2.4f;
        float still_shape_rate = 6.0f;
        float damping = 0.6f;
        float thickness_m = 0.008f;
    };
    // Vertices at the same place are one, so seams stay closed. Throws
    // std::invalid_argument if the description is unusable.
    Cloth(std::span<const Vertex> vertices, std::span<const std::uint32_t> triangles,
          std::span<const Capsule> capsules, std::size_t joints, const Material &material);
    Cloth(std::span<const Vertex> vertices, std::span<const std::uint32_t> triangles,
          std::span<const Capsule> capsules, std::size_t joints)
        : Cloth(vertices, triangles, capsules, joints, Material()) {}
    // Fibres instead of a surface: vertices from root to tip, one strand
    // after the other; lengths gives the number of each.
    static std::unique_ptr<Cloth> fibres(std::span<const Vertex> vertices, std::span<const std::uint32_t> lengths,
                                         std::span<const Capsule> capsules, std::size_t joints, const Material &material);
    ~Cloth();
    Cloth(const Cloth &) = delete;
    Cloth &operator=(const Cloth &) = delete;
    // Something solid that does not move with the joints, such as a seat.
    struct Support {
        Transform place{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0}; // rigid
        Point half{};
    };
    // Part of somebody else, close by.
    struct Obstacle {
        Point from{}, to{}; // ends of a capsule
        float radius = 0;
        // Only what is below this height at rest gives way: the figure's own hands
        // push only the lower part of its cloth.
        float below = 1.0e9f;
        // One-sided contact: particles are resolved in this direction (unit vector) only.
        // 0: nearest side. Not with Motion::around.
        Point towards{};
    };
    // Cloth of another figure that stands at foot. Where both overlap, they are pushed
    // apart half-way.
    struct Hanging {
        Point foot{};
        std::span<const float> widths; // as widths()
    };
    struct Motion {
        Vector velocity;        // of the figure over the ground [m/s]
        // How fast it turns about the vertical through the origin, from +z to +x [rad/s].
        double turning = 0;
        bool grounded = true;
        // The ground: a point on it and the unit vector away from it.
        Point ground{0.0f, 0.0f, 0.0f};
        Point upwards{0.0f, 1.0f, 0.0f};
        // 0 to 1: bent legs push hard against it. It may go farther from where
        // the joints carry it, is pulled back less and takes smaller steps.
        double crouch = 0;
        // How far it may get away from where the joints carry it, times its freedom.
        double reach = 1;
        std::span<const Support> supports;
        std::span<const Obstacle> obstacles;
        std::span<const Hanging> others;
        // It hangs round a figure that stands upright at the origin: what comes near
        // pushes it inwards and never gets inside. Otherwise it gives way to any side.
        bool around = false;
        // Skinning targets below this height at rest are kept out of the capsules and above the
        // ground plane. 0: off.
        float shell_top = 0.0f;
        bool restart = false;   // placed anew: hang as at rest, no swing
    };
    // Transforms from rest to the current pose, one per joint. Returns false
    // and leaves the cloth as it was for unusable input.
    bool advance(double seconds, std::span<const Transform> joints, const Motion &motion);
    // Goes on from where another one is that was made of the same vertices.
    void follow(const Cloth &other);
    // Axes and origin are others from now on, by this rigid transform: the
    // figure and the cloth go over to them without noticing.
    void changeAxes(const Transform &to);
    // How far it reaches from the vertical axis at rest, every WidthsEveryM from the ground up.
    static constexpr float WidthsEveryM = 0.05f;
    const std::vector<float> &widths() const;
    // Current places, in the order of the vertices handed over.
    void positions(std::vector<Point> &result) const;
private:
    Cloth(std::span<const Vertex> vertices, std::span<const std::uint32_t> triangles, std::span<const std::uint32_t> lengths,
          std::span<const Capsule> capsules, std::size_t joints, const Material &material);
    struct Impl;
    std::unique_ptr<Impl> impl;
};
}
