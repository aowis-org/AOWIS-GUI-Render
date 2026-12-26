#pragma once
#include <array>
#include <memory>
#include <cstdint>
#include <vector>

namespace aowis::physics {
// Local metric coordinates, Y up. Handles are scoped to one world.
struct Vector { double x = 0, y = 0, z = 0; };
// A rigid transform in world coordinates. center is the shape origin, not
// necessarily the center of mass. Axes form an orthonormal right-handed
// basis; velocities are center-of-mass m/s and world-space radians/s.
struct BodyState {
    Vector center;
    Vector axisX{1,0,0}, axisY{0,1,0}, axisZ{0,0,1};
    Vector linearVelocity, angularVelocity;
};
// All part positions are relative to the body origin, in X/right, Y/up,
// Z/backwards coordinates. Cylinders have their axle parallel to X.
struct WheelCollisionShape {
    Vector center;
    double radius = 0;
    double halfWidth = 0;
};
struct VehicleCollisionShape {
    Vector chassisCenter;
    Vector chassisHalfExtent;
    std::array<WheelCollisionShape, 4> wheels{};
};
enum class CharacterGroundState { OnGround, OnSteepGround, NotSupported, InAir };
struct CharacterState {
    Vector feet;
    // Actual displacement per simulated second, including vertical movement.
    Vector velocity;
    CharacterGroundState ground = CharacterGroundState::InAir;
};

class World final {
public:
    using Body = std::uint64_t;
    using Character = std::uint64_t;
    World();
    ~World();
    World(const World &) = delete;
    World &operator=(const World &) = delete;
    // Y-axis rotation in right-handed local physics coordinates (radians).
    Body addBox(Vector center, Vector halfExtent, bool dynamic, double yawRadians = 0.0);
    // A dynamic box with an explicit initial pose, velocities and mass.
    Body addDynamicBox(Vector halfExtent, const BodyState &initial, double massKg);
    // A single rigid compound: a chassis box and four fixed tire cylinders.
    // The part layout does not change the supplied body origin.
    Body addDynamicVehicleBody(const VehicleCollisionShape &shape, const BodyState &initial, double massKg);
    bool bodyState(Body body, BodyState &result) const;
    // Static triangle mesh, local metres relative to origin; winding faces the collidable side.
    Body addTerrainMesh(Vector origin, const std::vector<Vector> &vertices,
                        const std::vector<std::uint32_t> &indices);
    bool remove(Body body);
    bool position(Body body, Vector &result) const;
    // One virtual walking character per world. Feet are the bottom of the
    // upright capsule (not its center or the camera); height is total height.
    // Returns 0 on invalid dimensions, position or an already active character.
    Character addCharacter(Vector feet, double radius_m = 0.35, double height_m = 1.8);
    bool removeCharacter(Character character);
    // Horizontal world-space velocity in m/s; gravity is integrated internally.
    // Rejects nonzero Y, nonfinite values and speeds above 20 m/s.
    bool setCharacterVelocity(Character character, Vector horizontal_mps);
    bool characterState(Character character, CharacterState &result) const;
    // Advances at 60 Hz, with at most eight steps per call. Excess time is dropped.
    bool advance(double seconds);
private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
}
