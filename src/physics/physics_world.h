#pragma once
#include "physics/vehicle_skid_steer.h"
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
// Z/backwards coordinates. Each wheel centre describes its nominal ride
// position; the suspension runs along -Y and the wheel axle along X.
struct WheelCollisionShape {
    Vector center;
    double radius = 0;
    double halfWidth = 0;
};
// Provisional radius-scaled tire compliance, shared with the spawn and
// collision-footprint calculations. The supplied radius must be positive.
struct WheelSuspensionGeometry {
    double minLength;
    double maxLength;
    double nominalLength;
};
inline WheelSuspensionGeometry vehicleWheelSuspension(double radius, bool buggy = false) {
    if (buggy) {
        // Long travel, about 17 cm up and 25 cm down from the ride height. The
        // springs carry the standing buggy exactly at that height.
        return {.10 * radius, 1.20 * radius, .55 * radius};
    }
    const double minLength = 0.10 * radius;
    const double maxLength = 0.32 * radius;
    return {minLength, maxLength, maxLength - 0.22 * (maxLength - minLength)};
}
// Chassis-fixed detail box. Pitch is about the local +X axis.
// Character-only for SHERP/motorcycle; rigid compound component for buggy.
struct VehicleCharacterBox {
    Vector center;
    Vector halfExtent;
    double pitchRadians = 0;
};
struct VehicleCollisionShape {
    Vector chassisCenter;
    Vector chassisHalfExtent;
    // Front-left, front-right, rear-left, rear-right. Each side is driven
    // together by the skid-steer transmission.
    std::array<WheelCollisionShape, 4> wheels{};
    std::vector<VehicleCharacterBox> characterBoxes;
    // Motorcycle uses slot 0 (front) and slot 1 (rear); slots 2/3 are unused.
    bool motorcycle = false;
    bool buggy = false;
    std::size_t wheelCount() const { return this->motorcycle ? 2 : 4; }
};
// Read-only state of the most recent vehicle simulation step. Lengths
// measure from each wheel's suspension attachment point to its centre.
struct VehicleWheelState {
    double suspensionLength = 0;
    double rotationAngle = 0;
    double angularVelocity = 0;
    bool grounded = false;
    double steerAngle = 0.0;
};
using VehicleWheelStates = std::array<VehicleWheelState, 4>;
// Driver request, the lever positions the virtual driver chose for it, and
// the resulting tread speeds (m/s, positive forwards) for diagnostics.
struct VehicleDriveState {
    VehicleDriverInput requested;
    VehicleLevers levers;
    bool parked = true;
    double drivelineMps = 0;
    double leftMps = 0;
    double rightMps = 0;
};
enum class CharacterGroundState { OnGround, OnSteepGround, NotSupported, InAir };
struct CharacterState {
    Vector feet;
    // Between the last two steps, as far as the time given to advance() has got:
    // moves evenly at any frame rate, up to one step (1/60 s) behind feet. For
    // drawing the figure and the camera; feet is what the simulation has.
    Vector shownFeet;
    // Actual displacement per simulated second, including vertical movement.
    Vector velocity;
    CharacterGroundState ground = CharacterGroundState::InAir;
    // Of what it stands on, straight up in the air.
    Vector groundNormal{0, 1, 0};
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
    // A solid chassis with four (SHERP) or two (motorcycle) independently
    // cast wheel/suspension constraints, parked with brakes applied. Preserves the supplied
    // shape origin. Character-only wheel and fender proxies follow the
    // simulated pose without participating in rigid contacts or suspension casts.
    // Optional previous wheel snapshots restore spin phase only, not contact
    // state, angular velocity or the drive command.
    Body addDynamicVehicleBody(const VehicleCollisionShape &shape, const BodyState &initial, double massKg,
                               const VehicleWheelStates *previousWheels = nullptr);
    bool bodyState(Body body, BodyState &result) const;
    // Returns false for a non-vehicle or removed body. Contact is a snapshot
    // of the last physics step, not a new collision query.
    bool vehicleWheelStates(Body body, VehicleWheelStates &result) const;
    // Driver request, held until replaced and carried out by a virtual
    // driver on the fixed step. Releasing everything coasts to a stop and
    // then holds; a parked vehicle stays parked until it gets a nonzero
    // request. Invalid input leaves the previous request unchanged.
    bool setVehicleDriveInput(Body body, VehicleDriverInput input);
    // Skid-steer lever diagnostics are only applicable to SHERP.
    bool vehicleDriveState(Body body, VehicleDriveState &result) const;
    // Pulls the handbrake of a vehicle nobody sits in. It stays on, also
    // while the vehicle is still rolling, until the next nonzero request.
    bool parkVehicle(Body body);
    // The same for every vehicle at once (on an input/coverage/session interruption).
    void parkVehicles();
    // Static triangle mesh, local metres relative to origin; winding faces the collidable side.
    Body addTerrainMesh(Vector origin, const std::vector<Vector> &vertices,
                        const std::vector<std::uint32_t> &indices);
    bool remove(Body body);
    bool position(Body body, Vector &result) const;
    // Fraction of a swept sphere's path before the first solid obstacle.
    // One means clear; zero means blocked or invalid input.
    // Without terrain only boxes and vehicles count.
    double cameraCastFraction(Vector start, Vector end, double radius, Body ignored = 0, bool terrain = true) const;
    // Virtual walking characters, at most 16. They are solid to each other.
    // Feet are the bottom of the upright capsule (not its center or the camera);
    // height is total height. Returns 0 on invalid dimensions or position.
    Character addCharacter(Vector feet, double radius_m = 0.35, double height_m = 1.8);
    bool removeCharacter(Character character);
    // Horizontal world-space velocity in m/s; gravity is integrated internally.
    // Rejects nonzero Y, nonfinite values and speeds above 20 m/s.
    bool setCharacterVelocity(Character character, Vector horizontal_mps);
    // Crouch or stand up, feet in place. False if there is no room to grow
    // (the height stays) or for invalid heights.
    bool setCharacterHeight(Character character, double height_m);
    // Queue one grounded jump for the next fixed step.
    bool requestCharacterJump(Character character);
    bool characterState(Character character, CharacterState &result) const;
    // Advances at 60 Hz, with at most eight steps per call. Excess time is dropped.
    bool advance(double seconds);
private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
}
