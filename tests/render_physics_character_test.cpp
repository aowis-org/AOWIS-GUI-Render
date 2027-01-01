#include "physics/physics_world.h"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

using aowis::physics::CharacterGroundState;
using aowis::physics::CharacterState;
using aowis::physics::Vector;
using aowis::physics::World;

namespace {
void require(bool condition, const char *message) {
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}
void advanceSteps(World &world, int steps) {
    for (int i = 0; i < steps; ++i) require(world.advance(1.0 / 60.0), "Physics step failed");
}
CharacterState state(const World &world, World::Character character) {
    CharacterState result;
    require(world.characterState(character, result), "Character state unavailable");
    require(std::isfinite(result.feet.x) && std::isfinite(result.feet.y) && std::isfinite(result.feet.z),
            "Nonfinite position");
    require(std::isfinite(result.velocity.x) && std::isfinite(result.velocity.y) && std::isfinite(result.velocity.z),
            "Nonfinite velocity");
    return result;
}
}

int main() {
    World world;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    CharacterState invalidState;
    require(!world.characterState(0, invalidState), "Invalid character query succeeded");
    require(!world.removeCharacter(0), "Invalid character removal succeeded");
    require(!world.setCharacterVelocity(0, {}), "Invalid character command succeeded");
    require(world.addCharacter({nan, 0, 0}) == 0, "Invalid feet accepted");
    require(world.addCharacter({}, 0.0, 1.8) == 0, "Zero radius accepted");
    require(world.addCharacter({}, 0.5, 1.0) == 0, "Invalid capsule height accepted");
    require(world.addCharacter({}, 0.35, nan) == 0, "Nonfinite height accepted");

    // Same winding as DEM collision meshes, with nonzero terrain origin.
    const std::vector<Vector> vertices{{-10,0,-10},{-10,0,10},{10,0,10},{10,0,-10}};
    const std::vector<std::uint32_t> indices{0,1,2,0,2,3};
    const World::Body ground = world.addTerrainMesh({20,3,0}, vertices, indices);
    require(ground != 0, "Failed to create terrain floor");
    const World::Character character = world.addCharacter({20,6,0.6});
    require(character != 0 && character != ground, "Failed to create independent character handle");
    const World::Character second = world.addCharacter({24,3,2});
    require(second != 0 && second != character, "Second character refused");
    // Under a ceiling 1.4 m high he fits only while crouching.
    require(world.setCharacterHeight(second, 1.25), "Cannot crouch");
    const World::Body ceiling = world.addBox({24,4.9,2}, {1,0.5,1}, false);
    require(ceiling != 0 && !world.setCharacterHeight(second, 1.8), "Stood up through the ceiling");
    require(world.remove(ceiling) && world.setCharacterHeight(second, 1.8), "Cannot stand up again");
    require(!world.setCharacterHeight(second, 0.5) && !world.setCharacterHeight(ground, 1.8), "Invalid height accepted");
    require(world.removeCharacter(second), "Second character not removed");
    require(!world.remove(character) && !world.removeCharacter(ground), "Body and character handles confused");
    require(!world.setCharacterVelocity(character, {0,1,0}), "Vertical command accepted");
    require(!world.setCharacterVelocity(character, {nan,0,0}), "Nonfinite command accepted");
    require(!world.setCharacterVelocity(character, {15,0,15}), "Excessive speed accepted");
    require(!world.advance(-1) && !world.advance(nan), "Invalid time accepted");
    require(world.addBox({24,5,0}, {1,1,1}, false, nan) == 0, "Invalid rotation accepted");
    require(world.advance(0), "Zero time rejected");
    CharacterState falling = state(world, character);
    require(std::abs(falling.feet.y - 6.0) < 0.001 && falling.ground == CharacterGroundState::InAir,
            "Incorrect initial feet position or ground state");

    advanceSteps(world, 15);
    falling = state(world, character);
    require(falling.feet.y < 5.85 && falling.feet.y > 3.5 && falling.velocity.y < -1.0,
            "Character did not accelerate downwards");
    advanceSteps(world, 165);
    const CharacterState landed = state(world, character);
    std::cerr << "Landed feet y=" << landed.feet.y << '\n';
    require(landed.ground == CharacterGroundState::OnGround && std::abs(landed.feet.y - 3.0) < 0.12,
            "Character did not land on the terrain mesh");
    require(std::abs(landed.velocity.y) < 0.1, "Character did not settle");

    require(world.requestCharacterJump(character), "Grounded jump rejected");
    advanceSteps(world, 12);
    require(state(world, character).feet.y > landed.feet.y + 0.4, "Jump did not lift character");
    require(!world.requestCharacterJump(character), "Airborne jump accepted");
    advanceSteps(world, 100);
    require(state(world, character).ground == CharacterGroundState::OnGround, "Jump did not land");

    require(world.setCharacterVelocity(character, {1.6,0,0}), "Walk command rejected");
    require(world.advance(1.0 / 120.0), "Half-step failed");
    require(std::abs(state(world, character).feet.x - landed.feet.x) < 1e-5,
            "Character moved before a fixed step elapsed");
    require(world.advance(1.0 / 120.0), "Second half-step failed");
    advanceSteps(world, 59);
    const CharacterState walked = state(world, character);
    require(std::abs(walked.feet.x - landed.feet.x - 1.6) < 0.12,
            "Walking did not cover the expected distance across the mesh seam");
    require(std::abs(walked.velocity.x - 1.6) < 0.2 && walked.ground == CharacterGroundState::OnGround,
            "Walking speed or ground state incorrect");
    require(std::abs(walked.feet.z - landed.feet.z) < 0.05, "Unexpected sideways drift");
    require(world.setCharacterVelocity(character, {}), "Stop command rejected");
    advanceSteps(world, 30);
    require(std::abs(state(world, character).feet.x - walked.feet.x) < 0.05, "Character drifted after stop");

    // A tall obstacle must block running, not be climbed as a stair.
    const World::Body wall = world.addBox({24,5,0}, {0.25,2,3}, false);
    require(wall != 0, "Failed to create wall");
    require(world.setCharacterVelocity(character, {4.5,0,0}), "Run command rejected");
    advanceSteps(world, 120);
    const CharacterState blocked = state(world, character);
    std::cerr << "Blocked feet x=" << blocked.feet.x << ", y=" << blocked.feet.y << '\n';
    require(blocked.feet.x > 23.0 && blocked.feet.x < 23.52, "Character failed to stop at the wall");
    require(std::abs(blocked.feet.y - 3.0) < 0.12 && blocked.ground == CharacterGroundState::OnGround,
            "Character climbed the wall or lost floor contact");
    require(std::abs(blocked.velocity.x) < 0.1, "Reported motion through a wall");

    require(world.remove(wall), "Failed to remove wall");
    advanceSteps(world, 45);
    require(state(world, character).feet.x > 24.7, "Removed wall still blocks character");

    // A streamed-out supporting mesh must not leave the player floating.
    require(world.setCharacterVelocity(character, {}), "Stop rejected");
    require(world.remove(ground), "Failed to remove terrain");
    advanceSteps(world, 30);
    const CharacterState unsupported = state(world, character);
    require(unsupported.ground == CharacterGroundState::InAir && unsupported.feet.y < 2.4,
            "Removed terrain still supports character");

    require(world.removeCharacter(character), "Character removal failed");
    require(!world.characterState(character, invalidState) && !world.removeCharacter(character) &&
            !world.setCharacterVelocity(character, {}), "Removed character still accessible");
    const World::Character replacement = world.addCharacter({20,6,0});
    require(replacement != 0 && replacement != character, "Character handle reused or recreation failed");
    require(state(world, replacement).velocity.x == 0.0, "New character inherited old velocity");
    // A parked vehicle has a narrow rigid hull, with its suspension-cast
    // wheels and mudguards exposed as character-only obstacle geometry.
    World vehicleWorld;
    require(vehicleWorld.addBox({0,-0.5,0},{10,0.5,10},false) != 0, "Vehicle floor missing");
    aowis::physics::VehicleCollisionShape vehicleShape;
    vehicleShape.chassisCenter = {0,0.25,0};
    vehicleShape.chassisHalfExtent = {0.6,0.75,1.8};
    vehicleShape.wheels = {{{{-0.9,-0.3,-1.3},0.7,0.35},
                            {{0.9,-0.3,-1.3},0.7,0.35},
                            {{-0.9,-0.3,1.3},0.7,0.35},
                            {{0.9,-0.3,1.3},0.7,0.35}}};
    vehicleShape.characterBoxes = {{{0.95,0.5,0},{0.24,0.025,0.34},0},
                                   {{-0.95,0.5,0},{0.24,0.025,0.34},0}};
    aowis::physics::BodyState initial;
    initial.center = {0,2,0};
    const auto vehicle = vehicleWorld.addDynamicVehicleBody(vehicleShape,initial,1500);
    require(vehicle != 0, "Vehicle with character proxies failed to spawn");
    advanceSteps(vehicleWorld,300);
    aowis::physics::BodyState parked;
    require(vehicleWorld.bodyState(vehicle,parked), "Missing parked vehicle pose");
    aowis::physics::VehicleWheelStates wheelStates;
    require(vehicleWorld.vehicleWheelStates(vehicle,wheelStates), "Wheel state missing");
    for (const auto &wheel : wheelStates)
        require(wheel.grounded, "Character-only proxy interfered with suspension contacts");
    require(std::abs(parked.center.y - 1.0) < 0.12, "Character proxies changed ride height");

    // Capsule must stop at the outboard wheel, well outside the narrow
    // hull. Camera casts intentionally ignore these extra character proxies.
    const auto walker = vehicleWorld.addCharacter({3,0,-1.3});
    require(walker != 0, "Vehicle test walker creation failed");
    require(vehicleWorld.setCharacterVelocity(walker,{-2,0,0}), "Vehicle approach rejected");
    advanceSteps(vehicleWorld,100);
    const auto tireBlocked = state(vehicleWorld,walker);
    require(tireBlocked.feet.x > 1.43 && tireBlocked.feet.x < 1.87,
            "Capsule did not stop at tire sidewall");
    require(vehicleWorld.cameraCastFraction({3,0.8,-1.3},{0.85,0.8,-1.3},0.1,vehicle) > 0.99,
            "Character-only proxy obstructed a chase camera cast");
    require(vehicleWorld.removeCharacter(walker), "Vehicle test walker removal failed");

    // The mudguard in the gap between the wheels must support a capsule
    // even outside the chassis and outside both tire envelopes.
    const auto onFender = vehicleWorld.addCharacter({0.96,3,0},0.20,1.8);
    require(onFender != 0, "Mudguard test walker creation failed");
    advanceSteps(vehicleWorld,150);
    const auto supported = state(vehicleWorld,onFender);
    require(supported.ground == CharacterGroundState::OnGround &&
            std::abs(supported.feet.y-(parked.center.y+0.525)) < 0.15,
            "Mudguard did not support the capsule");

    // Despawning a chassis must remove its invisible proxies too.
    require(vehicleWorld.remove(vehicle), "Vehicle despawn failed");
    advanceSteps(vehicleWorld,120);
    const auto afterRemoval = state(vehicleWorld,onFender);
    require(std::abs(afterRemoval.feet.y) < 0.12 && afterRemoval.ground == CharacterGroundState::OnGround,
            "Removed vehicle left a floating mudguard collider");
    require(vehicleWorld.removeCharacter(onFender), "Mudguard walker removal failed");
    const auto clear = vehicleWorld.addCharacter({3,0,-1.3});
    require(clear != 0 && vehicleWorld.setCharacterVelocity(clear,{-2,0,0}), "Clear path test setup failed");
    advanceSteps(vehicleWorld,100);
    require(state(vehicleWorld,clear).feet.x < 0, "Removed wheel still obstructed the capsule");

    // Two who were put closer together than their capsules are wide.
    World closeWorld;
    require(closeWorld.addBox({0,-0.5,0},{50,0.5,50},false) != 0, "Close ground failed");
    const World::Character near = closeWorld.addCharacter({0,0,0});
    const World::Character beside = closeWorld.addCharacter({0.35,0,0});
    require(near != 0 && beside != 0, "Close setup failed");
    advanceSteps(closeWorld,60);
    require(std::abs(state(closeWorld,near).feet.x) < 0.005 && std::abs(state(closeWorld,beside).feet.x - 0.35) < 0.005,
            "Standing close pushes apart");
    require(closeWorld.setCharacterVelocity(near,{1.6,0,0}), "Close walk failed");
    advanceSteps(closeWorld,60);
    require(std::abs(state(closeWorld,near).feet.x) < 0.005, "Walks through or is thrown back");
    double farthestStep = 0;
    require(closeWorld.setCharacterVelocity(near,{0,0,1.6}), "Close walk failed");
    for (int i = 0; i < 60; ++i) {
        const double before = state(closeWorld,near).feet.z, side = state(closeWorld,near).feet.x;
        advanceSteps(closeWorld,1);
        farthestStep = std::max(farthestStep, std::hypot(state(closeWorld,near).feet.z - before, state(closeWorld,near).feet.x - side));
    }
    require(state(closeWorld,near).feet.z > 1.4 && farthestStep < 0.04, "Cannot step aside calmly");
    for (int i = 0; i < 120; ++i) {
        const Vector from = state(closeWorld,near).feet, to = state(closeWorld,beside).feet;
        const double distance = std::hypot(to.x - from.x, to.z - from.z);
        require(distance > 0.68, "No longer solid after parting");
        require(closeWorld.setCharacterVelocity(near,{1.6 * (to.x - from.x) / distance,0,1.6 * (to.z - from.z) / distance}), "Close walk failed");
        advanceSteps(closeWorld,1);
    }

    // Shown evenly at frame rates that do not match the simulation's.
    World evenWorld;
    require(evenWorld.addBox({0,-0.5,0},{200,0.5,200},false) != 0, "Even walk ground failed");
    const World::Character runner = evenWorld.addCharacter({0,0,0});
    require(runner != 0 && evenWorld.setCharacterVelocity(runner,{7,0,0}), "Even walk setup failed");
    for (double rate : {144.0, 100.0, 45.0}) {
        for (int i = 0; i < 30; ++i) require(evenWorld.advance(1.0 / rate), "Even walk step failed");
        CharacterState before = state(evenWorld,runner);
        for (int i = 0; i < 60; ++i) {
            require(evenWorld.advance(1.0 / rate), "Even walk step failed");
            const CharacterState now = state(evenWorld,runner);
            require(std::abs(now.shownFeet.x - before.shownFeet.x - 7.0 / rate) < 0.002, "Shown runner moves unevenly");
            require(now.feet.x - now.shownFeet.x > -1e-6 && now.feet.x - now.shownFeet.x < 7.0 / 60.0 + 1e-3,
                    "Shown runner is not between the last two steps");
            before = now;
        }
    }

    return EXIT_SUCCESS;
}
