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
    require(world.addCharacter({20,6,1}) == 0, "Second character unexpectedly accepted");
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
    return EXIT_SUCCESS;
}
