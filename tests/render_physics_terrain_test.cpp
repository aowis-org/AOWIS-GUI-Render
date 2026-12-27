#include "physics/physics_world.h"
#include <cmath>
#include <iostream>
#include <limits>
using aowis::physics::World;
using aowis::physics::Vector;
int main() {
    World world;
    const std::vector<Vector> vertices{{-10,0,-10},{-10,0,10},{10,0,10},{10,0,-10}};
    const std::vector<std::uint32_t> indices{0,1,2,0,2,3};
    if (world.addTerrainMesh({}, vertices, {0,1,9}) ||
        world.addTerrainMesh({}, vertices, {0,0,1}) ||
        world.addTerrainMesh({}, vertices, {0,1}) ||
        world.addTerrainMesh({}, {{0,0,0},{1,0,0},{2,0,0}}, {0,1,2}) ||
        world.addTerrainMesh({std::numeric_limits<double>::infinity(),0,0}, vertices, indices)) return 1;
    const World::Body ground = world.addTerrainMesh({20,3,0}, vertices, indices);
    const World::Body box = world.addBox({20,8,0}, {0.5,0.5,0.5}, true);
    if (!ground || !box) return 2;
    const double hit = world.cameraCastFraction({22,5,0},{22,1,0},0.25);
    if (std::abs(hit-0.4375)>0.02) return 6;
    if (world.cameraCastFraction({22,5,0},{25,5,0},0.25) != 1.0) return 7;
    if (world.cameraCastFraction({20,8,0},{22,8,0},0.25,box) != 1.0) return 8;
    for (int i=0; i<360; ++i) if (!world.advance(1.0/60.0)) return 3;
    Vector position;
    if (!world.position(box, position) || std::abs(position.y-3.5)>0.08) {
        std::cerr << "Unexpected settled height: " << position.y << '\n'; return 4;
    }
    if (!world.remove(ground) || world.remove(ground)) return 5;

    // Real mesh casts across a cliff, in either direction. Endpoints
    // are clear individually, but the swept camera must hit the wall.
    const World::Body cliff = world.addTerrainMesh({100,0,0},
        {{0,0,-5},{0,10,-5},{0,10,5},{0,0,5}},indices);
    if (!cliff) return 9;
    const double forward = world.cameraCastFraction({96,4,1},{104,4,1},0.3);
    const double reverse = world.cameraCastFraction({104,4,1},{96,4,1},0.3);
    if (std::abs(forward-0.4625)>0.03 || std::abs(reverse-0.4625)>0.03) {
        std::cerr << "Cliff sweep fractions: " << forward << ", " << reverse << '\n'; return 10;
    }
    if (world.cameraCastFraction({96,11,1},{104,11,1},0.3) != 1.0) return 11;
    if (!world.remove(cliff)) return 12;
    // 45-degree bank: the sphere touches before its centre reaches
    // the surface. The actual Jolt normal, not a flat plane, matters.
    const World::Body ramp = world.addTerrainMesh({100,0,0},
        {{-5,0,-5},{-5,0,5},{5,10,5},{5,10,-5}},indices);
    if (!ramp) return 13;
    const double slope = world.cameraCastFraction({100,10,1},{100,0,1},0.25);
    if (std::abs(slope-(5.0-0.25*std::sqrt(2.0))/10.0)>0.03) {
        std::cerr << "Ramp sweep fraction: " << slope << '\n'; return 14;
    }
    if (!world.remove(ramp)) return 15;
    return 0;
}
