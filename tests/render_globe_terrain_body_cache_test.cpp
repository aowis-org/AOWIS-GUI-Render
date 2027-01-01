#include "map/render/map_globe_terrain_body_cache.h"

#include <iostream>
#include <unordered_set>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Terrain body cache failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return 1; \
} } while (false)

struct FakeWorld
{
    std::unordered_set<std::uint64_t> bodies;
    std::uint64_t next = 1;
    int creates = 0, removes = 0;
    bool fail = false;

    std::uint64_t addTerrainMesh(aowis::physics::Vector,
        const std::vector<aowis::physics::Vector> &, const std::vector<std::uint32_t> &)
    {
        ++this->creates;
        if (this->fail) return 0;
        const std::uint64_t body = this->next++;
        this->bodies.insert(body);
        return body;
    }
    bool remove(std::uint64_t body)
    {
        ++this->removes;
        return this->bodies.erase(body) == 1;
    }
};

int main()
{
    using Cache = MapGlobeTerrainBodyCache;
    Cache cache;
    FakeWorld world;
    int conversions = 0;
    const auto meshFor = [&](std::size_t index) -> std::optional<MapGlobeCollisionMesh> {
        ++conversions;
        if (index == 99) return std::nullopt;
        return MapGlobeCollisionMesh{{}, {{0,0,0},{0,0,1},{1,0,0}}, {0,1,2}};
    };
    std::vector<Cache::Tile> desired{{1,1,0},{2,2,1}};
    CHECK(!cache.sync(world, desired, meshFor));
    CHECK(cache.bodyCount() == 2 && world.creates == 2 && conversions == 2);
    const auto original = world.bodies;
    const auto generation = cache.bodyGeneration();
    CHECK(generation > 0);
    std::swap(desired[0], desired[1]);
    desired[0].source_index = 7; // same tile, relocated vertex pool/index
    CHECK(!cache.sync(world, desired, meshFor));
    CHECK(world.bodies == original && conversions == 2);
    CHECK(cache.bodyGeneration() == generation);
    desired[0].revision = 3; // same tile, new DEM/topology
    CHECK(!cache.sync(world, desired, meshFor));
    CHECK(world.creates == 3 && world.removes == 1 && world.bodies.contains(1));
    CHECK(cache.bodyGeneration() > generation);
    desired.erase(desired.begin());
    CHECK(!cache.sync(world, desired, meshFor));
    CHECK(cache.bodyCount() == 1 && world.removes == 2);

    // Rejected geometry invalidates the old body, but is not retried on
    // every frame. A later revision is eligible for creation again.
    desired[0].revision = 4;
    desired[0].source_index = 99;
    CHECK(!cache.sync(world, desired, meshFor));
    CHECK(cache.bodyCount() == 0 && world.bodies.empty());
    const int failed = conversions;
    CHECK(!cache.sync(world, desired, meshFor) && conversions == failed);
    desired[0] = {1,5,0};
    world.fail = true;
    CHECK(!cache.sync(world, desired, meshFor));
    CHECK(cache.bodyCount() == 0);
    world.fail = false;
    desired[0].revision = 6;
    CHECK(!cache.sync(world, desired, meshFor));
    CHECK(cache.bodyCount() == 1);
    cache.clear(world);
    CHECK(world.bodies.empty() && cache.bodyCount() == 0);

    // Nearest-first budget and body cap, including repeat frames.
    desired.clear();
    for (std::size_t i = 0; i < Cache::MaximumBodies + 10; ++i)
        desired.push_back({100 + i, 100 + i, 1000 + i});
    const int before = conversions;
    CHECK(cache.sync(world, desired, meshFor));
    // Many at once for a new start, then a few per frame.
    CHECK(conversions - before == int(Cache::FirstBuildBudget));
    CHECK(cache.bodyCount() == Cache::FirstBuildBudget);
    std::size_t needed = Cache::FirstBuildBudget + 4;
    CHECK(cache.sync(world, desired, meshFor, &needed) && needed == Cache::FirstBuildBudget + 4);
    CHECK(conversions - before == int(Cache::FirstBuildBudget + Cache::BuildBudget));
    needed = desired.size();
    CHECK(cache.sync(world, desired, meshFor, &needed) && needed == Cache::FirstBuildBudget + 2 * Cache::BuildBudget);
    int frames = 1;
    while (cache.sync(world, desired, meshFor))
        CHECK(++frames <= int(Cache::MaximumBodies / Cache::BuildBudget + 2));
    CHECK(cache.bodyCount() == Cache::MaximumBodies);
    CHECK(world.bodies.size() == Cache::MaximumBodies);
    CHECK(conversions - before == int(Cache::MaximumBodies));
    CHECK(!cache.sync(world, desired, meshFor) && conversions - before == int(Cache::MaximumBodies));
    desired.clear();
    CHECK(!cache.sync(world, desired, meshFor));
    CHECK(world.bodies.empty() && cache.bodyCount() == 0);
    return 0;
}
