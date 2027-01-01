#ifndef MAP_GLOBE_TERRAIN_BODY_CACHE_H
#define MAP_GLOBE_TERRAIN_BODY_CACHE_H

#include "map/render/map_globe_collision_mesh.h"
#include "map/render/map_globe_walk_coverage.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>
#include <unordered_map>
#include <utility>

// Body lifetime reconciliation without any Qt or Jolt implementation
// dependency. The caller supplies unique tile keys in nearest-first order.
// A zero body records a failed build for that revision (no retry loop).
class MapGlobeTerrainBodyCache
{
public:
    struct Tile
    {
        std::uint64_t key;
        std::uint64_t revision;
        std::size_t source_index;
    };

    static constexpr std::size_t MaximumBodies = MapGlobeWalkCoverage::MaximumLeaves;
    static constexpr std::size_t BuildBudget = 8;
    // For a new start, when nothing can move before most of it is there.
    static constexpr std::size_t FirstBuildBudget = 64;

    // WorldLike exposes World::addTerrainMesh/remove; meshFor supplies the
    // current geometry by source_index. True means budget-deferred work,
    // not a permanently invalid mesh. Revisions must never be reused.
    // `needed`: how many of the first ones have to be there now; if given, it is
    // set to how many of them have a body.
    template <typename WorldLike, typename MeshFor>
    bool sync(WorldLike &world, std::span<const Tile> desired, MeshFor meshFor, std::size_t *needed = nullptr)
    {
        const std::size_t budget = this->entries.empty() ? FirstBuildBudget : BuildBudget;
        desired = desired.first(std::min(desired.size(), MaximumBodies));
        // Remove absent or outdated bodies first. A failed replacement must
        // not leave stale terrain, and transient duplicates are not created.
        for (std::unordered_map<std::uint64_t, Entry>::iterator it = this->entries.begin(); it != this->entries.end();)
        {
            const typename std::span<const Tile>::iterator match = std::find_if(desired.begin(), desired.end(),
                [&](const Tile &tile) { return tile.key == it->first && tile.revision == it->second.revision; });
            if (match == desired.end())
            {
                if (it->second.body != 0)
                {
                    world.remove(it->second.body);
                    ++this->generation;
                }
                it = this->entries.erase(it);
            }
            else
                ++it;
        }

        std::size_t builds = 0;
        bool pending = false;
        for (const Tile &tile : desired)
        {
            if (tile.revision == 0 || this->entries.contains(tile.key))
                continue;
            if (builds == budget)
            {
                pending = true;
                continue;
            }
            ++builds;
            const std::invoke_result_t<MeshFor &, std::size_t> mesh = meshFor(tile.source_index);
            const std::uint64_t body = mesh ? world.addTerrainMesh(mesh->origin, mesh->vertices, mesh->indices) : 0;
            this->entries.emplace(tile.key, Entry{tile.revision, body});
            if (body != 0)
                ++this->generation;
        }
        if (needed)
        {
            const std::span<const Tile> first = desired.first(std::min(*needed, desired.size()));
            *needed = std::size_t(std::count_if(first.begin(), first.end(), [this](const Tile &tile)
            {
                const typename std::unordered_map<std::uint64_t, Entry>::const_iterator found = this->entries.find(tile.key);
                return found != this->entries.end() && found->second.body != 0;
            }));
        }
        return pending;
    }

    template <typename WorldLike>
    void clear(WorldLike &world)
    {
        for (const std::pair<const std::uint64_t, Entry> &entry : this->entries)
            if (entry.second.body != 0)
            {
                world.remove(entry.second.body);
                ++this->generation;
            }
        this->entries.clear();
    }

    // Changes only when the actual collision body set changes.
    std::uint64_t bodyGeneration() const { return this->generation; }

    std::size_t bodyCount() const
    {
        return std::count_if(this->entries.begin(), this->entries.end(),
            [](const std::pair<const std::uint64_t, Entry> &entry) { return entry.second.body != 0; });
    }

private:
    struct Entry
    {
        std::uint64_t revision;
        aowis::physics::World::Body body;
    };
    std::unordered_map<std::uint64_t, Entry> entries;
    std::uint64_t generation = 0;
};

#endif // MAP_GLOBE_TERRAIN_BODY_CACHE_H
