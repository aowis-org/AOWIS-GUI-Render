#include "map/bgfx/map_bgfx_globe_tile_index_pool.h"

#include <cstddef>
#include <cstdint>

MapBgfxGlobeTileIndexPool::MapBgfxGlobeTileIndexPool()
{
    const bgfx::IndexBufferHandle invalid = BGFX_INVALID_HANDLE;
    this->buffers.fill(invalid);
}

bgfx::IndexBufferHandle MapBgfxGlobeTileIndexPool::get(int cells)
{
    if (cells < 1 || cells > MapGlobeTileMaximumCellCount)
        return BGFX_INVALID_HANDLE;

    bgfx::IndexBufferHandle &handle = this->buffers[std::size_t(cells)];
    if (bgfx::isValid(handle))
        return handle;

    // Cached topology never moves or changes for the life of the process;
    // bgfx::makeRef is therefore safe across asynchronous GPU consumption.
    const QVector<quint16> &indices = mapGlobeTileIndices(cells);
    if (indices.isEmpty())
        return BGFX_INVALID_HANDLE;
    handle = bgfx::createIndexBuffer(bgfx::makeRef(
        indices.constData(), std::uint32_t(indices.size() * sizeof(quint16))));
    return handle;
}

void MapBgfxGlobeTileIndexPool::beginAdaptiveFrame()
{
    for (std::pair<const std::uint64_t, AdaptiveBuffer> &entry : this->adaptive_buffers)
        entry.second.used = false;
}

bgfx::IndexBufferHandle MapBgfxGlobeTileIndexPool::getAdaptive(
    std::uint64_t revision, std::span<const quint16> indices)
{
    if (revision == 0 || indices.empty() || indices.size() % 3 != 0
        || indices.size() > std::size_t(mapGlobeTileIndexCount(MapGlobeTileMaximumCellCount)))
        return BGFX_INVALID_HANDLE;
    const std::unordered_map<std::uint64_t, AdaptiveBuffer>::iterator found =
        this->adaptive_buffers.find(revision);
    if (found != this->adaptive_buffers.end())
    {
        found->second.used = true;
        return found->second.handle;
    }
    // Unlike the process-lifetime regular topology, the CPU tile can be
    // replaced immediately after submission. Copy into bgfx-owned memory.
    const bgfx::IndexBufferHandle handle = bgfx::createIndexBuffer(bgfx::copy(
        indices.data(), std::uint32_t(indices.size_bytes())));
    if (bgfx::isValid(handle))
        this->adaptive_buffers.emplace(revision, AdaptiveBuffer{handle, true});
    return handle;
}

void MapBgfxGlobeTileIndexPool::endAdaptiveFrame()
{
    std::unordered_map<std::uint64_t, AdaptiveBuffer>::iterator entry = this->adaptive_buffers.begin();
    while (entry != this->adaptive_buffers.end())
    {
        if (entry->second.used)
            ++entry;
        else
        {
            bgfx::destroy(entry->second.handle);
            entry = this->adaptive_buffers.erase(entry);
        }
    }
}

void MapBgfxGlobeTileIndexPool::release()
{
    for (const std::pair<const std::uint64_t, AdaptiveBuffer> &entry : this->adaptive_buffers)
        bgfx::destroy(entry.second.handle);
    this->adaptive_buffers.clear();
    for (bgfx::IndexBufferHandle &handle : this->buffers)
    {
        if (bgfx::isValid(handle))
            bgfx::destroy(handle);
        handle = BGFX_INVALID_HANDLE;
    }
}
