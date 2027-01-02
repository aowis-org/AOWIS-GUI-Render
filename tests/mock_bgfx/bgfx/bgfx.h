#ifndef AOWIS_TEST_MOCK_BGFX_H
#define AOWIS_TEST_MOCK_BGFX_H

// Standalone GPU-submission test double. This header is never on a production
// target's include path; only the mock test compiles Render's actual .cpp
// against it. No graphics device, Qt or bgfx checkout is required.
#include <cstdint>
#include <cstddef>
#include <array>
#include <algorithm>
#include <limits>
#include <cstring>
#include <vector>

#define BGFX_INVALID_HANDLE {static_cast<std::uint16_t>(0xffff)}
#define BGFX_BUFFER_ALLOW_RESIZE 1u
#define BGFX_BUFFER_INDEX32 2u
#define BGFX_TEXTURE_RT (std::uint64_t(1) << 24)
#define BGFX_CLEAR_NONE 0u
#define BGFX_STATE_BLEND_ALPHA (std::uint64_t(1) << 26)
#define BGFX_STATE_BLEND_ADD (std::uint64_t(1) << 25)
#define BGFX_STATE_BLEND_ALPHA_TO_COVERAGE (std::uint64_t(1) << 35)
#define BGFX_SAMPLER_U_CLAMP (std::uint64_t(1) << 22)
#define BGFX_SAMPLER_V_CLAMP (std::uint64_t(1) << 23)
#define BGFX_SAMPLER_COMPARE_LEQUAL (std::uint64_t(1) << 27)
#define BGFX_SAMPLER_MIN_ANISOTROPIC (std::uint64_t(1) << 28)
#define BGFX_SAMPLER_MIN_POINT (std::uint64_t(1) << 20)
#define BGFX_SAMPLER_MAG_POINT (std::uint64_t(1) << 21)
#define BGFX_SAMPLER_MIP_POINT (std::uint64_t(1) << 29)
#define BGFX_SAMPLER_POINT (BGFX_SAMPLER_MIN_POINT | BGFX_SAMPLER_MAG_POINT | BGFX_SAMPLER_MIP_POINT)
#define BGFX_STATE_WRITE_RGB (std::uint64_t(1) << 0)
#define BGFX_STATE_WRITE_A (std::uint64_t(1) << 1)
#define BGFX_STATE_MSAA (std::uint64_t(1) << 2)
#define BGFX_STATE_WRITE_Z (std::uint64_t(1) << 3)
#define BGFX_STATE_DEPTH_TEST_LEQUAL (std::uint64_t(1) << 4)
#define BGFX_STATE_DEPTH_TEST_ALWAYS (std::uint64_t(1) << 60)
#define BGFX_STATE_CULL_CW (std::uint64_t(1) << 5)
#define BGFX_STATE_PT_LINES (std::uint64_t(1) << 6)
#define BGFX_STATE_BLEND_ONE (1)
#define BGFX_STATE_BLEND_INV_SRC_ALPHA (2)
#define BGFX_STATE_BLEND_FUNC(src,dst) ((std::uint64_t(src) << 8) | (std::uint64_t(dst) << 16))

namespace bgfx
{
using ViewId = std::uint16_t;
struct DynamicVertexBufferHandle { std::uint16_t idx; };
struct DynamicIndexBufferHandle { std::uint16_t idx; };
struct IndexBufferHandle { std::uint16_t idx; };
struct ProgramHandle { std::uint16_t idx; };
struct VertexBufferHandle { std::uint16_t idx; };
struct FrameBufferHandle { std::uint16_t idx; };
struct UniformHandle { std::uint16_t idx; };
struct TextureHandle { std::uint16_t idx; };
struct Attrib
{
    enum Enum { Position, Normal, Color0, TexCoord0, TexCoord1, TexCoord2,
                TexCoord3, TexCoord4, TexCoord5 };
};
struct AttribType { enum Enum { Uint8, Int16, Float }; };
struct VertexLayout
{
    struct Attribute { Attrib::Enum id; std::uint8_t components; };
    std::vector<Attribute> attributes;
    std::uint16_t stride = 0;
    VertexLayout &begin() { attributes.clear(); stride = 0; return *this; }
    VertexLayout &add(Attrib::Enum id, std::uint8_t components, AttribType::Enum type, bool = false)
    {
        attributes.push_back({id, components});
        stride += static_cast<std::uint16_t>(components * (type == AttribType::Uint8 ? 1 : type == AttribType::Int16 ? 2 : 4));
        return *this;
    }
    VertexLayout &skip(std::uint8_t bytes) { stride += bytes; return *this; }
    VertexLayout &end() { return *this; }
    std::uint16_t getStride() const { return stride; }
};
struct ViewMode { enum Enum { Sequential }; };
struct Caps { bool originBottomLeft = false; bool homogeneousDepth = false; };
struct TransientVertexBuffer { std::uint8_t *data = nullptr; std::uint32_t size = 0; };
struct TextureFormat { enum Enum { RGBA8, RGBA32F, D16 }; };
struct UniformType { enum Enum { Mat4, Vec4, Sampler }; };
struct Memory { std::vector<std::uint8_t> bytes; };

template <typename Handle>
bool isValid(Handle handle) { return handle.idx != 0xffff; }

namespace mock
{
struct Submission
{
    std::uint16_t vertex;
    std::uint16_t program;
    std::uint64_t state;
    bool indexed;
};
inline std::vector<Submission> submissions;
inline std::uint16_t current_vertex = 0xffff;
inline std::uint64_t current_state = 0;
inline bool current_indexed = false;
inline unsigned int uniform_calls = 0;
// Opt-in only: other tests pass uniforms of different sizes.
inline std::uint16_t capture_matrix_uniform = 0xffff;
inline std::vector<std::array<float, 16>> captured_matrices;
struct TextureBinding { std::uint8_t stage; std::uint16_t texture; std::uint32_t flags; };
inline std::vector<TextureBinding> texture_bindings;
inline unsigned int texture_calls = 0;
inline std::uint16_t last_uniform_array_count = 0;
inline unsigned int index_calls = 0;
inline std::uint32_t last_index_count = 0;
inline unsigned int created_vertex_buffers = 0;
inline unsigned int created_static_vertex_buffers = 0;
inline unsigned int destroyed_static_vertex_buffers = 0;
inline unsigned int created_frame_buffers = 0;
inline unsigned int destroyed_frame_buffers = 0;
inline unsigned int transient_allocations = 0;
inline std::uint32_t transient_capacity = std::numeric_limits<std::uint32_t>::max();
inline bool fail_frame_buffer = false;
inline bool origin_bottom_left = false;
inline std::vector<std::vector<std::uint8_t>> transient_storage;
inline std::vector<std::uint16_t> view_order;
inline std::vector<std::uint16_t> frame_buffer_views;
inline unsigned int created_index_buffers = 0;
inline unsigned int created_static_index_buffers = 0;
inline unsigned int destroyed_static_index_buffers = 0;
inline std::vector<std::uint8_t> last_static_indices;
inline unsigned int destroyed_vertex_buffers = 0;
inline unsigned int destroyed_index_buffers = 0;
struct BufferUpdate
{
    std::uint16_t handle = 0xffff;
    std::uint32_t first_element = 0;
    std::vector<std::uint8_t> bytes;
};
struct TextureUpdate
{
    std::uint16_t handle = 0xffff;
    unsigned mip = 0, row = 0, width = 0, height = 0;
    std::vector<std::uint8_t> bytes;
};
inline std::vector<TextureUpdate> texture_updates;
inline std::vector<BufferUpdate> vertex_update_history;
inline std::vector<BufferUpdate> index_update_history;
inline unsigned int vertex_updates = 0;
inline unsigned int index_updates = 0;
inline unsigned int uploaded_bytes = 0;
inline unsigned int created_uniforms = 0;
inline unsigned int created_textures = 0;
inline unsigned int destroyed_uniforms = 0;
inline unsigned int destroyed_textures = 0;
inline unsigned int destroyed_programs = 0;
inline unsigned int created_texture_bytes = 0;
inline unsigned int texture_mips = 0;
inline std::vector<std::uint8_t> last_texture; // bytes of the newest one
inline std::uint64_t texture_flags = 0;
inline int fail_uniform_after = -1;
inline int fail_texture_after = -1;
inline int fail_static_vertex_after = -1;
inline std::uint16_t next_handle = 100;
inline void reset()
{
    submissions.clear();
    current_vertex = 0xffff;
    current_state = 0;
    current_indexed = false;
    uniform_calls = 0;
    capture_matrix_uniform = 0xffff;
    captured_matrices.clear();
    texture_calls = 0;
    texture_bindings.clear();
    last_uniform_array_count = 0;
    index_calls = 0;
    created_vertex_buffers = 0;
    created_static_vertex_buffers = 0;
    destroyed_static_vertex_buffers = 0;
    created_frame_buffers = 0;
    destroyed_frame_buffers = 0;
    transient_allocations = 0;
    transient_capacity = std::numeric_limits<std::uint32_t>::max();
    fail_frame_buffer = false;
    origin_bottom_left = false;
    transient_storage.clear();
    view_order.clear();
    frame_buffer_views.clear();
    created_index_buffers = 0;
    created_static_index_buffers = 0;
    destroyed_static_index_buffers = 0;
    last_static_indices.clear();
    destroyed_vertex_buffers = 0;
    destroyed_index_buffers = 0;
    vertex_updates = 0;
    index_updates = 0;
    vertex_update_history.clear();
    texture_updates.clear();
    index_update_history.clear();
    uploaded_bytes = 0;
    created_uniforms = 0;
    created_textures = 0;
    destroyed_uniforms = 0;
    destroyed_textures = 0;
    destroyed_programs = 0;
    created_texture_bytes = 0;
    texture_mips = 0;
    last_texture.clear();
    texture_flags = 0;
    fail_uniform_after = -1;
    fail_texture_after = -1;
    fail_static_vertex_after = -1;
    next_handle = 100;
}
}

inline VertexBufferHandle createVertexBuffer(const Memory *memory, const VertexLayout &)
{
    delete memory;
    if (mock::fail_static_vertex_after >= 0 &&
        mock::created_static_vertex_buffers >= static_cast<unsigned>(mock::fail_static_vertex_after))
        return {0xffff};
    ++mock::created_static_vertex_buffers;
    return {mock::next_handle++};
}
inline FrameBufferHandle createFrameBuffer(std::uint8_t, const TextureHandle *, bool)
{
    if (mock::fail_frame_buffer)
        return {0xffff};
    ++mock::created_frame_buffers;
    return {mock::next_handle++};
}
inline TextureHandle createTexture2D(std::uint16_t, std::uint16_t, bool,
                                     std::uint16_t, TextureFormat::Enum,
                                     std::uint64_t flags)
{
    mock::texture_flags = flags;
    if (mock::fail_texture_after >= 0
        && mock::created_textures >= static_cast<unsigned int>(mock::fail_texture_after))
        return {0xffff};
    ++mock::created_textures;
    return {mock::next_handle++};
}
inline const Caps *getCaps()
{
    static Caps caps;
    caps.originBottomLeft = mock::origin_bottom_left;
    return &caps;
}
inline void setViewOrder(ViewId, std::uint16_t count, const ViewId *views)
{
    mock::view_order.assign(views, views + count);
}
inline void setViewFrameBuffer(ViewId view, FrameBufferHandle)
{
    mock::frame_buffer_views.push_back(view);
}
inline void setViewRect(ViewId, std::uint16_t, std::uint16_t, std::uint16_t, std::uint16_t) {}
inline void setViewClear(ViewId, std::uint16_t) {}
inline void setViewMode(ViewId, ViewMode::Enum) {}
inline void setViewTransform(ViewId, const void *, const void *) {}
inline std::uint32_t getAvailTransientVertexBuffer(std::uint32_t count, const VertexLayout &)
{
    return std::min(count, mock::transient_capacity);
}
inline void allocTransientVertexBuffer(TransientVertexBuffer *buffer, std::uint32_t count,
                                       const VertexLayout &layout)
{
    ++mock::transient_allocations;
    mock::transient_storage.emplace_back(std::size_t(count) * layout.getStride());
    buffer->data = mock::transient_storage.back().data();
    buffer->size = std::uint32_t(mock::transient_storage.back().size());
}
inline DynamicVertexBufferHandle createDynamicVertexBuffer(std::uint32_t,
                                                          const VertexLayout &, std::uint16_t)
{
    ++mock::created_vertex_buffers;
    return {mock::next_handle++};
}
inline const Memory *makeRef(const void *data, std::uint32_t bytes)
{
    Memory *memory = new Memory;
    memory->bytes.resize(bytes);
    if (bytes > 0)
        std::memcpy(memory->bytes.data(), data, bytes);
    return memory;
}
using ReleaseFn = void (*)(void *data, void *user_data);
// The mock has used the bytes at once.
inline const Memory *makeRef(const void *data, std::uint32_t bytes, ReleaseFn release, void *user_data = nullptr)
{
    const Memory *memory = makeRef(data, bytes);
    release(const_cast<void *>(data), user_data);
    return memory;
}
inline IndexBufferHandle createIndexBuffer(const Memory *memory, std::uint16_t = 0)
{
    ++mock::created_static_index_buffers;
    mock::last_static_indices = memory->bytes;
    delete memory;
    return {mock::next_handle++};
}
inline DynamicIndexBufferHandle createDynamicIndexBuffer(std::uint32_t, std::uint16_t)
{
    ++mock::created_index_buffers;
    return {mock::next_handle++};
}
inline const Memory *copy(const void *data, std::uint32_t bytes)
{
    Memory *memory = new Memory;
    memory->bytes.resize(bytes);
    if (bytes != 0)
        std::memcpy(memory->bytes.data(), data, bytes);
    return memory;
}
inline DynamicVertexBufferHandle createDynamicVertexBuffer(const Memory *memory, const VertexLayout &)
{
    delete memory;
    ++mock::created_vertex_buffers;
    return {mock::next_handle++};
}
inline DynamicIndexBufferHandle createDynamicIndexBuffer(const Memory *memory, std::uint16_t)
{
    delete memory;
    ++mock::created_index_buffers;
    return {mock::next_handle++};
}
inline void update(DynamicVertexBufferHandle handle, std::uint32_t first, const Memory *memory)
{
    mock::vertex_update_history.push_back({handle.idx, first, memory->bytes});
    ++mock::vertex_updates;
    mock::uploaded_bytes += static_cast<unsigned int>(memory->bytes.size());
    delete memory;
}
inline void update(DynamicIndexBufferHandle handle, std::uint32_t first, const Memory *memory)
{
    mock::index_update_history.push_back({handle.idx, first, memory->bytes});
    ++mock::index_updates;
    mock::uploaded_bytes += static_cast<unsigned int>(memory->bytes.size());
    delete memory;
}
inline UniformHandle createUniform(const char *, UniformType::Enum, std::uint16_t = 1)
{
    if (mock::fail_uniform_after >= 0
        && mock::created_uniforms >= static_cast<unsigned int>(mock::fail_uniform_after))
        return {0xffff};
    ++mock::created_uniforms;
    return {mock::next_handle++};
}
inline TextureHandle createTexture2D(std::uint16_t, std::uint16_t, bool has_mips,
                                     std::uint16_t, TextureFormat::Enum,
                                     std::uint64_t flags, const Memory *memory)
{
    mock::created_texture_bytes += static_cast<unsigned int>(memory->bytes.size());
    mock::texture_mips += has_mips ? 1u : 0u;
    mock::texture_flags = flags;
    mock::last_texture = memory->bytes;
    delete memory;
    if (mock::fail_texture_after >= 0
        && mock::created_textures >= static_cast<unsigned int>(mock::fail_texture_after))
        return {0xffff};
    ++mock::created_textures;
    return {mock::next_handle++};
}
inline void updateTexture2D(TextureHandle handle, std::uint16_t, std::uint8_t mip, std::uint16_t, std::uint16_t y,
                            std::uint16_t width, std::uint16_t height, const Memory *memory, std::uint16_t = UINT16_MAX)
{
    mock::texture_updates.push_back({handle.idx, mip, y, width, height, memory->bytes});
    delete memory;
}
inline void destroy(VertexBufferHandle) { ++mock::destroyed_static_vertex_buffers; }
inline void destroy(FrameBufferHandle) { ++mock::destroyed_frame_buffers; }
inline void destroy(UniformHandle) { ++mock::destroyed_uniforms; }
inline void destroy(TextureHandle) { ++mock::destroyed_textures; }
inline void destroy(ProgramHandle) { ++mock::destroyed_programs; }
inline void destroy(DynamicVertexBufferHandle) { ++mock::destroyed_vertex_buffers; }
inline void destroy(DynamicIndexBufferHandle) { ++mock::destroyed_index_buffers; }
inline void destroy(IndexBufferHandle) { ++mock::destroyed_static_index_buffers; }
inline void setVertexBuffer(std::uint8_t, VertexBufferHandle handle)
{
    mock::current_vertex = handle.idx;
}
inline void setVertexBuffer(std::uint8_t, const TransientVertexBuffer *)
{
    mock::current_vertex = 0xfffe;
}
inline void setVertexBuffer(std::uint8_t, DynamicVertexBufferHandle handle, std::uint32_t = 0, std::uint32_t = 0xffffffffu)
{
    mock::current_vertex = handle.idx;
}
inline void setIndexBuffer(IndexBufferHandle, std::uint32_t, std::uint32_t count)
{
    ++mock::index_calls;
    mock::current_indexed = true;
    mock::last_index_count = count;
}
inline void setIndexBuffer(IndexBufferHandle)
{
    mock::current_indexed = true;
    ++mock::index_calls;
}
inline void setIndexBuffer(DynamicIndexBufferHandle, std::uint32_t, std::uint32_t)
{
    mock::current_indexed = true;
    ++mock::index_calls;
}
// Raw pointer payloads are captured only for the explicitly selected
// matrix handle. For array arguments, preserve the compile-time size so
// a Vec4 (e.g. the vehicle light) can never be read as a 16-float matrix.
inline void setUniform(UniformHandle handle, const void *value, std::uint16_t count = 1)
{
    ++mock::uniform_calls;
    if (count > 1) mock::last_uniform_array_count = count;
    if (count == 1 && isValid(handle) && handle.idx == mock::capture_matrix_uniform && value) {
        std::array<float,16> matrix;
        std::memcpy(matrix.data(), value, sizeof(matrix));
        mock::captured_matrices.push_back(matrix);
    }
}
template<std::size_t Count>
inline void setUniform(UniformHandle handle, const float (&value)[Count])
{
    if constexpr (Count >= 16)
        setUniform(handle, static_cast<const void *>(value));
    else
        ++mock::uniform_calls;
}
inline void setTexture(std::uint8_t stage, UniformHandle, TextureHandle texture, std::uint32_t flags = 0xffffffffu)
{
    ++mock::texture_calls;
    mock::texture_bindings.push_back({stage, texture.idx, flags});
}
inline void setState(std::uint64_t state) { mock::current_state = state; }
inline void submit(ViewId, ProgramHandle program)
{
    mock::submissions.push_back({mock::current_vertex, program.idx, mock::current_state,
                                 mock::current_indexed});
    mock::current_indexed = false;
}
}
#endif // AOWIS_TEST_MOCK_BGFX_H
