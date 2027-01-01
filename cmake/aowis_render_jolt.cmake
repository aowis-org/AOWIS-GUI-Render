# Jolt is owned by Render unless the host already supplies its target.
set(AOWIS_RENDER_JOLT_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/external/JoltPhysics"
    CACHE PATH "Pinned Jolt Physics checkout")

function(aowis_render_add_jolt)
    if(NOT EXISTS "${AOWIS_RENDER_JOLT_SOURCE_DIR}/Build/CMakeLists.txt")
        message(FATAL_ERROR "Jolt Physics is missing. Run ./git_submodule_init.sh or set AOWIS_RENDER_JOLT_SOURCE_DIR.")
    endif()
    # Normal variables keep upstream option names out of the host cache.
    set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)
    set(JPH_BUILD_SHARED_LIBS OFF)
    set(CMAKE_POSITION_INDEPENDENT_CODE ON)
    set(OVERRIDE_CXX_FLAGS OFF)
    set(INTERPROCEDURAL_OPTIMIZATION OFF)
    set(ENABLE_ALL_WARNINGS OFF)
    set(GENERATE_DEBUG_SYMBOLS OFF)
    set(ENABLE_INSTALL OFF)
    set(USE_STATIC_MSVC_RUNTIME_LIBRARY OFF)
    set(DEBUG_RENDERER_IN_DEBUG_AND_RELEASE OFF)
    set(DEBUG_RENDERER_IN_DISTRIBUTION OFF)
    set(PROFILER_IN_DEBUG_AND_RELEASE OFF)
    set(PROFILER_IN_DISTRIBUTION OFF)
    set(JPH_USE_DX12 OFF)
    set(JPH_USE_VK OFF)
    set(JPH_USE_MTL OFF)
    # Portable x86 baseline; do not require AVX on client machines.
    foreach(feature IN ITEMS SSE4_1 SSE4_2 AVX AVX2 AVX512 LZCNT TZCNT F16C FMADD)
        set(USE_${feature} OFF)
    endforeach()
    add_subdirectory("${AOWIS_RENDER_JOLT_SOURCE_DIR}/Build"
        "${CMAKE_CURRENT_BINARY_DIR}/aowis-render-jolt" EXCLUDE_FROM_ALL)
endfunction()

if(NOT TARGET Jolt AND NOT TARGET Jolt::Jolt)
    aowis_render_add_jolt()
endif()
add_library(aowis-render-physics STATIC
    "${CMAKE_CURRENT_SOURCE_DIR}/src/physics/physics_world.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/physics/cloth.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/physics/ragdoll_filter.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/physics/skid_steer_controller.cpp")
# Jolt is built without RTTI. Classes derived from its polymorphic classes must
# match, or the linker misses the type information of their base classes.
set_source_files_properties("${CMAKE_CURRENT_SOURCE_DIR}/src/physics/skid_steer_controller.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/physics/ragdoll_filter.cpp"
    PROPERTIES COMPILE_OPTIONS "$<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-fno-rtti>")
target_include_directories(aowis-render-physics PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_compile_features(aowis-render-physics PUBLIC cxx_std_20)
set_target_properties(aowis-render-physics PROPERTIES POSITION_INDEPENDENT_CODE ON)
add_library(AOWIS::RenderPhysics ALIAS aowis-render-physics)
if(TARGET Jolt)
    target_link_libraries(aowis-render-physics PUBLIC Jolt)
elseif(TARGET Jolt::Jolt)
    target_link_libraries(aowis-render-physics PUBLIC Jolt::Jolt)
else()
    message(FATAL_ERROR "Jolt Physics did not provide a library target")
endif()
