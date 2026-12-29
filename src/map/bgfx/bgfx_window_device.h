#ifndef AOWIS_BGFX_WINDOW_DEVICE_H
#define AOWIS_BGFX_WINDOW_DEVICE_H

#include "map/bgfx/bgfx_device_manager.h"

#include <QVector>

#include <cstdint>
#include <functional>

// Starting the process's bgfx device on a window, shared by every surface
// that can become its owner (MapBgfxMapView, BgfxCanvasView). Whichever is
// shown first starts the device, so all of them must choose the renderer,
// reject one without shaders and present in exactly the same way.
namespace BgfxWindowDevice
{
// Reset flags of a window back buffer.
// VSYNC: presentation pacing (see MapFramePacer). MSAA is not a reset flag in
// the pinned bgfx: it goes in SwapChain::flags (bgfx_antialiasing.h).
// FLIP_AFTER_RENDER: with BGFX_CONFIG_MULTITHREADED=0 bgfx by default
// presents (swaps) the frame rendered by the previous bgfx::frame() call at
// the start of the next one. Surfaces render on demand, so the last frame
// before one goes idle was never shown: a released selection rectangle, a
// cleared tile selection or a just arrived tile stayed on screen as the frame
// before, until anything else asked for a redraw. Presenting right after
// rendering shows every frame (and one frame earlier).
inline constexpr std::uint32_t ResetFlags = BGFX_RESET_VSYNC | BGFX_RESET_FLIP_AFTER_RENDER;

struct Request
{
    // The surface that will own the device, and its name in the log.
    const void *owner = nullptr;
    const char *name = "bgfx";
    // Complete except for the renderer type.
    bgfx::Init settings;
    BgfxDeviceManager::Visibility visibility;
    BgfxDeviceManager::Retire retire;
    // Optional: called before every attempt (startup diagnostics).
    std::function<void()> attempting;
    // Optional: creates the owner's views and GPU resources. On false it has
    // shut the device down again and the next renderer is tried.
    std::function<bool()> adopt;
};

// Renderers in the order they are tried. The choice is bgfx's own
// (RendererType::Count ranks the platform's renderers and falls through when
// one fails to initialise). AOWIS only adds an optional diagnostic override
// in front, and the renderers with embedded shaders behind, for the case that
// bgfx picks one this build has no shaders for.
QVector<bgfx::RendererType::Enum> rendererAttempts();

// The running device's renderer has shaders in this build. Otherwise warns,
// shuts the device down and returns false.
bool acceptRenderer(const void *owner, const char *name);

// Tries the renderers until one starts and is adopted. The caller has taken
// the lease with BgfxDeviceManager::prepareFor().
bool start(const Request &request);
}

#endif // AOWIS_BGFX_WINDOW_DEVICE_H
