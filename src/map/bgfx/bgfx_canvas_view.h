#ifndef AOWIS_BGFX_CANVAS_VIEW_H
#define AOWIS_BGFX_CANVAS_VIEW_H

#include "map/bgfx/map_bgfx_glyph_atlas.h"
#include "map/bgfx/map_bgfx_hud_canvas.h"
#include "map/bgfx/map_bgfx_hud_gpu.h"
#include "map/bgfx/map_bgfx_hud_text_cache.h"
#include "map/bgfx/map_bgfx_label_gpu.h"

#include <QObject>
#include <QPointer>
#include <QSize>
#include <QSizeF>
#include <QString>
#include <QTimer>

#include <cstdint>

class QEvent;
class QWindow;

// What a host supplies to a BgfxCanvasView. All calls come on the GUI thread.
class BgfxCanvasViewHost
{
public:
    // Draw lists of one frame, in the host's logical pixels: shapes (with
    // their atlas), and signed-distance text on top of them.
    struct Frame
    {
        MapBgfxHudCanvas *shapes = nullptr;
        MapBgfxHudTextCache *atlas = nullptr;
        MapBgfxHudCanvas *text = nullptr;
        MapBgfxGlyphAtlas *glyphs = nullptr;
    };

    virtual ~BgfxCanvasViewHost() = default;
    virtual bool canvasVisible() const = 0;
    // The size buildCanvas() draws for.
    virtual QSizeF canvasLogicalSize() const = 0;
    // 0 = off, 2, 4, 8, 16; read every frame.
    virtual int canvasAntialiasingSamples() const = 0;
    // true: embed (on the first call) and show the view's window().
    // false: hide it, the host draws its own fallback.
    virtual void canvasShowWindow(bool show) = 0;
    // Clears and fills the frame. May be called twice for one frame, when
    // the atlas had to evict. Returns true while text still waits for
    // glyphs: another frame follows.
    virtual bool buildCanvas(const Frame &frame) = 0;
    // Mouse, wheel and key events of the native window.
    virtual void canvasInputEvent(QEvent *event) = 0;
};

// A 2D canvas in its own native window: shapes and text drawn with the HUD
// and label programs, for host views that are not a map (the GUI's Projects
// graph). Everything about bgfx is in here: the device or a secondary
// swapchain on it, the view ID, resizing, antialiasing, presenting and
// giving the GPU back.
//
// The first visible bgfx surface of the process owns the device and its
// default swapchain. A canvas shown first starts it exactly like a map
// (BgfxWindowDevice); one shown next to a visible map attaches a secondary
// swapchain. A hidden canvas releases everything, so that the next visible
// surface can become the owner.
//
// Without a usable GPU path unavailable() is true and the host keeps its
// fallback. Frames are drawn on demand only.
class BgfxCanvasView final : public QObject
{
    Q_OBJECT

public:
    // name: for the window title and the log.
    BgfxCanvasView(BgfxCanvasViewHost *host, const QString &name, QObject *parent = nullptr);
    ~BgfxCanvasView() override;

    // The host was shown / is being hidden. Hiding releases the GPU
    // resources (and the device, if owned) before it returns.
    void show();
    void hide();

    // The content, camera or size changed.
    void requestRedraw();
    // Background; opaque, 0xRRGGBBAA.
    void setClearColor(std::uint32_t rgba);

    // Created by the first canvasShowWindow(true). An embedding host's
    // container owns it from then on.
    QWindow *window() const;
    // Frames are being presented: the host need not draw its fallback.
    bool active() const { return this->attached; }
    // The GPU path failed and is not retried.
    bool unavailable() const { return this->failed; }

protected:
    bool eventFilter(QObject *watched, QEvent *event) override;

private:
    void checkAvailability();
    bool startDevice();
    void tryAttach();
    bool attach(bool primary);
    void fail(const char *reason);
    void leaveDevice(bool primary);
    void shutdownOwnedDevice();
    void retireFromDevice();
    void detach();
    bool synchronizeSwapChain();
    void render();
    std::uint32_t swapChainFlags() const;
    QSize targetPixels() const;

    // Shapes use only the atlas' white texel, so the smallest one suffices
    // (64 x 64 RGBA = 16 KiB instead of 16 MiB at 2048).
    static constexpr int ShapeAtlasExtent = 64;
    static constexpr int GlyphAtlasExtent = 1024;

    BgfxCanvasViewHost *host = nullptr;
    QString name;
    QPointer<QWindow> native_window;
    QTimer retry_timer;
    QTimer redraw_timer;
    MapBgfxHudCanvas shapes;
    MapBgfxHudTextCache atlas;
    MapBgfxHudGpu shapes_gpu;
    MapBgfxHudCanvas text;
    MapBgfxGlyphAtlas glyphs{GlyphAtlasExtent};
    MapBgfxLabelGpu text_gpu;
    std::uint32_t clear_color = 0x000000ffu;
    QSize allocated_pixels;
    // Swap chain flags (MSAA level) the owned back buffer was created with.
    std::uint32_t allocated_swap_chain_flags = 0;
    std::uint16_t view_id = 0;
    std::uint64_t device_generation = 0;
    bool attached = false;
    bool gpu_initialized = false;
    bool failed = false;
};

#endif // AOWIS_BGFX_CANVAS_VIEW_H
