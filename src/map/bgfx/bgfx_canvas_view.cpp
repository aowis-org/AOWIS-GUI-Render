#include "map/bgfx/bgfx_canvas_view.h"

#include "map/bgfx/bgfx_antialiasing.h"
#include "map/bgfx/bgfx_device_manager.h"
#include "map/bgfx/bgfx_qt_native_surface.h"
#include "map/bgfx/bgfx_window_device.h"

#include <QDebug>
#include <QEvent>
#include <QPlatformSurfaceEvent>
#include <QScreen>
#include <QSurface>
#include <QWindow>

#include <algorithm>
#include <limits>

namespace
{
constexpr int kRetryIntervalMs = 350;
// bgfx presents a submission with the next frame: a static canvas needs a
// second one.
constexpr int kSecondFrameDelayMs = 30;
constexpr std::uint32_t kTransientVertexBytes = 16u << 20;
constexpr std::uint32_t kTransientIndexBytes = 8u << 20;

std::uint16_t targetDimension(int value)
{
    return std::uint16_t(std::clamp(value, 1, int(std::numeric_limits<std::uint16_t>::max())));
}

bool secondarySwapChainsSupported()
{
    const bgfx::Caps *caps = bgfx::getCaps();
    return caps != nullptr && (caps->supported & BGFX_CAPS_SWAP_CHAIN) != 0;
}
}

BgfxCanvasView::BgfxCanvasView(BgfxCanvasViewHost *host, const QString &name, QObject *parent)
    : QObject(parent), host(host), name(name), atlas(ShapeAtlasExtent)
{
    this->retry_timer.setInterval(kRetryIntervalMs);
    connect(&this->retry_timer, &QTimer::timeout, this, [this]() { checkAvailability(); });
    this->redraw_timer.setSingleShot(true);
    connect(&this->redraw_timer, &QTimer::timeout, this, [this]() { render(); });
}

BgfxCanvasView::~BgfxCanvasView()
{
    this->retry_timer.stop();
    this->redraw_timer.stop();
    shutdownOwnedDevice();
    detach();
    if (this->native_window == nullptr)
        return;
    this->native_window->removeEventFilter(this);
    // Once embedded, the host's window container owns it.
    if (this->native_window->parent() == nullptr)
        delete this->native_window.data();
}

QWindow *BgfxCanvasView::window() const
{
    return this->native_window;
}

void BgfxCanvasView::show()
{
    if (this->failed)
        return;
    if (!this->retry_timer.isActive())
        this->retry_timer.start();
    checkAvailability();
}

void BgfxCanvasView::hide()
{
    this->retry_timer.stop();
    this->redraw_timer.stop();
    shutdownOwnedDevice();
    detach();
    if (this->native_window != nullptr)
        this->host->canvasShowWindow(false);
}

void BgfxCanvasView::requestRedraw()
{
    if (this->attached && this->host->canvasVisible() && !this->redraw_timer.isActive())
        this->redraw_timer.start(0);
}

void BgfxCanvasView::setClearColor(std::uint32_t rgba)
{
    this->clear_color = rgba;
    requestRedraw();
}

// The GPU path does not work here: once and for all, the host's fallback.
void BgfxCanvasView::fail(const char *reason)
{
    this->failed = true;
    this->retry_timer.stop();
    qWarning().noquote().nospace() << this->name << ": " << reason << "; using the fallback";
    this->host->canvasShowWindow(false);
}

void BgfxCanvasView::checkAvailability()
{
    if (this->failed || !this->host->canvasVisible())
        return;
    BgfxDeviceManager &device = BgfxDeviceManager::shared();
    // The first window becomes the default framebuffer and needs no secondary
    // swapchain. Capabilities exist only while a device does.
    if (device.hasOwner() && !device.owns(this) && !secondarySwapChainsSupported())
    {
        fail("secondary swapchains are not supported");
        return;
    }
    if (this->attached)
    {
        if (device.isCurrent(this, this->device_generation)
            && device.frames().views(this).valid() && device.targets().contains(this))
            return;
        // A stale generation must never destroy handles on the new one.
        detach();
    }
    if (this->native_window == nullptr)
    {
        this->native_window = new QWindow();
        this->native_window->setSurfaceType(QSurface::OpenGLSurface);
        this->native_window->setTitle(this->name);
        this->native_window->installEventFilter(this);
    }
    this->host->canvasShowWindow(true);
    QTimer::singleShot(0, this, [this]() { tryAttach(); });
}

QSize BgfxCanvasView::targetPixels() const
{
    if (this->native_window == nullptr)
        return QSize(1, 1);
    const qreal ratio = this->native_window->devicePixelRatio();
    return QSize(std::max(1, qRound(this->native_window->width() * ratio)),
                 std::max(1, qRound(this->native_window->height() * ratio)));
}

std::uint32_t BgfxCanvasView::swapChainFlags() const
{
    return bgfxMsaaSwapChainFlag(this->host->canvasAntialiasingSamples());
}

bool BgfxCanvasView::startDevice()
{
    BgfxDeviceManager &device = BgfxDeviceManager::shared();
    if (!device.prepareFor(this))
        return false;
    const BgfxNativeSurface surface = BgfxQtNativeSurface::capture(this->native_window);
    if (!surface.valid())
        return false;

    const QByteArray log_name = this->name.toUtf8();
    BgfxWindowDevice::Request request;
    request.owner = this;
    request.name = log_name.constData();
    surface.configurePrimary(&request.settings);
    request.settings.reset = BgfxWindowDevice::ResetFlags;
    request.settings.swapChain.flags = swapChainFlags();
    request.settings.limits.maxTransientVbSize = kTransientVertexBytes;
    request.settings.limits.maxTransientIbSize = kTransientIndexBytes;
    request.visibility = [this]() { return this->host->canvasVisible(); };
    request.retire = [this]() { shutdownOwnedDevice(); };
    if (!BgfxWindowDevice::start(request))
        return false;
    this->allocated_swap_chain_flags = request.settings.swapChain.flags;
    qInfo().noquote().nospace() << this->name << ": started the device with "
                                << bgfx::getRendererName(bgfx::getRendererType());
    return true;
}

void BgfxCanvasView::shutdownOwnedDevice()
{
    BgfxDeviceManager &device = BgfxDeviceManager::shared();
    if (!device.owns(this))
        return;
    // Secondary clients must relinquish their resources before the primary
    // framebuffer is destroyed.
    if (!device.retireClients(this))
    {
        qWarning().noquote().nospace() << this->name << ": a secondary client refused to retire";
        return;
    }
    detach();
    if (!device.shutdown(this))
        qWarning().noquote().nospace() << this->name << ": device shutdown refused";
}

// The owner gives up its device generation: release shaders and swapchain
// while it is still alive, and try again once the old device is gone.
void BgfxCanvasView::retireFromDevice()
{
    detach();
    if (this->native_window != nullptr)
        this->host->canvasShowWindow(false);
    if (!this->host->canvasVisible())
        return;
    if (!this->retry_timer.isActive())
        this->retry_timer.start();
    QTimer::singleShot(0, this, [this]() { checkAvailability(); });
}

void BgfxCanvasView::tryAttach()
{
    if (this->attached || this->failed || this->native_window == nullptr
        || !this->native_window->isExposed() || !this->host->canvasVisible())
        return;
    BgfxDeviceManager &device = BgfxDeviceManager::shared();
    if (!device.hasOwner() && !startDevice())
    {
        fail("the bgfx device could not be started");
        return;
    }
    const bool primary = device.owns(this);
    if (!primary && !secondarySwapChainsSupported())
    {
        fail("secondary swapchains are not supported");
        return;
    }
    if (!attach(primary))
        return;
    this->attached = true;
    this->retry_timer.stop();
    qInfo().noquote().nospace() << this->name << ": attached as view " << this->view_id
                                << (primary ? " (device owner)" : " (secondary swapchain)");
    requestRedraw();
    QTimer::singleShot(kSecondFrameDelayMs, this, [this]() { requestRedraw(); });
}

// Gives back a device lease or client registration taken by attach().
void BgfxCanvasView::leaveDevice(bool primary)
{
    if (primary)
        shutdownOwnedDevice();
    else
        BgfxDeviceManager::shared().unregisterClient(this, this->device_generation);
    this->device_generation = 0;
}

// Reserves the view, the render target and the GPU resources. On false
// everything is released again; without fail() the timer retries.
bool BgfxCanvasView::attach(bool primary)
{
    BgfxDeviceManager &device = BgfxDeviceManager::shared();
    const BgfxNativeSurface surface = BgfxQtNativeSurface::capture(this->native_window);
    if (!surface.valid())
        return false;
    this->device_generation = device.generation();
    if (!primary && !device.registerClient(this, this->device_generation,
                                           [this]() { retireFromDevice(); }))
    {
        this->device_generation = 0;
        return false;
    }
    const BgfxFrameCoordinator::ViewRange views = device.frames().reserve(this, 1);
    if (!views.valid())
    {
        leaveDevice(primary);
        return false;
    }
    const bool target_ready = primary
        ? device.targets().attachDefault(this, views.first)
        : device.targets().attachWindow(this, views.first, surface, true);
    if (!target_ready)
    {
        device.frames().release(this);
        leaveDevice(primary);
        fail("the render target could not be attached");
        return false;
    }
    if (!this->shapes_gpu.initialize() || !this->text_gpu.initialize())
    {
        this->shapes_gpu.release();
        this->text_gpu.release();
        device.targets().release(this);
        device.frames().release(this);
        leaveDevice(primary);
        fail("the shape or text shader is not available");
        return false;
    }
    this->gpu_initialized = true;
    this->allocated_pixels = targetPixels();
    this->view_id = views.first;
    return true;
}

void BgfxCanvasView::detach()
{
    if (!this->attached && !this->gpu_initialized)
        return;
    BgfxDeviceManager &device = BgfxDeviceManager::shared();
    if (device.isCurrent(this, this->device_generation))
    {
        if (this->gpu_initialized)
        {
            this->shapes_gpu.release();
            this->text_gpu.release();
        }
        device.targets().release(this);
        device.frames().release(this);
        if (!device.owns(this))
            device.unregisterClient(this, this->device_generation);
    }
    else
    {
        // The old device is gone; deleting its handles on a replacement is
        // invalid. Discard their CPU-side wrappers. The glyph atlas is CPU
        // data: kept, and uploaded whole to the new texture.
        this->shapes_gpu = MapBgfxHudGpu();
        this->atlas = MapBgfxHudTextCache(ShapeAtlasExtent);
        this->text_gpu = MapBgfxLabelGpu();
    }
    this->gpu_initialized = false;
    this->attached = false;
    this->allocated_pixels = QSize();
    this->view_id = 0;
    this->device_generation = 0;
}

// Follows the window's size and the antialiasing setting. Only the device
// owner's back buffer carries MSAA; a secondary swapchain framebuffer has
// none. false: this frame cannot be drawn.
bool BgfxCanvasView::synchronizeSwapChain()
{
    BgfxDeviceManager &device = BgfxDeviceManager::shared();
    const QSize pixels = targetPixels();
    const std::uint32_t flags = swapChainFlags();
    const bool primary = device.owns(this);
    if (pixels == this->allocated_pixels
        && (!primary || flags == this->allocated_swap_chain_flags))
        return true;
    const BgfxNativeSurface surface = BgfxQtNativeSurface::capture(this->native_window);
    if (primary)
    {
        if (!surface.valid())
            return false;
        bgfx::SwapChain swap_chain = surface.swapChain();
        swap_chain.flags = flags;
        bgfx::reset(BgfxWindowDevice::ResetFlags, &swap_chain);
        this->allocated_swap_chain_flags = flags;
    }
    else if (!device.targets().resizeWindow(this, surface))
    {
        // Not possible in place: release the target, let one frame destroy it
        // (a window can have only one swapchain), and attach the window again.
        device.targets().release(this);
        device.frames().renderAndPresent({{this, {}}});
        if (!surface.valid()
            || !device.targets().attachWindow(this, this->view_id, surface, true))
        {
            qWarning().noquote().nospace() << this->name
                << ": the secondary swapchain could not be resized";
            detach();
            this->host->canvasShowWindow(false);
            this->retry_timer.start();
            return false;
        }
    }
    this->allocated_pixels = pixels;
    return true;
}

void BgfxCanvasView::render()
{
    if (!this->attached || !this->host->canvasVisible() || this->native_window == nullptr
        || !this->native_window->isExposed())
        return;
    BgfxDeviceManager &device = BgfxDeviceManager::shared();
    if (!device.isCurrent(this, this->device_generation)
        || !device.frames().views(this).valid())
    {
        detach();
        this->host->canvasShowWindow(false);
        return;
    }
    if (!synchronizeSwapChain())
        return;
    const qreal ratio = this->native_window->devicePixelRatio();
    this->atlas.setDevicePixelRatio(ratio);
    if (this->native_window->screen() != nullptr)
        this->atlas.setLogicalDpi(this->native_window->screen()->logicalDotsPerInch());

    const BgfxCanvasViewHost::Frame frame{&this->shapes, &this->atlas, &this->text, &this->glyphs};
    bool text_waiting = this->host->buildCanvas(frame);
    // The atlas may evict while building: once more with fresh texel
    // references (the glyph atlas never evicts during a build).
    if (this->atlas.evictedSinceFrameStart())
        text_waiting = this->host->buildCanvas(frame);

    const QSizeF size = this->host->canvasLogicalSize();
    bgfx::setViewRect(this->view_id, 0, 0, targetDimension(this->allocated_pixels.width()),
                      targetDimension(this->allocated_pixels.height()));
    bgfx::setViewMode(this->view_id, bgfx::ViewMode::Sequential);
    bgfx::setViewClear(this->view_id, BGFX_CLEAR_COLOR | BGFX_CLEAR_DEPTH, this->clear_color);
    bgfx::setViewTransform(this->view_id, nullptr, nullptr);
    bgfx::touch(this->view_id);
    this->shapes_gpu.uploadAtlas(&this->atlas);
    this->shapes_gpu.draw(this->view_id, this->shapes, size);
    // Text on top; no halo, the shapes are its background.
    this->text_gpu.uploadAtlas(&this->glyphs);
    this->text_gpu.draw(this->view_id, this->text, size, 0x00000000u, 0.0, ratio);
    // A hidden map keeps its view reservation, and present() refuses several
    // registered clients: submit through the shared entry point. Reserved
    // views need not draw in every frame.
    if (!device.frames().renderAndPresent({{this, {}}}))
        qWarning().noquote().nospace() << this->name << ": the frame coordinator refused the frame";
    if (text_waiting)
        requestRedraw();
}

bool BgfxCanvasView::eventFilter(QObject *watched, QEvent *event)
{
    if (watched != this->native_window)
        return QObject::eventFilter(watched, event);
    switch (event->type())
    {
        case QEvent::PlatformSurface:
            if (static_cast<QPlatformSurfaceEvent *>(event)->surfaceEventType()
                == QPlatformSurfaceEvent::SurfaceAboutToBeDestroyed)
            {
                // The swapchain must go before its native window does.
                shutdownOwnedDevice();
                detach();
            }
            return false;
        case QEvent::Expose:
        case QEvent::Resize:
            QTimer::singleShot(0, this, [this]() { tryAttach(); requestRedraw(); });
            return false;
        case QEvent::MouseButtonPress:
        case QEvent::MouseButtonRelease:
        case QEvent::MouseMove:
        case QEvent::MouseButtonDblClick:
        case QEvent::Wheel:
        case QEvent::KeyPress:
        case QEvent::KeyRelease:
            this->host->canvasInputEvent(event);
            return true;
        default:
            return QObject::eventFilter(watched, event);
    }
}
