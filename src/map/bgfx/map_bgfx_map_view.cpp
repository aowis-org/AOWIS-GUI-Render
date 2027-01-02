#include "map/bgfx/map_bgfx_map_view.h"
#include "map/render/map_globe_figure_preview.h"
#include "map/render/map_globe_character_breath.h"
#include "map/render/map_caps_lock.h"
#include "map/bgfx/map_bgfx_ground_depth.h"
#include "map/bgfx/map_bgfx_hillshade_light.h"
#include <functional>
#include <optional>
#include <span>
#include "map/bgfx/map_bgfx_2d_snapshot_adapter.h"
#include "map/core/map_input_focus_policy.h"
#include "map/core/map_input_focus_window.h"
#include "map/core/map_benchmark_key_filter.h"

#include "map/bgfx/bgfx_antialiasing.h"
#include "map/bgfx/bgfx_device_manager.h"
#include "map/bgfx/bgfx_qt_native_surface.h"
#include "map/bgfx/bgfx_window_device.h"
#include "map/bgfx/map_bgfx_backend.h"
#include "map/core/map_model.h"
#include "map/data/map_terrain_repository.h"
#include "map/data/map_tile_repository.h"
#include "map/bgfx/map_bgfx_2d_picking.h"
#include "map/bgfx/map_bgfx_layer_visibility.h"
#include "map/render/map_globe_vertical_transform.h"
#include "map/render/map_globe_vehicle_spawn.h"
#include "map/render/map_globe_vehicle_access.h"
#include "map/render/map_globe_vehicle_shadow.h"
#include "map/render/map_terrain_mesh_scheduler.h"
#include "map/render/map_render_diagnostics.h"
#include "map/render/map_tile_streaming_policy.h"
#include "map/bgfx/map_bgfx_2d_symbology.h"
#include "map/render/map_icon_atlas.h"
#include "network/infrastructure_entity_traits.h"
#include "network/network_symbology_rendering.h"

#include <QByteArray>
#include <QDebug>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSaveFile>
#include <QGuiApplication>
#include <QFocusEvent>
#include <QFont>
#include <QHideEvent>
#include <QKeyEvent>
#include <QInputMethodEvent>
#include <QMouseEvent>
#include <QPalette>
#include <QPlatformSurfaceEvent>
#include <QPixmap>
#include <QRandomGenerator>
#include <QResizeEvent>
#include <QScreen>
#include <QShowEvent>
#include <QTimer>
#include <QWheelEvent>
#include <QVector4D>
#include <QWindow>
#include <QtMath>

#include <bgfx/bgfx.h>

#include <algorithm>
#include <array>
#include <iterator>
#include <cmath>
#include <numbers>
#include <cstdint>
#include <utility>
#include <vector>

#ifdef Q_OS_WASM
#include <emscripten/emscripten.h>
#include <emscripten/html5.h>

// Resolve the independent canvas within Qt's shadow-root screen, as tested
// by the existing bgfx probe. Emscripten also needs this alias for reset().
EM_JS(int, aowisBgfxMapPrepare, (), {
    const bridge = window.aowisBgfxMap;
    if (!bridge || !bridge.prepare() || !bridge.attach()
        || typeof specialHTMLTargets === 'undefined')
        return 0;
    specialHTMLTargets['!aowis-bgfx-map'] = bridge.canvas();
    return 1;
});
EM_JS(void, aowisBgfxMapGeometry, (int x, int y, int w, int h, int visible), {
    window.aowisBgfxMap?.geometry(x, y, w, h, Boolean(visible));
});
// Latest uncaught browser error recorded by index.html, written as UTF-8
// into buffer (NUL-terminated, truncated to capacity). Uses only HEAPU8 so
// it does not depend on optional Emscripten string helpers being linked.
EM_JS(int, aowisLastBrowserError, (char *buffer, int capacity), {
    const errors = window.aowisRecentErrors;
    const text = Array.isArray(errors) && errors.length > 0 ? errors[errors.length - 1] : "";
    const bytes = new TextEncoder().encode(String(text));
    const length = Math.min(bytes.length, capacity - 1);
    for (let index = 0; index < length; ++index)
        HEAPU8[buffer + index] = bytes[index];
    HEAPU8[buffer + length] = 0;
    return length;
});
EM_JS(void, aowisBgfxMapRemove, (), {
    if (typeof specialHTMLTargets !== 'undefined')
        delete specialHTMLTargets['!aowis-bgfx-map'];
    window.aowisBgfxMap?.remove();
});
#endif

namespace {
// Direct3D, Vulkan and Metal have depths from 0 to 1, OpenGL from -1 to 1.
bool deviceDepthFromZero()
{
    const bgfx::Caps *const caps = bgfx::getCaps();
    return caps != nullptr && !caps->homogeneousDepth;
}

// By column, from the camera's OpenGL matrix.
std::array<float, 16> deviceDepthMatrix(const QMatrix4x4 &view_projection)
{
    std::array<float, 16> matrix;
    std::copy_n(view_projection.constData(), matrix.size(), matrix.begin());
    if (deviceDepthFromZero())
        for (std::size_t column = 0; column < 4; ++column)
            matrix[4 * column + 2] = 0.5f * (matrix[4 * column + 2] + matrix[4 * column + 3]);
    return matrix;
}

// Main, heatmap bakes, vehicle silhouette atlas, minimap, ambient occlusion (2), Panini.
constexpr uint16_t kMapBgfxViewCount = 6 + MapBgfxGlobeSurface::HeatmapPageCount;
// Room for the editor overlay (one icon quad per visible node) on top of the
// HUD and imagery: bgfx's defaults are 6 MiB vertices / 2 MiB indices.
constexpr uint32_t kTransientVertexBytes = 16u << 20;
constexpr uint32_t kTransientIndexBytes = 8u << 20;
// Tile uploads involve bgfx texture updates, including atlas gutters. While
// the camera is moving, spread newly arriving tiles across frames to avoid
// creating a large GPU transfer burst on top of interactive navigation.
// The original higher budgets remain in effect once the camera settles.
// The two environment overrides permit A/B measurements without rebuilding.
int tileUploadOverride(const char *name)
{
    bool valid = false;
    const int configured = qEnvironmentVariableIntValue(name, &valid);
    return valid && configured >= 1 && configured <= 32 ? configured : -1;
}

int imageryUploadBudget(bool globe, bool camera_moving)
{
    static const int two_d_override = tileUploadOverride("AOWIS_MAP_2D_TILE_UPLOAD_BUDGET");
    static const int globe_override = tileUploadOverride("AOWIS_MAP_3D_TILE_UPLOAD_BUDGET");
    return MapTileStreamingPolicy::uploadBudget(
        globe, camera_moving, globe ? globe_override : two_d_override);
}
// The back buffer's reset flags are BgfxWindowDevice::ResetFlags; the user's
// MSAA level goes in SwapChain::flags (currentSwapChainFlags()).
// MSAA is NOT used on WebGL: bgfx's OpenGL ES MSAA back buffer calls
// glFramebufferTexture2DMultisampleEXT (EXT_multisampled_render_to_texture),
// which WebGL does not provide. The function pointer stays NULL and the first
// frame traps with "RuntimeError: null function" inside
// RendererContextGL::submit(). The browser multisamples the canvas instead:
// the WebGL context is created with antialias=true (createBrowserContext()).
// Fallback when the platform reports no usable refresh rate.
constexpr double kFallbackRefreshHz = 60.0;
#ifdef Q_OS_WASM
// The WebGL 2 context for the map canvas, created here instead of by bgfx
// (bgfx hard-codes antialias=false for the contexts it creates). bgfx adopts
// it through Init::platformData.context and destroys it on bgfx::shutdown().
// Opaque canvas (alpha=false), depth + stencil for the default framebuffer,
// browser multisampling for antialiased line and marker edges below a device
// pixel ratio of 1.75.
EMSCRIPTEN_WEBGL_CONTEXT_HANDLE createBrowserContext()
{
    EmscriptenWebGLContextAttributes attributes;
    emscripten_webgl_init_context_attributes(&attributes);
    attributes.majorVersion = 2;
    attributes.minorVersion = 0;
    attributes.alpha = false;
    attributes.depth = true;
    attributes.stencil = true;
    // Multisampling quadruples fill and adds a resolve per frame; at a
    // device pixel ratio of 2 and more the physical pixels are small enough
    // that edges look smooth without it (and the map has 4x the pixels).
    attributes.antialias = emscripten_get_device_pixel_ratio() < 1.75;
    // Laptops with two GPUs: the map wants the fast one.
    attributes.powerPreference = EM_WEBGL_POWER_PREFERENCE_HIGH_PERFORMANCE;
    attributes.premultipliedAlpha = false;
    attributes.enableExtensionsByDefault = true;
    return emscripten_webgl_create_context("!aowis-bgfx-map", &attributes);
}

// requestAnimationFrame loops cannot be cancelled from C++. A loop is only
// valid while its generation matches; stop/restart/destruction bump it, so a
// stale callback returns EM_FALSE instead of touching a dead surface or
// running a second loop in parallel.
MapBgfxMapView *g_bgfx_frame_loop_surface = nullptr;
quintptr g_bgfx_frame_loop_generation = 0;
#endif
}

MapBgfxMapView::MapBgfxMapView(MapModel *model, MapBgfxMapViewHost *view_host,
                               RenderTarget target, QObject *parent)
    : QObject(parent), render_target(target), host(view_host), map_model(model),
      terrain_navigation(model)
{
    Q_ASSERT(this->map_model != nullptr);
    Q_ASSERT(this->host != nullptr);
    // Qt's native handles (AOWIS::RenderQtSurface); a host may override it.
    this->native_surface_capture = [](QWindow *window)
    {
        return BgfxQtNativeSurface::capture(window);
    };
    setObjectName(QStringLiteral("aowis-bgfx-map-view"));
    this->camera_state = this->map_model->cameraViewState();
    this->globe_surface = std::make_unique<MapBgfxGlobeSurface>(this->map_model);
    // Rays and the visible terrain LOD come from the meshes the globe draws.
    this->terrain_navigation.setSurfacePreparation(&this->globe_surface->preparation());
    this->terrain_physics.setFigureParts([this](int person) { return figureParts(person); });
    // --- Globe network (slice 3) --------------------------------------------
    // X-Ray classifies the network against the DEM the globe shows; the
    // network follows the shared vertical transform (exaggeration, ground
    // offset) of the terrain.
    this->globe_network.setTerrainElevationResolver(
        [this](const CoordinateWGS84 &coordinate, double *elevation_m, double *cell_size_m)
    {
        return this->terrain_navigation.terrainElevationAtCoordinate(coordinate, elevation_m, cell_size_m);
    });
    // Demand points (no elevation in the model) lie on the terrain as drawn.
    this->globe_network.setSurfaceHeightResolver(
        [this](const CoordinateWGS84 &coordinate, double *height_m)
    {
        return this->terrain_navigation.drawnSurfaceHeightAtCoordinate(coordinate, height_m);
    });
    this->globe_network.setGroundOffsetM(this->map_model->view3dNetworkGroundOffsetM());
    this->globe_network.setVerticalExaggeration(this->map_model->view3dVerticalExaggeration());
    this->globe_network.setUndergroundMode(this->underground_mode);
    connect(this->map_model, &MapModel::view3dNetworkGroundOffsetChanged, this, [this](double offset_m)
    {
        this->globe_network.setGroundOffsetM(offset_m);
        requestRedraw();
    });
    // --- Terrain-aware globe camera (slice 2), as the QRhi globe ----------
    // The orbit rig follows the DEM under the eye. Camera changes take a
    // filter step at once (and request the DEM tile under the eye); the
    // frame loop continues while it settles (renderFrameAt()). The height
    // offsets change the camera state, so they present frames by themselves.
    connect(this->map_model, &MapModel::viewModeChanged, this, [this](MapViewMode view_mode)
    {
        if (!this->globe_ready)
            return;
        this->terrain_navigation.stopFollowing();
        // Heatmap markers exist only on the globe.
        syncGlobeHeatmap();
        if (view_mode == MapViewMode::Globe)
        {
            // Window selection from scratch for the camera entering now.
            this->globe_surface->invalidateTerrainView();
            syncGlobeCameraHeight(true);
        }
        else
        {
            this->map_model->setViewGlobeCameraCollisionLiftM(0.0);
            // No X-Ray classification outside the globe.
            this->globe_underground_refresh_requested = false;
            ++this->globe_underground_refresh_generation;
        }
    });
    connect(this->map_model, &MapModel::centerChangedWGS84, this, [this]
    {
        // A network fit can move the centre before it sets the final
        // distance: while the one-shot prime is pending, request the DEM of
        // this centre at once; viewGlobeCameraChanged consumes the prime.
        const bool prime_terrain = this->globe_terrain_prime_pending
            && this->terrain_repository != nullptr && this->globe_ready
            && this->map_model->viewMode() == MapViewMode::Globe;
        syncGlobeCameraHeight(true);
        if (prime_terrain)
            this->globe_surface->requestTerrainForCurrentView(globeViewportSize());
    });
    connect(this->map_model, &MapModel::viewGlobeCameraChanged, this, [this]
    {
        // A walk may end and restart before the next presented frame.
        const std::optional<MapGlobeEyePose> &pose = this->map_model->globeEyePose();
        if (!pose || !pose->ground_walk || this->map_model->viewMode() != MapViewMode::Globe)
        {
            finishPlacingPerson(false);
            this->terrain_physics.reset();
        }
        const bool prime_terrain = this->globe_terrain_prime_pending
            && this->terrain_repository != nullptr && this->globe_ready
            && this->map_model->viewMode() == MapViewMode::Globe;
        if (prime_terrain)
            this->globe_terrain_prime_pending = false;
        syncGlobeCameraHeight(true);
        if (prime_terrain)
            this->globe_surface->requestTerrainForCurrentView(globeViewportSize());
        // Other terrain under the network: classify again once it settled.
        if (this->underground_mode == MapUndergroundMode::XRay)
        {
            this->globe_underground_refresh_requested = true;
            scheduleGlobeUndergroundRefresh();
        }
    });
    connect(this->map_model, &MapModel::view3dNavigationStateChanged, this,
            [this](MapView3dNavigationState state)
    {
        if (!this->globe_ready || this->map_model->viewMode() != MapViewMode::Globe)
            return;
        this->terrain_navigation.stopFollowing();
        // Entering an orbit pivots on the terrain the crosshair ray hits.
        // The re-anchor keeps the eye exactly in place (the rig only changes
        // which point on the crosshair ray it turns around), so the map does
        // not jump before the first orbit delta; the orbit's camera changes
        // then drive the collision lift.
        if (state == MapView3dNavigationState::Rotate)
        {
            this->terrain_navigation.anchorOrbitAtCrosshair();
            return;
        }
        // Its end resumes terrain following (state machine:
        // MapGlobeTerrainNavigation). Orbit: the target slides along the same
        // ray to following's height first (eye unchanged). Free look keeps
        // its target; the follow step below captures its height above the
        // ground, so panning keeps the eye's height over the terrain.
        if (this->map_model->viewGlobeCameraMode() == MapGlobeCameraMode::Orbit)
            this->terrain_navigation.releaseOrbitAnchor();
        syncGlobeCameraHeight(true);
    });
    connect(this->map_model, &MapModel::view3dVerticalExaggerationChanged, this, [this](double)
    {
        // Every terrain mesh is rebuilt with the new exaggeration (vertex
        // patches), the network is placed again; the rig follows the
        // exaggerated height under the eye.
        this->globe_surface->invalidateTerrain();
        this->globe_network.setVerticalExaggeration(this->map_model->view3dVerticalExaggeration());
        syncGlobeCameraHeight(false);
        requestRedraw();
    });
    // A provider switch reuses the same tile ids for different pixels. The
    // new imagery must be drawn at once (on-demand rendering): tiles already
    // in the repository cache arrive without any signalTileAvailable.
    connect(this->map_model, &MapModel::providerChanged, this, [this](MapProvider)
    {
        if (this->initialized)
            this->imagery_gpu.clearTextures();
        this->imagery_layout_key = 0;
        this->imagery_requests_dirty = true;
        // The new provider's tiles go out at once: the old provider's queued
        // requests are dropped and its transfers in flight no longer hold
        // the request slots (both map tabs share the repository; the
        // sources are the same for both, as their providers are synced).
        if (this->tile_repository != nullptr)
        {
            QSet<QString> wanted_sources;
            for (int zoom = MapModel::MinZoom; zoom <= MapModel::MaxTileZoom; ++zoom)
                wanted_sources.insert(this->map_model->tileSourcePath(zoom));
            this->tile_repository->supersedeTileSources(wanted_sources);
        }
        // The globe's window tiles carry provider-specific imagery keys:
        // without this it kept drawing the old provider's cached tiles.
        this->globe_surface->providerChanged();
        requestRedraw();
    });
    // HUD font from the host; images, navigation keys and the scale bar
    // come from the host through the setters (setHudImages() ...).
    this->hud.setFont(this->host->mapViewFont());
    this->hud_clock.start();
    this->debug_overlay_enabled = qEnvironmentVariableIntValue("AOWIS_BGFX_DEBUG") != 0;
    if (this->debug_overlay_enabled && MapRenderDiagnostics::enabled())
        qWarning() << "2D performance diagnostics: AOWIS_BGFX_DEBUG forces continuous redraws;"
                      " disable it for normal frame pacing measurements";
    this->frame_timer.setTimerType(Qt::PreciseTimer);
    connect(&this->frame_timer, &QTimer::timeout, this, &MapBgfxMapView::renderFrame);

    if (this->render_target == RenderTarget::HostContext)
    {
        // No frame loop of its own: whatever changes the picture asks the
        // host for a frame (requestRedraw() -> hostFrameRequested()),
        // including camera changes the host's gestures make on the model.
        connect(this->map_model, &MapModel::view2dContinuousZoomChanged, this,
                [this](double) { requestRedraw(); });
        connect(this->map_model, &MapModel::centerChangedWGS84, this,
                [this](CoordinateWGS84) { requestRedraw(); });
        connect(this->map_model, &MapModel::viewGlobeCameraChanged, this,
                [this]() { requestRedraw(); });
        connect(this->map_model, &MapModel::viewGlobeTerrainHeightChanged, this,
                [this]() { requestRedraw(); });
        connect(this->map_model, &MapModel::viewModeChanged, this,
                [this](MapViewMode) { requestRedraw(); });
    }

#ifndef Q_OS_WASM
    if (this->render_target == RenderTarget::NativeWindow)
        createNativeWindow();
#endif
}

#ifndef Q_OS_WASM
void MapBgfxMapView::createNativeWindow()
{
    // The host embeds this window (QWidget::createWindowContainer() or a
    // QQuickItem) and owns it from then on.
    this->native_window = new QWindow();
    // The embedded native QWindow receives its own key and pointer events;
    // they are routed here (eventFilter()).
    this->native_window->installEventFilter(this);
#if !defined(Q_OS_ANDROID) && !defined(Q_OS_IOS)
    if (qEnvironmentVariableIntValue("AOWIS_GLOBE_BENCHMARK") == 1)
    {
        // The embedded QWindow and the host widget can exchange keyboard
        // focus. Reserve B at application level before host shortcuts run,
        // but only for the visible globe in its own focused window.
        this->benchmark_key_filter = new MapBenchmarkKeyFilter(
            [this](QObject *receiver) { return globeBenchmarkInputScope(receiver); },
            [this](QKeyEvent *key) { return handleGlobeBenchmarkKey(key); }, this);
        QCoreApplication::instance()->installEventFilter(this->benchmark_key_filter);
    }
#endif
    // The surface type only decides what Qt prepares for the native view.
    // macOS: bgfx selects Metal there, which needs a CAMetalLayer-backed
    // NSView. Elsewhere one HWND / X11 window / wl_surface serves OpenGL,
    // Vulkan and Direct3D alike.
#ifdef Q_OS_MACOS
    this->native_window->setSurfaceType(QSurface::MetalSurface);
#else
    this->native_window->setSurfaceType(QSurface::OpenGLSurface);
#endif
}

bool MapBgfxMapView::focusLossIsInternalPointerRouting() const
{
    // A press on the map routes keyboard focus (host->
    // mapViewFocusNavigationInput(): activate the top-level, focus the host
    // widget, activate the native window). On Windows each of those steps
    // moves Win32 focus between the top-level HWND and the embedded child
    // HWND, and the resulting FocusOut / WindowDeactivate (on the native
    // window) and QWidget FocusOut (on the host) arrive AFTER the press was
    // already delivered. Treating them as focus loss cancelled the drag that
    // press had just started: the map tracked the pointer but never panned.
    //
    // Internal routing: a button is held (the drag is in progress, the OS
    // keeps the implicit mouse grab on the native window regardless of
    // keyboard focus) and the new focus window is still inside the native
    // window's own top-level window. Focus leaving the top-level (another
    // application, a popup / dialog window) or any loss without a held
    // button (held navigation keys) still cancels as before.
    if (this->native_window == nullptr)
        return false;
    if (QGuiApplication::mouseButtons() == Qt::NoButton)
        return false;
    const bool internal = mapInputFocusWithin(this->native_window);
    if (MapRenderDiagnostics::enabled())
        qInfo() << "AOWIS map input: focus change during pointer press"
                << (internal ? "kept (internal routing)" : "cancels navigation")
                << "focus window" << QGuiApplication::focusWindow();
    return internal;
}
#endif

MapBgfxMapView::~MapBgfxMapView()
{
    if (this->benchmark_key_filter != nullptr)
    {
        delete this->benchmark_key_filter;
        this->benchmark_key_filter = nullptr;
    }
    if (MapRenderDiagnostics::enabled())
        qInfo() << "AOWIS map shutdown: bgfx surface destructor starting";
    stopFrameLoop();
    // Nobody waits for figures that are still being read.
    for (const std::pair<const QString, std::unique_ptr<PlayerFigure>> &one : this->figure_templates)
        one.second->clear();
    this->player_template.clear();
    this->player_figure.clear();
#ifdef Q_OS_WASM
    if (g_bgfx_frame_loop_surface == this)
        g_bgfx_frame_loop_surface = nullptr;
#endif
    if (this->initialized)
    {
        if (this->render_target == RenderTarget::HostContext)
            qWarning() << "bgfx map: destroyed before releaseHostContext(); "
                          "releasing GPU resources outside the host's render pass";
        shutdownBackend();
    }
#ifdef Q_OS_WASM
    // The canvas is shared; only the last surface removes it.
    if (!BgfxDeviceManager::shared().hasOwner())
        aowisBgfxMapRemove();
#endif
#ifndef Q_OS_WASM
    // A host that embedded the native window (QWidget::createWindowContainer()
    // reparents it) owns it; one that never did leaves it to the view.
    if (this->native_window != nullptr && this->native_window->parent() == nullptr)
    {
        this->native_window->removeEventFilter(this);
        delete this->native_window;
        this->native_window = nullptr;
    }
#endif
    if (MapRenderDiagnostics::enabled())
        qInfo() << "AOWIS map shutdown: bgfx surface destructor completed";
}

void MapBgfxMapView::setNavigationHandlers(NavigationKeyHandler press,
                                           NavigationKeyHandler release,
                                           std::function<void()> cancel)
{
    this->navigation_key_press = std::move(press);
    this->navigation_key_release = std::move(release);
    this->navigation_cancel = std::move(cancel);
}

void MapBgfxMapView::setNavigationWheelHandler(NavigationWheelHandler wheel)
{
    this->navigation_wheel = std::move(wheel);
}

void MapBgfxMapView::setNavigationFrameHandler(NavigationFrameHandler advance)
{
    this->navigation_frame = std::move(advance);
}

void MapBgfxMapView::setNativeWindowAcceptsFocus(bool accepts)
{
#ifndef Q_OS_WASM
    // Clicks must not activate the embedded window when the host keeps
    // keyboard focus elsewhere, or the top-level loses its focus widget
    // (and the editor's window shortcuts with it).
    if (this->native_window != nullptr)
        this->native_window->setFlag(Qt::WindowDoesNotAcceptFocus, !accepts);
#else
    Q_UNUSED(accepts)
#endif
}

bool MapBgfxMapView::eventFilter(QObject *watched, QEvent *event)
{
#ifndef Q_OS_WASM
#if defined(Q_OS_LINUX)
    for (int index = 0; index < int(this->three_view_probes.size()); ++index)
    {
        ThreeViewProbe &probe = this->three_view_probes[std::size_t(index)];
        if (watched != probe.window || probe.window == nullptr)
            continue;
        if (mapNativeInputFocusLost(event->type()))
            probe.dragging = false;
        if (event->type() == QEvent::Close)
        {
            probe.dragging = false;
            detachThreeViewProbe(index);
            return QObject::eventFilter(watched, event);
        }
        if (event->type() == QEvent::PlatformSurface)
        {
            const QPlatformSurfaceEvent *surface_event =
                static_cast<QPlatformSurfaceEvent *>(event);
            if (surface_event->surfaceEventType()
                == QPlatformSurfaceEvent::SurfaceAboutToBeDestroyed)
                detachThreeViewProbe(index);
        }
        if (event->type() == QEvent::Expose || event->type() == QEvent::Resize)
        {
            if (probe.window->isExposed())
                attachThreeViewProbe(index);
            requestRedraw();
        }
        if (event->type() == QEvent::MouseButtonPress)
        {
            QMouseEvent *mouse = static_cast<QMouseEvent *>(event);
            if (mouse->button() == Qt::LeftButton)
            {
                probe.dragging = true;
                probe.last_pointer = mouse->position();
                return true;
            }
        }
        if (event->type() == QEvent::MouseButtonRelease)
        {
            QMouseEvent *mouse = static_cast<QMouseEvent *>(event);
            if (mouse->button() == Qt::LeftButton)
            {
                probe.dragging = false;
                return true;
            }
        }
        if (event->type() == QEvent::MouseMove && probe.dragging)
        {
            QMouseEvent *mouse = static_cast<QMouseEvent *>(event);
            const QPointF movement = mouse->position() - probe.last_pointer;
            probe.camera.pan(movement.x(), movement.y());
            probe.last_pointer = mouse->position();
            requestRedraw();
            return true;
        }
        if (event->type() == QEvent::Wheel)
        {
            QWheelEvent *wheel = static_cast<QWheelEvent *>(event);
            const QPointF position = wheel->position();
            const double steps = double(wheel->angleDelta().y()) / 120.0;
            probe.camera.zoomAround(steps, position.x(), position.y(),
                                    probe.window->width(), probe.window->height());
            requestRedraw();
            return true;
        }
        return QObject::eventFilter(watched, event);
    }
    if (watched == this->multi_view_probe_window)
    {
        if (event->type() == QEvent::Close)
            detachMultiViewProbe();
        if (event->type() == QEvent::PlatformSurface)
        {
            const QPlatformSurfaceEvent *surface_event =
                static_cast<QPlatformSurfaceEvent *>(event);
            if (surface_event->surfaceEventType()
                == QPlatformSurfaceEvent::SurfaceAboutToBeDestroyed)
                detachMultiViewProbe();
        }
        if (event->type() == QEvent::Expose || event->type() == QEvent::Resize)
        {
            if (this->multi_view_probe_window != nullptr
                && this->multi_view_probe_window->isExposed())
                tryAttachMultiViewProbe();
            requestRedraw();
        }
        return QObject::eventFilter(watched, event);
    }
#endif
    // Platforms that destroy and recreate the whole native window announce
    // it here: bgfx must let go of the old surface first and start again on
    // the new one. This is only the fallback; Qt Wayland destroys the
    // wl_surface on reparent WITHOUT this event, so planned reparents
    // (fullscreen) go through suspendForNativeWindowChange() beforehand.
    if (watched == this->native_window && event->type() == QEvent::PlatformSurface)
    {
        const QPlatformSurfaceEvent *surface_event = static_cast<QPlatformSurfaceEvent *>(event);
        if (surface_event->surfaceEventType() == QPlatformSurfaceEvent::SurfaceAboutToBeDestroyed)
        {
            shutdownBackend();
        }
        else if (surface_event->surfaceEventType() == QPlatformSurfaceEvent::SurfaceCreated
                 && this->reinitialize_on_surface)
        {
            scheduleBackendRestart();
        }
    }
    // A suspended backend restarts once the (new) surface is on screen.
    // Exposed again (uncovered, restored): present a fresh frame.
    if (watched == this->native_window && event->type() == QEvent::Expose)
        requestRedraw();
    if (watched == this->native_window && event->type() == QEvent::Expose
        && this->reinitialize_on_surface && this->native_window->isExposed())
    {
        scheduleBackendRestart();
    }
    if (watched == this->native_window
        && mapNativeInputFocusLost(event->type())
        && !focusLossIsInternalPointerRouting())
    {
        if (this->navigation_cancel)
            this->navigation_cancel();
        this->hud.closePopup();
    }
    if (watched == this->native_window && (event->type() == QEvent::KeyPress || event->type() == QEvent::KeyRelease))
        noteCapsLock(*static_cast<QKeyEvent *>(event));
    if (watched == this->native_window && this->initialized)
    {
        if (event->type() == QEvent::ShortcutOverride
            && isGlobeBenchmarkKey(static_cast<QKeyEvent *>(event)))
        {
            event->accept();
            return true;
        }
        if (event->type() == QEvent::KeyPress && handleHudKeyPress(static_cast<QKeyEvent *>(event)))
            return true;
        if (event->type() == QEvent::KeyPress && this->navigation_key_press)
            return this->navigation_key_press(static_cast<QKeyEvent *>(event));
        if (event->type() == QEvent::KeyRelease)
            return handleKeyRelease(static_cast<QKeyEvent *>(event));
        // The native window fills this surface, which has the same geometry
        // as MapWidget in the stack, so the position is a valid anchor as-is.
        // The HUD sees the wheel first: over a HUD panel it scrolls a list
        // or is swallowed, never zooming the map underneath.
        if (event->type() == QEvent::Wheel && this->navigation_wheel)
        {
            QWheelEvent *wheel = static_cast<QWheelEvent *>(event);
            if (!handleHudWheelEvent(wheel))
                this->navigation_wheel(wheel);
            return true;
        }
        // Mouse: same coordinates as MapWidget for the same reason. A QWindow
        // receives every move (no mouse-tracking flag), and it receives the
        // moves/release of a drag that started on it (implicit grab).
        // Double clicks are forwarded unchanged (type DblClick) through the
        // press handler, so the receiver sees exactly the press + double-click
        // sequence Qt delivers to an ordinary QWidget.
        if ((event->type() == QEvent::MouseButtonPress
             || event->type() == QEvent::MouseButtonDblClick)
            && this->navigation_mouse_press)
        {
            // A click (on the map or a HUD element) must also bring keyboard
            // focus back to the map, otherwise zoom/pan keys keep going to
            // the previous widget.
            // A walker has the keys already and clicks to zoom: activating
            // windows again would only send focus losses, which end the walk.
            const std::optional<MapGlobeEyePose> &eye_pose = this->map_model->globeEyePose();
            const bool walker_has_keys = eye_pose && eye_pose->ground_walk
                && mapInputFocusWithin(this->native_window);
            if (!this->hud.walkingMenuOpen() && !walker_has_keys)
                this->host->mapViewFocusNavigationInput(Qt::MouseFocusReason);
            return this->navigation_mouse_press(static_cast<QMouseEvent *>(event));
        }
        if (event->type() == QEvent::MouseButtonRelease && this->navigation_mouse_release)
            return this->navigation_mouse_release(static_cast<QMouseEvent *>(event));
        if (event->type() == QEvent::MouseMove && this->navigation_mouse_move)
            return this->navigation_mouse_move(static_cast<QMouseEvent *>(event));
        // The pointer left the map: no HUD button stays hover-highlighted.
        if (event->type() == QEvent::Leave)
            this->hud.clearHover();
    }
#else
    Q_UNUSED(watched)
    Q_UNUSED(event)
#endif
    return QObject::eventFilter(watched, event);
}

void MapBgfxMapView::noteCapsLock(const QKeyEvent &event)
{
    const std::optional<bool> now = mapCapsLock(event, this->caps_lock);
    if (!now || *now == this->caps_lock)
        return;
    this->caps_lock = *now;
    requestRedraw();
}

bool MapBgfxMapView::handleKeyPress(QKeyEvent *event)
{
    if (event != nullptr)
        noteCapsLock(*event);
    if (handleHudKeyPress(event))
        return true;
    return this->initialized && this->navigation_key_press
        && this->navigation_key_press(event);
}

bool MapBgfxMapView::handleKeyRelease(QKeyEvent *event)
{
    if (event != nullptr)
        noteCapsLock(*event);
    const std::optional<MapGlobeEyePose> &eye_pose = this->map_model->globeEyePose();
    if (event && eye_pose && eye_pose->ground_walk)
    {
        const WalkingKey key = walkingKey(*event);
        if (key == WalkingKey::Map || (key == WalkingKey::Camera && this->terrain_physics.drivingVehicle()))
            return true;
    }
    if ((!eye_pose || !eye_pose->ground_walk) && isGlobeBenchmarkKey(event))
        return true;
    return this->initialized && this->navigation_key_release
        && this->navigation_key_release(event);
}

void MapBgfxMapView::handleFocusOut()
{
#ifndef Q_OS_WASM
    if (focusLossIsInternalPointerRouting())
        return;
#endif
    // While walking the host decides whether the focus is really gone; a
    // vehicle must not brake because of a click.
    const std::optional<MapGlobeEyePose> &eye_pose = this->map_model->globeEyePose();
    if (!eye_pose || !eye_pose->ground_walk)
        parkSherpVehicles();
    if (this->navigation_cancel)
        this->navigation_cancel();
    this->hud.closePopup();
}

QString MapBgfxMapView::graphicsApiName() const
{
    if (!this->initialized)
        return QStringLiteral("bgfx (not initialized)");
#ifdef Q_OS_WASM
    return QStringLiteral("bgfx / WebGL 2");
#else
    return QStringLiteral("bgfx / %1")
        .arg(QString::fromLatin1(bgfx::getRendererName(bgfx::getRendererType())));
#endif
}

void MapBgfxMapView::setNavigationMouseHandlers(NavigationMouseHandler press,
                                                NavigationMouseHandler release,
                                                NavigationMouseHandler move)
{
    this->navigation_mouse_press = std::move(press);
    this->navigation_mouse_release = std::move(release);
    this->navigation_mouse_move = std::move(move);
}

QWindow *MapBgfxMapView::nativeInputWindow() const
{
#ifdef Q_OS_WASM
    return nullptr;
#else
    return this->native_window;
#endif
}

void MapBgfxMapView::setTerrainRepository(MapTerrainRepository *terrain_repository)
{
    requestRedraw();
    if (this->terrain_repository == terrain_repository)
        return;
    if (this->terrain_repository != nullptr)
        QObject::disconnect(this->terrain_repository, nullptr, this, nullptr);
    this->terrain_repository = terrain_repository;
    this->globe_overlay_height_cache.clear();
    this->globe_surface->setTerrainRepository(terrain_repository);
    this->terrain_navigation.setTerrainRepository(terrain_repository);
    if (this->terrain_repository == nullptr)
        return;
    // DEM tiles feed the terrain meshes (built asynchronously, applied by
    // the next frames); a retryable tile is requested again by the next
    // frame's preparation.
    connect(this->terrain_repository, &MapTerrainRepository::signalTerrainTileAvailable, this,
            [this](const QString &key)
    {
        this->globe_surface->notifyTerrainTileAvailable(key);
        // The DEM under the eye may just have arrived.
        syncGlobeCameraHeight(false);
        if (this->underground_mode == MapUndergroundMode::XRay)
        {
            this->globe_underground_refresh_requested = true;
            scheduleGlobeUndergroundRefresh();
        }
        // Only the globe draws DEM tiles: in 2D (and while hidden) an
        // arriving tile is no reason for a frame. Both map tabs share the
        // repository, so this ran for both surfaces on every arrival.
        if (this->globe_ready && this->map_model->viewMode() == MapViewMode::Globe)
            requestRedraw();
    });
    connect(this->terrain_repository, &MapTerrainRepository::signalTerrainTileRetryReady, this,
            [this](const QString &)
    {
        if (this->globe_ready && this->map_model->viewMode() == MapViewMode::Globe)
            requestRedraw();
    });
    const std::function<void(const QString &)> redrawNative=[this](const QString &) {
        if (this->globe_ready && this->map_model->viewMode()==MapViewMode::Globe) requestRedraw();
    };
    connect(this->terrain_repository,&MapTerrainRepository::signalNativeDemGridAvailable,this,redrawNative);
    connect(this->terrain_repository,&MapTerrainRepository::signalNativeDemGridRetryReady,this,redrawNative);
    connect(this->terrain_repository,&MapTerrainRepository::signalNativeDemGridsInvalidated,this,[this] {
        this->globe_surface->invalidateTerrainView();
        requestRedraw();
    });
    // A terrain cache deletion dropped tiles (Map Editor). Nothing is torn
    // down: the drawn meshes stay until their tiles arrive again - the next
    // frame's requestMissingTerrainTiles() asks for them (the terrain
    // service regenerates them) and each arrival rebuilds its mesh
    // (notifyTerrainTileAvailable()), no flash, no full rebuild. The camera
    // height follows the terrain under it once more.
    connect(this->terrain_repository, &MapTerrainRepository::signalTerrainTilesDeleted, this,
            [this]
    {
        syncGlobeCameraHeight(true);
        requestRedraw();
    });
    // The terrain catalog arrived (or was reset): the next frame's
    // preparation takes the dataset's zoom range and rebuilds the window.
    connect(this->terrain_repository, &MapTerrainRepository::signalTerrainDatasetChanged, this,
            [this]
    {
        syncGlobeCameraHeight(true);
        requestRedraw();
    });
    // Possibly already in Globe mode: the height under the camera now, with
    // priority for that exact DEM tile.
    syncGlobeCameraHeight(true);
}

QSize MapBgfxMapView::globeViewportSize() const
{
    const QSizeF logical = logicalSize();
    return QSize(std::max(1, qRound(logical.width())), std::max(1, qRound(logical.height())));
}

void MapBgfxMapView::syncGlobeCameraHeight(bool request_missing_tile)
{
    if (!this->globe_ready || this->globe_benchmark.active())
        return;
    this->terrain_navigation.setViewportSize(globeViewportSize());
    this->terrain_navigation.syncCameraHeight(request_missing_tile);
}

bool MapBgfxMapView::terrainCoordinateAtScreen(const QPointF &screen_position,
                                               CoordinateWGS84 *coordinate, bool)
{
    // Without the bgfx globe drawn, a Globe ray meets the ellipsoid (no
    // retained meshes); 2D reads the flat map with a cached DEM altitude.
    this->terrain_navigation.setViewportSize(globeViewportSize());
    return this->terrain_navigation.terrainCoordinateAtScreen(screen_position, coordinate);
}

bool MapBgfxMapView::globeCoordinateToScreen(const CoordinateWGS84 &coordinate,
                                            QPointF *screen_position) const
{
    if (screen_position == nullptr || !this->globe_ready || !this->globe_surface
        || this->map_model->viewMode() != MapViewMode::Globe
        || !this->globe_interaction_projector)
        return false;
    return this->globe_interaction_projector(coordinate.longitude_deg,
                                             coordinate.latitude_deg, screen_position, nullptr);
}

bool MapBgfxMapView::globeCoordinateAboveGroundToScreen(const CoordinateWGS84 &coordinate,
                                                       double height_m, QPointF *screen_position) const
{
    return this->globe_height_above_ground_projector
        && this->globe_height_above_ground_projector(coordinate.longitude_deg,
            coordinate.latitude_deg, height_m, screen_position, nullptr);
}

bool MapBgfxMapView::walkingGroundHeightAtCoordinate(
    const CoordinateWGS84 &coordinate, double *height_m, bool request_missing_tile) const
{
    return this->terrain_navigation.walkingGroundHeightAtCoordinate(
        coordinate, height_m, request_missing_tile);
}

MapGlobeWalkingStep MapBgfxMapView::advanceWalkingPhysics(
    MapGlobeWalking &walking, double right, double forward, double seconds, bool running)
{
    // On foot the camera also changes without physics or terrain.
    const bool on_foot = !walking.drivingVehicle() && !walking.boardingVehicle();
    if (this->vehicle_camera_toggle_pending || walking.drivingVehicle())
        this->outside_for_animation = false; // the player's own choice counts
    const bool begins = this->player_animation && this->player_animation->clip >= 0 && !walking.outsideView();
    const bool ended = this->outside_for_animation && !this->player_animation && !this->player_figure.animator.idlesBy().playing();
    if (ended)
        this->outside_for_animation = false;
    if (on_foot && (this->vehicle_camera_toggle_pending || begins || (ended && walking.outsideView())))
    {
        this->outside_for_animation = begins;
        this->vehicle_camera_toggle_pending = false;
        walking.toggleWalkingCamera();
        this->player_figure.animator.reset(walking.headingDeg());
        this->player_figure.feet.reset();
        walking.setFigureEyes(std::nullopt);
        this->hud.setChaseCamera(walking.followCamera());
        advancePlayerFigure(walking, 0.0);
        requestRedraw();
        return MapGlobeWalkingStep::Moved;
    }
    if (!MapGlobeTerrainPhysics::enabled())
    {
        this->hud.setChaseCamera(walking.followCamera());
        walking.setFigureEyes(std::nullopt);
        advancePlayerFigure(walking, seconds);
        return MapGlobeWalkingStep::Unavailable;
    }
    if (!this->initialized || !this->globe_ready || !this->globe_surface
        || !this->host->mapViewVisible() || panoramaShown()
        || this->map_model->viewMode() != MapViewMode::Globe
        || !this->map_model->globeEyePose() || !this->map_model->globeEyePose()->ground_walk)
    {
        this->terrain_physics.parkVehicles();
        return MapGlobeWalkingStep::Waiting;
    }
    // Reconcile before the fixed physics step, including additions from the
    // spawn HUD since the last frame. Only successfully uploaded assets
    // can provide colliders, so a failed draw does not create invisible walls.
    if ((this->vehicle_ready || this->motorbike_ready || this->buggy.ready
            || this->desert_buggy.ready) && this->globe_network_ready)
        this->terrain_physics.syncVehicleColliders(this->globe_surface->preparation(),
            std::span(this->vehicles.constData(), std::size_t(this->vehicles.size())),
            this->vehicle_ready ? this->vehicle_bounds : std::nullopt, *this->map_model->globeEyePose(),
            this->vehicle_gpu.wheelRig() ? &this->vehicle_gpu.wheelRig()->collisionShape : nullptr,
            this->motorbike_ready ? this->motorbike_bounds : std::nullopt,
            this->motorbike_gpu.wheelRig() ? &this->motorbike_gpu.wheelRig()->collisionShape : nullptr,
            this->buggy.ready ? this->buggy.bounds : std::nullopt, this->buggy.collisionShape(),
            this->desert_buggy.ready ? this->desert_buggy.bounds : std::nullopt, this->desert_buggy.collisionShape());
    else
        this->terrain_physics.clearVehicleColliders();
    // The physics goes by the player's place, not by where the figure's eyes are.
    const std::optional<QVector3D> previous_eyes = walking.figureEyes();
    walking.setFigureEyes(std::nullopt);
    const bool previous_cockpit = walking.cockpitCamera();
    if (this->vehicle_camera_toggle_pending)
    {
        this->vehicle_camera_toggle_pending = false;
        walking.toggleDrivingCamera();
        if (walking.cockpitCamera()) this->terrain_physics.hideSeatedFigure();
    }
    const bool camera_mode_changed = previous_cockpit != walking.cockpitCamera();
    const std::uint64_t boardingBefore = this->terrain_physics.boardingVehicleId();
    const std::optional<MapGlobeBoarding::Sample> previousBoarding = this->terrain_physics.boardingSample();
    const bool drivingBefore = walking.drivingVehicle();
    if (drivingBefore && boardingBefore == 0)
        for (const MapGlobeVehiclePlacement &vehicle : this->vehicles)
            if (vehicle.id == this->terrain_physics.occupiedVehicleId() && vehicle.entranceMoving())
            {
                right = forward = 0.0;
                break;
            }
    this->player_feet = walking.feetPosition();
    if (walking.drivingVehicle() || walking.boardingVehicle() || walking.falling())
        finishPlacingPerson(false);
    advancePlacing(walking, seconds);
    const MapGlobeWalkingStep step = this->terrain_physics.advanceWalking(this->globe_surface->preparation(),
        walking, right, forward, seconds, running);
    this->hud.setChaseCamera(walking.chaseCamera() || walking.followCamera());
    const MapGlobeTerrainPhysics::Fallen *const fallen = this->terrain_physics.fallen(MapGlobeTerrainPhysics::Player);
    this->hud.setFallen(fallen != nullptr, fallen != nullptr && fallen->may_rise);
    advancePlayerFigure(walking, seconds);
    advanceCompanionFigures(walking, seconds);
    updateInteraction(walking);
    const std::optional<MapGlobeBoarding::Sample> boarding = this->terrain_physics.boardingSample();
    const double now = double(this->hud_clock.elapsed())/1000.0;
    for (MapGlobeVehiclePlacement &vehicle : this->vehicles)
    {
        if (boarding && vehicle.id == this->terrain_physics.boardingVehicleId())
            vehicle.entranceMotion(boarding->rear).synchronizeBoarding(boarding->door_seconds,now);
        else if (boardingBefore != 0 && vehicle.id == boardingBefore)
        {
            // An exit hands control back while the fully open entrance
            // closes independently on its own clock. Successful entry
            // is already closed; cancellation retains the last pose.
            if (drivingBefore && !walking.drivingVehicle())
            {
                MapGlobeEntranceMotion &motion = vehicle.entranceMotion(previousBoarding && previousBoarding->rear);
                motion.synchronizeBoarding(motion.duration(),now);
                motion.setOpen(false,now,MapGlobeBoarding::PlaybackRate);
            }
            else if (!drivingBefore && walking.drivingVehicle())
                vehicle.entranceMotion(previousBoarding && previousBoarding->rear).reset();
            else
                vehicle.entranceMotion(previousBoarding && previousBoarding->rear).setOpen(false,now);
        }
    }
    if (this->terrain_physics.readyToLeave())
        toggleVehicleDriving(walking);
    if (this->terrain_physics.takeBoardingInterrupted())
        this->hud.setVehicleInteractionFailed(true);
    if (boarding || boardingBefore != 0)
        requestRedraw();
    // The player may be stationary while a vehicle drops, rolls or settles.
    // Publish both before another frame can rebase or destroy the world.
    if (this->terrain_physics.captureVehicleStates(
            std::span(this->vehicles.data(), std::size_t(this->vehicles.size()))))
        requestRedraw();
    const bool eyes_moved = placeOwnEyes(walking, previous_eyes, seconds);
    // A temporary in-seat fallback can already have the exact cockpit pose.
    // Still publish an explicit C toggle (including cleared transition state)
    // so hosts that copy back only Moved steps retain the requested mode.
    return camera_mode_changed || eyes_moved ? MapGlobeWalkingStep::Moved : step;
}

void MapBgfxMapView::PlayerFigure::advanceLoose(std::span<const QMatrix4x4> matrices, double heading_deg, const QVector3D &moving_mps,
                                                bool airborne_now, double crouch, double distance_m, bool still)
{
    constexpr double CarriedM = 30.0, MarginM = 2.0;
    constexpr double SeldomM = 8.0, SeldomS = 1.0 / 30.0;
    constexpr double AllStrandsM = 5.0, FewestStrands = 0.2;
    this->gpu.setFibreShare(float(std::clamp(AllStrandsM / std::max(distance_m, 0.1), FewestStrands, 1.0)));
    this->loose_seconds += this->cloth_seconds;
    this->cloth_seconds = 0.0;
    // Closed cabin: simulated once after sitting down, then static.
    if (still)
    {
        if (settled())
            this->loose = Loose::AsBefore;
        else
        {
            constexpr double LongestStepS = 0.1;
            const double step = std::min(this->loose_seconds, LongestStepS);
            this->settled_seconds += step;
            this->cloth.leaveFibresToOthers(this->gpu.posedByCard());
            this->cloth.advance(step, matrices, heading_deg, 0.0, 0.0, 0.0, false, 0.0);
            this->loose = Loose::Moved;
        }
        this->loose_seconds = 0.0;
        return;
    }
    if (distance_m > (this->loose == Loose::Carried ? CarriedM - MarginM : CarriedM + MarginM))
    {
        if (this->loose != Loose::Carried)
            this->cloth.restart(); // where it is the next time
        this->loose = Loose::Carried;
        this->loose_seconds = 0.0;
        return;
    }
    // A little early rather than a whole picture late.
    if (distance_m > SeldomM && this->loose != Loose::Carried && this->loose_seconds > 0.0 && this->loose_seconds < 0.8 * SeldomS)
    {
        this->loose = Loose::AsBefore;
        return;
    }
    this->cloth.leaveFibresToOthers(this->gpu.posedByCard());
    this->cloth.advance(this->loose_seconds, matrices, heading_deg, double(moving_mps.x()), double(moving_mps.y()), double(moving_mps.z()),
                        airborne_now, crouch);
    this->loose = Loose::Moved;
    this->loose_seconds = 0.0;
}

void MapBgfxMapView::PlayerFigure::clear()
{
    this->gpu.clear();
    this->cloth.clear();
    this->surface.reset();
    this->ragdoll.reset();
    this->fallen.reset();
    this->face.clear();
    this->asset = {};
    if (this->load)
        this->load->wanted = false;
    this->load.reset();
    this->looks.clear();
    this->spare_cloth.reset();
    this->upload_attempted = false;
    this->ready = false;
}

void MapBgfxMapView::movePlayerFigure(PlayerFigure &figure, const GeoWgs84Ellipsoid::EcefPositionD &feet,
                                       bool airborne, const QVector3D &ground_normal, double seconds)
{
    double longitude = 0.0;
    double latitude = 0.0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(feet, &longitude, &latitude))
        return;
    const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(longitude, latitude, 0.0);
    const QVector3D moved(float(feet.x - figure.feet->x), float(feet.y - figure.feet->y),
                          float(feet.z - figure.feet->z));
    // Shorter legs take more steps.
    figure.animator.advance(seconds, double(QVector3D::dotProduct(moved, frame.east)) / figure.scale,
                            double(QVector3D::dotProduct(moved, frame.north)) / figure.scale,
                            airborne, double(QVector3D::dotProduct(moved, frame.up)) / seconds);
    figure.airborne = airborne;
    if (figure.ground_normal.isNull())
        figure.ground_normal = frame.up;
    const QVector3D below = ground_normal.isNull() ? frame.up : ground_normal;
    figure.ground_normal = (figure.ground_normal + (below - figure.ground_normal) * float(1.0 - std::exp(-seconds / 0.18))).normalized();
    // Steps and bumps are no jumps: loose cloth only feels the smooth part.
    const double up = std::clamp(double(QVector3D::dotProduct(moved, frame.up)) / seconds, -12.0, 12.0);
    figure.up_mps += (up - figure.up_mps) * (1.0 - std::exp(-seconds / 0.06));
    figure.cloth_seconds += seconds;
    figure.feet = feet;
}

namespace
{
QVector3D fromTo(const GeoWgs84Ellipsoid::EcefPositionD &from, const GeoWgs84Ellipsoid::EcefPositionD &to)
{
    return QVector3D(float(to.x - from.x), float(to.y - from.y), float(to.z - from.z));
}

GeoWgs84Ellipsoid::EcefPositionD movedBy(const GeoWgs84Ellipsoid::EcefPositionD &from, const QVector3D &by)
{
    return {from.x + double(by.x()), from.y + double(by.y()), from.z + double(by.z())};
}
}

void MapBgfxMapView::settleSeatedFigure(PlayerFigure &figure, double seconds)
{
    // Loose cloth keeps swinging a little after a stop.
    figure.cloth_seconds += seconds;
    figure.rest_seconds += seconds;
    // Later on he still breathes and blinks.
    requestRedraw();
}

void MapBgfxMapView::exert(PlayerFigure &figure, const std::optional<GeoWgs84Ellipsoid::EcefPositionD> &feet, bool airborne, double low,
                           bool may_rest, double seconds)
{
    constexpr double StepS = 0.25, LongestS = 120.0;
    if (figure.exerted_since.isValid())
        for (double idle = std::min(double(figure.exerted_since.restart()) / 1000.0 - seconds, LongestS); idle > StepS; idle -= StepS)
            figure.exertion.advance(StepS, {});
    else
        figure.exerted_since.start();
    if (!(seconds > 0.0))
        return;
    MapGlobeExertion::Work work;
    work.low = low;
    work.airborne = airborne;
    work.may_rest = may_rest;
    double longitude = 0.0, latitude = 0.0;
    if (feet && figure.exerted_at && GeoWgs84Ellipsoid::ecefToGeodetic(*feet, &longitude, &latitude))
    {
        const QVector3D up = GeoWgs84Ellipsoid::localFrameAtGeodetic(longitude, latitude, 0.0).up;
        const QVector3D speed = fromTo(*figure.exerted_at, *feet) / float(seconds);
        const float climbing = QVector3D::dotProduct(speed, up);
        const double pace = double((speed - up * climbing).length());
        // Put somewhere else, not gone there.
        if (pace < 20.0)
        {
            work.speed_mps = pace;
            work.climb_mps = double(climbing);
        }
    }
    else
        work.may_rest = false;
    figure.exerted_at = feet;
    figure.exertion.advance(seconds, work);
    figure.animator.setExertion(figure.exertion);
}

void MapBgfxMapView::advancePlayerFigure(const MapGlobeWalking &walking, double seconds)
{
    PlayerFigure &figure = this->player_figure;
    this->own_view = !this->caps_lock || !walking.ownEyes() || this->map_model->globeFlightPose() ? OwnView::None
        : walking.drivingVehicle() ? OwnView::Seated : OwnView::OnFoot;
    const bool own = this->own_view == OwnView::OnFoot;
    figure.visible = walking.playerFigureVisible() || own;
    figure.scale = walking.figureScale();
    figure.animator.setLook(own ? std::optional<double>(walking.headingDeg()) : std::nullopt);
    figure.animator.setCrouch(walking.crouchShare());
    figure.animator.setPosture(walking.posture());
    figure.animator.prepareJump(this->terrain_physics.playerJumpPreparation());
    const bool on_foot = !walking.drivingVehicle() && !walking.boardingVehicle() && !walking.falling();
    exert(figure, on_foot ? std::optional<GeoWgs84Ellipsoid::EcefPositionD>(walking.feetPosition()) : std::nullopt,
          this->terrain_physics.playerAirborne(), walking.posture().low(),
          !own && !figure.animator.idlesBy().playing() && walking.crouchShare() <= 0.0 && this->terrain_physics.playerJumpPreparation() <= 0.0, seconds);
    if (!figure.visible)
    {
        figure.feet.reset();
        figure.fallen.reset();
        figure.animator.beginIdling(1);
        this->player_animation.reset();
        const bool shown = this->terrain_physics.seatedFigureVisible() || this->own_view == OwnView::Seated;
        const bool inside = this->terrain_physics.drivingVehicle() && this->terrain_physics.occupiedKind() == MapGlobeVehicleKind::Sherp;
        if (!shown && !inside)
            figure.seated = false;
        else if (!shown && figure.seated && figure.settled())
            figure.cloth_seconds = 0.0;
        else if (seconds > 0.0)
            settleSeatedFigure(figure, seconds);
        return;
    }
    figure.seated = false;
    if (showFallenFigure(figure, MapGlobeTerrainPhysics::Player, seconds))
    {
        this->player_animation.reset();
        return;
    }
    if (!figure.feet)
    {
        figure.animator.reset(walking.headingDeg());
        figure.animator.idleAsPlayer(true);
        figure.animator.beginIdling(QRandomGenerator::global()->generate());
        figure.animator.setLook(own ? std::optional<double>(walking.headingDeg()) : std::nullopt);
        figure.animator.setCrouch(walking.crouchShare());
        figure.animator.setPosture(walking.posture());
        figure.ground_normal = {};
        figure.feet = walking.feetPosition();
        figure.cloth.restart();
        figure.cloth_seconds = figure.up_mps = 0.0;
    }
    else if (seconds > 0.0)
        movePlayerFigure(figure, walking.feetPosition(), this->terrain_physics.playerAirborne(),
                         this->terrain_physics.playerGroundNormal(), seconds);
    if (this->player_animation && figure.ready)
    {
        if (this->player_animation->clip >= 0)
            figure.animator.playAnimation(this->player_animation->clip, this->player_animation->repeats);
        else
            figure.animator.stopAnimation();
        this->player_animation.reset();
    }
    // He also breathes and looks around while standing.
    if (figure.visible)
        requestRedraw();
}

MapGlobeCharacterRagdoll::Parts MapBgfxMapView::figureParts(int person)
{
    PlayerFigure *figure = person == MapGlobeTerrainPhysics::Player ? &this->player_figure : nullptr;
    for (const std::unique_ptr<CompanionFigure> &own : this->companion_figures)
        if (own->id == person)
            figure = &own->figure;
    if (!figure || !figure->ready || !figure->ragdoll || !figure->ragdoll->ready())
        return {};
    std::optional<VehiclePose> place;
    std::vector<QMatrix4x4> skin;
    const std::vector<MapGlobeTerrainPhysics::Companion> &companions = this->terrain_physics.companions();
    const std::vector<MapGlobeTerrainPhysics::Companion>::const_iterator passenger = std::find_if(companions.begin(), companions.end(),
        [person](const MapGlobeTerrainPhysics::Companion &one)
        { return one.id == person && one.place == MapGlobeTerrainPhysics::Companion::Place::Riding; });
    if ((figure == &this->player_figure || passenger != companions.end()) && this->terrain_physics.drivingVehicle())
    {
        MapGlobeSeat seat;
        place = occupiedVehiclePose(&seat);
        if (passenger != companions.end())
        {
            const std::vector<MapGlobeSeat> seats = mapGlobePassengerSeats(this->terrain_physics.occupiedKind());
            if (passenger->seat >= seats.size())
                return {};
            seat = seats[passenger->seat];
            if (place)
                place->origin = movedBy(place->origin, mapGlobeTurnToSeat(seat, place->basis));
        }
        skin = mapGlobeSeatedPose(figure->asset, seat, float(figure->bounds.maximum.y));
    }
    else if (figure->visible && figure->feet)
    {
        place = VehiclePose{*figure->feet, figureBasis(*figure)};
        skin = figure->animator.skinMatrices(figure->asset);
    }
    if (!place)
        return {};
    MapGlobeCharacterRagdoll::Parts parts = figure->ragdoll->parts(skin);
    const QVector3D right = place->basis.column(0).toVector3D(), ahead = place->basis.column(1).toVector3D(), up = place->basis.column(2).toVector3D();
    const std::function<QVector3D(const aowis::physics::Vector &)> turned = [&](const aowis::physics::Vector &v)
    {
        return right * float(v.x) + up * float(v.y) - ahead * float(v.z);
    };
    for (aowis::physics::RagdollPart &part : parts)
    {
        const QVector3D at = turned(part.pose.center);
        part.pose.center = {place->origin.x + double(at.x()), place->origin.y + double(at.y()), place->origin.z + double(at.z())};
        for (aowis::physics::Vector *const axis : {&part.pose.axisX, &part.pose.axisY, &part.pose.axisZ})
        {
            const QVector3D now = turned(*axis);
            *axis = {double(now.x()), double(now.y()), double(now.z())};
        }
    }
    figure->fall_start = std::move(skin);
    return parts;
}

bool MapBgfxMapView::showFallenFigure(PlayerFigure &figure, int person, double seconds)
{
    const MapGlobeTerrainPhysics::Fallen *const fallen = this->terrain_physics.fallen(person);
    if (!fallen || fallen->parts.empty() || (figure.ready && (!figure.ragdoll || !figure.ragdoll->ready())))
    {
        figure.fallen.reset();
        figure.fall_start.clear();
        return false;
    }
    double longitude = 0.0, latitude = 0.0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(fallen->feet, &longitude, &latitude))
        return false;
    const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(longitude, latitude, 0.0);
    if (!figure.feet || !figure.fallen)
    {
        figure.cloth.sit(false);
        figure.cloth.restart();
        figure.cloth_seconds = figure.up_mps = 0.0;
        figure.animator.reset(fallen->heading_deg);
    }
    else if (seconds > 0.0)
    {
        constexpr double MostMps = 4.0;
        const aowis::physics::Vector &hips = fallen->parts.front().linearVelocity;
        const QVector3D moved = fallen->rising >= 0.0 ? QVector3D() : QVector3D(float(hips.x), float(hips.y), float(hips.z));
        figure.carried_mps = mapGlobeCarriedWind(figure.carried_mps, {QVector3D::dotProduct(moved, frame.east),
            QVector3D::dotProduct(moved, frame.north), QVector3D::dotProduct(moved, frame.up)}, MostMps, seconds);
    }
    figure.fallen = *fallen;
    figure.feet = fallen->feet;
    if (fallen->rising < 0.0)
    {
        // The feet handed over are calm for the camera and far behind in a fast fall.
        const aowis::physics::Vector &hips = fallen->parts.front().center;
        const QVector3D down = frame.up * -0.35f;
        figure.feet = GeoWgs84Ellipsoid::EcefPositionD{hips.x + double(down.x()), hips.y + double(down.y()), hips.z + double(down.z())};
    }
    figure.airborne = false;
    figure.up_mps = 0.0;
    figure.cloth_seconds += std::max(0.0, seconds);
    MapGlobePosture posture;
    if (fallen->rising >= 0.0)
    {
        posture.settle(MapGlobeStance::Prone);
        figure.ground_normal = fallen->ground_normal;
    }
    figure.animator.setLook(std::nullopt);
    figure.animator.setCrouch(0.0);
    figure.animator.setPosture(posture);
    figure.animator.hold(fallen->heading_deg);
    figure.animator.advance(seconds, 0.0, 0.0, false);
    requestRedraw();
    return true;
}

std::vector<QMatrix4x4> MapBgfxMapView::fallenPose(const PlayerFigure &figure) const
{
    const QMatrix4x4 basis = figureBasis(figure);
    const QVector3D right = basis.column(0).toVector3D(), ahead = basis.column(1).toVector3D(), up = basis.column(2).toVector3D();
    const std::function<aowis::physics::Vector(const QVector3D &)> turned = [&](const QVector3D &v)
    {
        return aowis::physics::Vector{double(QVector3D::dotProduct(v, right)), double(QVector3D::dotProduct(v, up)), -double(QVector3D::dotProduct(v, ahead))};
    };
    std::vector<aowis::physics::BodyState> parts = figure.fallen->parts;
    for (aowis::physics::BodyState &part : parts)
    {
        part.center = turned(fromTo(*figure.feet, {part.center.x, part.center.y, part.center.z}));
        for (aowis::physics::Vector *const axis : {&part.axisX, &part.axisY, &part.axisZ})
            *axis = turned(QVector3D(float(axis->x), float(axis->y), float(axis->z)));
    }
    std::vector<QMatrix4x4> lying = figure.ragdoll->skin(parts, figure.fall_start);
    if (!(figure.fallen->rising >= 0.0))
        return lying;
    const double t = figure.fallen->rising, share = t * t * (3.0 - 2.0 * t);
    std::vector<QMatrix4x4> pose = figure.ragdoll->blend(lying, figure.animator.skinMatrices(figure.asset), share);
    // Who rolls over props himself up on what would be below the ground.
    const float missing = std::max(0.0f, 0.03f - figure.ragdoll->lowest(pose)) * float(std::min(1.0, 8.0 * share));
    QMatrix4x4 raised;
    raised.translate(0.0f, missing, 0.0f);
    for (QMatrix4x4 &m : pose)
        m = raised * m;
    return pose;
}

void MapBgfxMapView::tumbleCloth(PlayerFigure &figure, const std::vector<QMatrix4x4> &pose) const
{
    const QMatrix4x4 basis = figureBasis(figure);
    double longitude = 0.0, latitude = 0.0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(*figure.feet, &longitude, &latitude))
        return;
    const std::function<QVector3D(const QVector3D &)> turned = [&basis](const QVector3D &v)
    {
        return QVector3D(QVector3D::dotProduct(v, basis.column(0).toVector3D()), QVector3D::dotProduct(v, basis.column(2).toVector3D()),
                         QVector3D::dotProduct(v, basis.column(1).toVector3D()));
    };
    std::optional<MapGlobeCharacterCloth::Ground> ground;
    if (figure.fallen->ground)
        ground = {turned(fromTo(*figure.feet, *figure.fallen->ground)), turned(figure.fallen->ground_normal)};
    figure.cloth.lie(true);
    figure.cloth.tumble(figure.ragdoll->pelvis(pose), turned(GeoWgs84Ellipsoid::localFrameAtGeodetic(longitude, latitude, 0.0).up), ground);
}

void MapBgfxMapView::advanceCompanionFigures(const MapGlobeWalking &walking, double seconds)
{
    const std::vector<MapGlobeTerrainPhysics::Companion> &companions = this->terrain_physics.companions();
    // New ones come at the end, others go from anywhere: the order stays.
    std::size_t kept = 0;
    std::erase_if(this->companion_figures, [&companions, &kept](const std::unique_ptr<CompanionFigure> &own)
    {
        while (kept < companions.size() && companions[kept].id < own->id)
            ++kept;
        return kept >= companions.size() || companions[kept].id != own->id;
    });
    while (this->companion_figures.size() < companions.size())
    {
        this->companion_figures.push_back(std::make_unique<CompanionFigure>());
        this->companion_figures.back()->id = companions[this->companion_figures.size() - 1].id;
        this->companion_figures.back()->model = companions[this->companion_figures.size() - 1].model;
        this->companion_figures.back()->variant = companions[this->companion_figures.size() - 1].variant;
    }
    for (std::size_t i = 0; i < companions.size(); ++i)
        advanceCompanionFigure(*this->companion_figures[i], companions[i], walking, seconds);
}

void MapBgfxMapView::advanceCompanionFigure(CompanionFigure &own, const MapGlobeTerrainPhysics::Companion &companion,
                                            const MapGlobeWalking &walking, double seconds)
{
    using Companion = MapGlobeTerrainPhysics::Companion;
    PlayerFigure &figure = own.figure;
    const bool on_foot = companion.place == Companion::Place::OnFoot && !companion.carried && !this->terrain_physics.fallen(companion.id);
    exert(figure, on_foot ? std::optional<GeoWgs84Ellipsoid::EcefPositionD>(companion.feet) : std::nullopt, companion.airborne,
          own.posture.low(), own.crouch <= 0.0, seconds);
    // Beyond this a person is hardly a dot.
    constexpr double SeenM = 400.0;
    const GeoWgs84Ellipsoid::EcefPositionD player = walking.feetPosition();
    figure.visible = companion.place == Companion::Place::OnFoot
        && std::hypot(player.x - companion.feet.x, player.y - companion.feet.y, player.z - companion.feet.z) < SeenM;
    if (!figure.visible)
    {
        figure.feet.reset();
        figure.fallen.reset();
        if (companion.place != Companion::Place::Riding)
            figure.seated = false;
        else if (seconds > 0.0)
            settleSeatedFigure(figure, seconds);
        return;
    }
    figure.seated = false;
    if (showFallenFigure(figure, companion.id, seconds))
    {
        // From there he gets up.
        own.crouch = 0.0;
        own.posture.settle(MapGlobeStance::Prone);
        return;
    }
    double longitude = 0.0;
    double latitude = 0.0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(companion.feet, &longitude, &latitude))
        return;
    const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(longitude, latitude, 0.0);
    const bool arrived = own.arrivals != companion.arrivals;
    // Who follows looks at the player; the others only when they have a reason.
    const bool turns = arrived || (figure.animator.idlesBy().animation() < 0 && (companion.behaviour == Companion::Behaviour::Follow || companion.looks_at));
    const GeoWgs84Ellipsoid::EcefPositionD target = arrived ? player : companion.looks_at.value_or(player);
    const QVector3D towards(float(target.x - companion.feet.x), float(target.y - companion.feet.y),
                            float(target.z - companion.feet.z));
    const double facing = !turns ? figure.animator.headingDeg() : std::atan2(double(QVector3D::dotProduct(towards, frame.east)),
                                     double(QVector3D::dotProduct(towards, frame.north))) * 180.0 / std::numbers::pi;
    if (!figure.feet || arrived)
    {
        own.arrivals = companion.arrivals;
        own.crouch = companion.crouched ? 1.0 : 0.0;
        own.posture.settle(companion.stance);
        figure.ground_normal = {};
        figure.animator.reset(facing);
        figure.animator.startLater(1.37 * companion.id);
        figure.animator.beginIdling(QRandomGenerator::global()->generate());
        figure.exertion.startLater(1.37 * companion.id);
        figure.feet = companion.feet;
        figure.cloth.restart();
        figure.cloth_seconds = figure.up_mps = 0.0;
    }
    else if (companion.carried)
    {
        // Moved, but not on his own feet.
        own.crouch = 0.0;
        own.posture.advance(MapGlobeStance::Upright, seconds);
        // Hair and cloth feel the way, up to a brisk walk.
        constexpr double MostMps = 2.5;
        if (seconds > 0.0)
        {
            const QVector3D moved = fromTo(*figure.feet, companion.feet) / float(seconds);
            figure.carried_mps = mapGlobeCarriedWind(figure.carried_mps, {QVector3D::dotProduct(moved, frame.east),
                QVector3D::dotProduct(moved, frame.north), QVector3D::dotProduct(moved, frame.up)}, MostMps, seconds);
        }
        figure.feet = companion.feet;
        if (this->placing && this->placing->id == companion.id)
            figure.animator.hold(this->placing->heading);
        figure.animator.advance(seconds, 0.0, 0.0, false);
        figure.up_mps = 0.0;
        figure.airborne = false;
        figure.cloth_seconds += std::max(0.0, seconds);
    }
    else if (seconds > 0.0)
    {
        figure.carried_mps = mapGlobeCarriedWind(figure.carried_mps, {}, 1.0, seconds);
        const double step = seconds / 0.28;
        own.crouch = companion.crouched ? std::min(1.0, own.crouch + step)
                                                     : std::max(0.0, own.crouch - step);
        own.posture.advance(companion.stance, seconds);
        figure.animator.setPosture(own.posture);
        movePlayerFigure(figure, companion.feet, companion.airborne, companion.ground_normal, seconds);
        if (turns)
            figure.animator.face(facing, seconds);
    }
    figure.animator.setCrouch(own.crouch);
    figure.animator.setPosture(own.posture);
    requestRedraw();
}

bool MapBgfxMapView::readFigure(FigureLoad &load, const FigureFile &file, QString &error)
{
    // About the time that each part takes; the rest is the upload.
    const std::function<std::function<bool(double)>(double, double)> part = [&load](double from, double to)
    {
        return [&load, from, to](double share)
        {
            // Heard from several threads: never backwards.
            const double now = from + (to - from) * share;
            double shown = load.progress;
            while (shown < now && !load.progress.compare_exchange_weak(shown, now))
            {
            }
            return load.wanted.load();
        };
    };
    load.asset = {};
    if (!mapGlobeLoadVehicleAsset(file.glb, load.asset, error, part(0.05, 0.35)))
        return false;
    std::vector<MapGlobeFigureClip> clips;
    for (const MapGlobeVehicleClip &clip : load.asset.clips)
        clips.push_back({clip.name, double(clip.duration)});
    QStringList problems;
    std::vector<MapGlobeFigureVariant> variants = mapGlobeReadFigureVariants(file.config, problems).all;
    if (variants.empty())
        variants.emplace_back();
    load.variant = mapGlobeFigureVariant(variants, file.variant)->id;
    mapGlobeRefineCloth(load.asset);
    const std::optional<MapGlobeVehicleBounds> rest = mapGlobeVehicleBounds(load.asset);
    MapGlobeCharacterAnimator animator;
    animator.useStridesOf(load.asset);
    if (!rest || animator.skinMatrices(load.asset).empty())
    {
        error = QStringLiteral("No figure with a skeleton and the clips idle, walk, run and air");
        return false;
    }
    load.rest = *rest;
    load.looks.clear();
    for (const MapGlobeFigureVariant &variant : variants)
    {
        FigureLook look;
        look.variant = variant;
        look.outfit = mapGlobeFigureOutfit(load.asset, variant, &problems);
        look.config = mapGlobeReadFigureConfig(file.config, clips, problems, variant.base);
        MapGlobeVehicleAsset worn = load.asset;
        mapGlobeLeaveOut(worn, look.outfit.without);
        const std::shared_ptr<MapGlobeFigureSurface> surface = std::make_shared<MapGlobeFigureSurface>();
        surface->build(worn);
        look.surface = surface;
        const std::shared_ptr<MapGlobeCharacterRagdoll> ragdoll = std::make_shared<MapGlobeCharacterRagdoll>();
        ragdoll->bind(worn);
        look.ragdoll = ragdoll;
        if (variant.id == load.variant)
            load.cloth.build(worn);
        load.looks.push_back(std::move(look));
    }
    problems.removeDuplicates();
    for (const QString &problem : problems)
        qWarning().noquote() << "In the config of a figure" << problem;
    load.prepared = MapBgfxGlobeVehicleGpu::prepareFigure(load.asset, part(0.35, 0.80));
    if (!load.prepared)
        error = QStringLiteral("Cannot prepare the figure");
    return load.prepared != nullptr;
}

void MapBgfxMapView::readFigure(FigureLoad &load, const FigureSources &sources)
{
    for (const std::function<FigureFile()> &source : sources)
    {
        const FigureFile file = load.wanted && source ? source() : FigureFile();
        QString error;
        if (file.glb.isEmpty() || readFigure(load, file, error))
        {
            if (!file.glb.isEmpty())
                break;
            continue;
        }
        if (load.wanted)
            qWarning() << "A figure is unusable:" << error;
    }
    load.finished = true;
}

void MapBgfxMapView::startFigureLoad(PlayerFigure &figure, const FigureSources &sources)
{
    figure.upload_attempted = true;
    figure.ready = false;
    figure.load = std::make_shared<FigureLoad>();
    figure.load->since.start();
#ifdef Q_OS_WASM
    readFigure(*figure.load, sources);
#else
    this->figure_loader.setMaxThreadCount(1);
    this->figure_loader.start([load = figure.load, sources]() { readFigure(*load, sources); });
#endif
    requestRedraw();
}

void MapBgfxMapView::finishFigureLoad(PlayerFigure &figure)
{
    FigureLoad &load = *figure.load;
    figure.asset = std::move(load.asset);
    figure.looks = std::move(load.looks);
    figure.spare_cloth = std::move(load.cloth);
    figure.spare_variant = load.variant;
    // Arms and legs reach out of the rest pose, a jump lifts the feet.
    figure.bounds = load.rest;
    figure.bounds.minimum.x -= 0.3;
    figure.bounds.maximum.x += 0.3;
    figure.bounds.minimum.z -= 0.7;
    figure.bounds.maximum.z += 0.7;
    // Lying down he is as long as he is tall, with arms ahead, on any slope.
    figure.low_bounds = figure.bounds;
    figure.low_bounds.minimum = {std::min(figure.bounds.minimum.x, -1.6), -0.9, -1.6};
    figure.low_bounds.maximum = {std::max(figure.bounds.maximum.x, 1.6), figure.bounds.maximum.y, 1.6};
    figure.ready = true;
}

const MapBgfxFigurePosing *MapBgfxMapView::figurePosing()
{
    if (!this->figure_posing_attempted)
    {
        this->figure_posing_attempted = true;
        if (!MapBgfxBackend::vertexShadersReadFloatTextures() || !this->figure_posing.initialize(&MapBgfxBackend::loadProgram))
            qInfo() << "People are moved without the graphics card";
    }
    return this->figure_posing.ready() ? &this->figure_posing : nullptr;
}

void MapBgfxMapView::advanceFigureLoads()
{
    // More at once would be seen as a stutter.
    constexpr std::size_t MostBytesPerFrame = 12u << 20;
    constexpr qint64 ShownAfterMs = 300;
    std::vector<PlayerFigure *> figures{&this->player_template};
    for (const std::pair<const QString, std::unique_ptr<PlayerFigure>> &one : this->figure_templates)
        figures.push_back(one.second.get());
    std::optional<double> shown;
    bool uploaded = false; // one per frame
    for (PlayerFigure *const figure : figures)
    {
        if (!figure->load)
            continue;
        FigureLoad &load = *figure->load;
        if (load.finished && !uploaded)
        {
            uploaded = true;
            figure->gpu.poseWith(figurePosing());
            const MapBgfxGlobeVehicleGpu::Upload state = load.prepared
                ? figure->gpu.uploadPart(*load.prepared, MostBytesPerFrame) : MapBgfxGlobeVehicleGpu::Upload::Failed;
            if (state == MapBgfxGlobeVehicleGpu::Upload::Done)
            {
                finishFigureLoad(*figure);
                if (figure == &this->player_template && !this->player_figure.upload_attempted)
                {
                    if (this->player_variant == this->player_variant_shown)
                        this->player_variant = figure->spare_variant;
                    this->player_variant_shown = figure->spare_variant;
                    showPeople();
                }
            }
            else if (state == MapBgfxGlobeVehicleGpu::Upload::Failed)
                qWarning() << "A figure cannot be shown";
            if (state != MapBgfxGlobeVehicleGpu::Upload::Continues)
            {
                figure->load.reset();
                requestRedraw();
                continue;
            }
            load.progress = 0.80 + 0.20 * MapBgfxGlobeVehicleGpu::uploadedShare(*load.prepared);
        }
        if (load.since.elapsed() >= ShownAfterMs)
            shown = std::min(shown.value_or(1.0), load.progress.load());
        requestRedraw();
    }
    this->hud.setFigureLoading(shown);
    advancePlayerFigureChoice();
}

namespace
{
const QString ExplorerId = QStringLiteral("explorer");

QByteArray explorerFigure()
{
    QFile file(QStringLiteral(":/characters/explorer.glb"));
    if (!file.open(QIODevice::ReadOnly))
    {
        qWarning() << "Explorer figure failed:" << file.errorString();
        return {};
    }
    return file.readAll();
}
}

const MapBgfxMapView::PlayerFigure *MapBgfxMapView::figureTemplate(const QString &model)
{
    const std::vector<FigureModel>::const_iterator found = std::find_if(this->figure_models.begin(), this->figure_models.end(),
        [&model](const FigureModel &one) { return one.id == model; });
    if (found != this->figure_models.end() && !found->player)
    {
        std::unique_ptr<PlayerFigure> &figure = this->figure_templates[model];
        if (!figure)
        {
            figure = std::make_unique<PlayerFigure>();
            startFigureLoad(*figure, {found->load});
        }
        if (figure->load)
            return nullptr;
        if (figure->ready)
            return figure.get();
    }
    loadPlayerTemplate();
    return this->player_template.load ? nullptr : &this->player_template;
}

// The same figure once more, with images shared on the graphics card.
void MapBgfxMapView::copyFigure(PlayerFigure &figure, const PlayerFigure &from, unsigned face, const QString &variant)
{
    figure.upload_attempted = true;
    figure.ready = false;
    if (!from.ready || from.looks.empty())
        return;
    const std::vector<FigureLook>::const_iterator found = std::find_if(from.looks.begin(), from.looks.end(),
        [&variant](const FigureLook &one) { return one.variant.id == variant; });
    const FigureLook &look = found == from.looks.end() ? from.looks.front() : *found;
    figure.asset = from.asset;
    mapGlobeLeaveOut(figure.asset, look.outfit.without);
    figure.asset.config = look.config;
    figure.bounds = from.bounds;
    figure.low_bounds = from.low_bounds;
    figure.animator.useStridesOf(figure.asset);
    if (from.spare_cloth && from.spare_variant == look.variant.id)
    {
        figure.cloth = std::move(*from.spare_cloth);
        from.spare_cloth.reset();
    }
    else
        figure.cloth.build(figure.asset);
    figure.cloth.restart();
    figure.cloth_seconds = figure.settled_seconds = 0.0;
    figure.surface = look.surface;
    figure.ragdoll = look.ragdoll;
    figure.face.bind(figure.asset, face);
    figure.eyes.bind(figure.asset);
    figure.hands.bind(figure.asset);
    figure.ready = figure.gpu.uploadLike(from.gpu, look.outfit);
}

void MapBgfxMapView::setPlayerFigure(int index)
{
    if (index < 0 || std::size_t(index) >= this->figure_models.size() || std::size_t(index) >= this->figure_offers.size())
        return;
    const FigureModel &model = this->figure_models[std::size_t(index)];
    const QString variant = this->figure_offers[std::size_t(index)].variantId();
    if (playerLooksLike(model, this->player_model) && variant == this->player_variant)
        return;
    this->player_model = model.id;
    this->player_variant = variant;
    if (this->player_figure_chosen)
        this->player_figure_chosen(model.id, variant);
    showPeople();
}

void MapBgfxMapView::setFigureVariant(int index, int variant)
{
    if (index < 0 || std::size_t(index) >= this->figure_offers.size() || variant < 0)
        return;
    FigureOffer &offer = this->figure_offers[std::size_t(index)];
    if (variant >= int(offer.variants.names.size()))
        return;
    offer.chosen = offer.variants.index(variant, offer.variants.offOf(offer.chosen));
    showPeople();
}

void MapBgfxMapView::toggleFigureOption(int index, int option)
{
    if (index < 0 || std::size_t(index) >= this->figure_offers.size() || option < 0)
        return;
    FigureOffer &offer = this->figure_offers[std::size_t(index)];
    if (option >= int(offer.variants.options.size()))
        return;
    offer.chosen = offer.variants.index(offer.variants.variantOf(offer.chosen), offer.variants.offOf(offer.chosen) ^ (1u << option));
    showPeople();
}

// The old figure stays until the new one is there.
void MapBgfxMapView::advancePlayerFigureChoice()
{
    if (this->player_model == this->player_model_shown && this->player_variant == this->player_variant_shown)
        return;
    const std::vector<FigureModel>::iterator wanted = std::find_if(this->figure_models.begin(), this->figure_models.end(),
        [this](const FigureModel &one) { return one.id == this->player_model; });
    if (wanted == this->figure_models.end())
        return;
    const PlayerFigure *const from = figureTemplate(this->player_model);
    if (!from)
    {
        requestRedraw();
        return;
    }
    if (!from->ready || (from == &this->player_template && !wanted->player))
    {
        // Unusable: as before.
        this->player_model = this->player_model_shown;
        this->player_variant = this->player_variant_shown;
        showPeople();
        return;
    }
    PlayerFigure &figure = this->player_figure;
    figure.fall_start.clear();
    figure.seated = false;
    this->own_eyes.reset();
    copyFigure(figure, *from, 0, this->player_variant);
    this->player_variant_shown = this->player_variant;
    if (wanted->player)
        this->player_model = this->player_model_shown; // still the one of the start
    else
    {
        // The one of the start is one like all the others from now on.
        this->player_template.clear();
        this->player_model_shown = this->player_model;
        for (FigureModel &one : this->figure_models)
            one.player = false;
    }
    requestRedraw();
}

bool MapBgfxMapView::loadCompanionFigure(CompanionFigure &own)
{
    PlayerFigure &figure = own.figure;
    if (!figure.upload_attempted)
    {
        const PlayerFigure *const from = figureTemplate(own.model);
        if (!from)
            return false;
        copyFigure(figure, *from, this->faces_bound + 1, own.variant);
        if (from->ready)
            ++this->faces_bound;
    }
    return figure.ready;
}

QString MapBgfxMapView::figureName(const QString &model) const
{
    for (const FigureModel &one : this->figure_models)
        if (one.id == model && one.id != ExplorerId)
            return one.name;
    return {}; // the HUD knows the explorer's
}

// The explorer can be placed at once; pictures and the other figures follow
// when they have been read.
void MapBgfxMapView::prepareFigureModels()
{
    if (this->figure_models_requested || !MapGlobeTerrainPhysics::enabled())
        return;
    this->figure_models_requested = true;
    FigureModel explorer;
    explorer.id = ExplorerId;
    explorer.player = !this->player_figure_source;
    explorer.load = explorerFigure;
    explorer.picture = [](const QString &) { return QImage(QStringLiteral(":/characters/explorer-preview.png")); };
    FigureOffer only;
    only.pictures = {explorer.picture({})};
    showFigureModels({explorer}, {only});
    const std::function<std::vector<FigureModel>()> source = this->figure_model_source;
    const std::function<void()> read = [this, source, explorer]()
    {
        std::vector<FigureModel> models;
        std::vector<FigureOffer> offers;
        std::vector<FigureModel> offered = source ? source() : std::vector<FigureModel>();
        const bool own = std::any_of(offered.begin(), offered.end(), [](const FigureModel &one) { return one.player; });
        offered.insert(offered.begin(), explorer);
        offered.front().player = !own;
        for (const FigureModel &model : offered)
        {
            QString error;
            QStringList problems; // told when he is loaded
            FigureOffer offer;
            offer.variants = mapGlobeReadFigureVariants(model.config, problems);
            std::optional<MapGlobeVehicleAsset> asset;
            bool usable = true;
            for (std::size_t i = 0; usable && i < std::max<std::size_t>(1, offer.variants.all.size()); ++i)
            {
                const MapGlobeFigureVariant variant = offer.variants.all.empty() ? MapGlobeFigureVariant() : offer.variants.all[i];
                if (!variant.id.isEmpty() && variant.id == model.variant)
                    offer.chosen = int(i);
                QImage picture = model.picture ? model.picture(variant.id) : QImage();
                if (picture.isNull())
                {
                    if (!asset)
                    {
                        asset.emplace();
                        if (!model.load || !mapGlobeLoadVehicleAsset(model.load().glb, *asset, error))
                            *asset = {};
                    }
                    MapGlobeVehicleAsset worn = *asset;
                    const MapGlobeFigureOutfit outfit = mapGlobeFigureOutfit(worn, variant);
                    mapGlobeLeaveOut(worn, outfit.without);
                    for (const std::pair<const int, QVector3D> &color : outfit.colors)
                    {
                        // Parts may share a picture, but not the colour.
                        MapGlobeVehicleMaterial &material = worn.materials[color.first];
                        if (material.baseColorImage < 0)
                            continue;
                        worn.images.append(mapGlobeRecolored(worn.images.at(material.baseColorImage), color.second));
                        material.baseColorImage = int(worn.images.size()) - 1;
                    }
                    picture = mapGlobeFigurePreview(worn, QSize(240, 320));
                    if (!picture.isNull() && model.keep_picture)
                        model.keep_picture(variant.id, picture);
                }
                usable = !picture.isNull();
                offer.pictures.push_back(picture);
            }
            if (!usable && model.id != ExplorerId)
            {
                qWarning() << "The figure" << model.name << "is unusable:" << error;
                continue;
            }
            models.push_back(model);
            offers.push_back(offer);
        }
        QMetaObject::invokeMethod(this, [this, models, offers]() { showFigureModels(models, offers); }, Qt::QueuedConnection);
    };
#ifdef Q_OS_WASM
    read();
#else
    this->figure_model_worker.start(read);
#endif
}

void MapBgfxMapView::showFigureModels(const std::vector<FigureModel> &models, const std::vector<FigureOffer> &offers)
{
    this->figure_models = models;
    this->figure_offers = offers;
    if (!this->player_model_shown.isEmpty())
        for (FigureModel &one : this->figure_models)
            one.player = false;
    showPeople();
}

void MapBgfxMapView::showPeople()
{
    QVector<MapBgfxHud::Person> people;
    for (std::size_t i = 0; i < this->figure_models.size() && i < this->figure_offers.size(); ++i)
    {
        const FigureModel &model = this->figure_models[i];
        const FigureOffer &offer = this->figure_offers[i];
        MapBgfxHud::Person person;
        person.key = model.id + QLatin1Char('#') + offer.variantId();
        person.name = figureName(model.id);
        person.picture = offer.pictures[std::min(std::size_t(offer.chosen), offer.pictures.size() - 1)];
        person.player = playerLooksLike(model, this->player_model) && offer.variantId() == this->player_variant;
        if (offer.variants.names.size() > 1)
            person.variants = offer.variants.names;
        person.variant = offer.variants.variantOf(offer.chosen);
        person.options = offer.variants.options;
        person.options_off = offer.variants.offOf(offer.chosen);
        people.append(person);
    }
    this->hud.setPeople(people);
    requestRedraw();
}

bool MapBgfxMapView::spawnPerson(int index, const MapGlobeWalking &walking)
{
    if (index < 0 || std::size_t(index) >= this->figure_models.size() || std::size_t(index) >= this->figure_offers.size() || !this->globe_ready || walking.drivingVehicle())
        return false;
    // Straight ahead, or beside it where somebody stands or it is steep.
    for (const double distance : {2.6, 3.8, 5.0})
        for (const double aside : {0.0, 25.0, -25.0, 50.0, -50.0})
        {
            const double heading = qDegreesToRadians(walking.headingDeg() + aside);
            CoordinateWGS84 place;
            double height = 0.0;
            if (!GeoWgs84Ellipsoid::offsetGeodetic(walking.longitudeDeg(), walking.latitudeDeg(), distance * std::sin(heading),
                                                   distance * std::cos(heading), &place.longitude_deg, &place.latitude_deg))
                continue;
            const MapGlobeSurfacePreparation::DrawnSurfaceHeight kind = this->globe_surface->preparation().drawnSurfaceHeightAt(
                place, 9000.0 * MapModel::MaxView3dVerticalExaggeration + 1000.0, &height);
            if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Unknown || !std::isfinite(height))
                continue;
            if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Flat)
                height = 0.0;
            if (std::abs(height - walking.groundHeightM()) > 0.8 * distance)
                continue;
            const GeoWgs84Ellipsoid::EcefPositionD feet = GeoWgs84Ellipsoid::geodeticToEcefD(place.longitude_deg, place.latitude_deg, height + 0.05);
            const std::vector<MapGlobeTerrainPhysics::Companion> &others = this->terrain_physics.companions();
            if (std::any_of(others.begin(), others.end(), [&feet](const MapGlobeTerrainPhysics::Companion &one)
                {
                    return one.place == MapGlobeTerrainPhysics::Companion::Place::OnFoot
                        && std::hypot(one.feet.x - feet.x, one.feet.y - feet.y, one.feet.z - feet.z) < 0.9;
                }))
                continue;
            requestRedraw();
            return this->terrain_physics.addCompanion(this->figure_models[std::size_t(index)].id, feet,
                                                       this->figure_offers[std::size_t(index)].variantId()) != 0;
        }
    return false;
}

bool MapBgfxMapView::openPersonMenu()
{
    for (const MapGlobeTerrainPhysics::Companion &one : this->terrain_physics.companions())
    {
        if (one.id != this->person_in_reach || one.id == 0)
            continue;
        using Behaviour = MapGlobeTerrainPhysics::Companion::Behaviour;
        this->person_menu_id = one.id;
        this->terrain_physics.attendCompanion(one.id);
        this->hud.setPersonMenu(true, figureName(one.model),
            one.behaviour == Behaviour::Follow ? MapBgfxHud::PersonChoice::Follow
                : one.behaviour == Behaviour::Roam ? MapBgfxHud::PersonChoice::Roam : MapBgfxHud::PersonChoice::Stand);
        requestRedraw();
        return true;
    }
    return false;
}

void MapBgfxMapView::closePersonMenu()
{
    this->person_menu_id = 0;
    this->terrain_physics.attendCompanion(0);
    this->hud.setPersonMenu(false);
    requestRedraw();
}

void MapBgfxMapView::choosePerson(MapBgfxHud::PersonChoice choice)
{
    using Behaviour = MapGlobeTerrainPhysics::Companion::Behaviour;
    const int id = this->person_menu_id;
    switch (choice)
    {
        case MapBgfxHud::PersonChoice::Stand: this->terrain_physics.setCompanionBehaviour(id, Behaviour::Stand); break;
        case MapBgfxHud::PersonChoice::Roam: this->terrain_physics.setCompanionBehaviour(id, Behaviour::Roam); break;
        case MapBgfxHud::PersonChoice::Follow: this->terrain_physics.setCompanionBehaviour(id, Behaviour::Follow); break;
        case MapBgfxHud::PersonChoice::Remove: this->terrain_physics.dismissCompanion(id); break;
        case MapBgfxHud::PersonChoice::Place:
            finishPlacingPerson(false);
            for (const MapGlobeTerrainPhysics::Companion &one : this->terrain_physics.companions())
                for (const std::unique_ptr<CompanionFigure> &own : this->companion_figures)
                    if (one.id == id && own->id == id && this->terrain_physics.carryCompanion(id, one.feet))
                    {
                        const double heading = own->figure.animator.headingDeg();
                        this->placing = Placing{id, one.feet, one.feet, heading, heading, heading};
                        this->hud.setPlacing(true);
                    }
            break;
    }
    requestRedraw();
}

void MapBgfxMapView::showAnimations()
{
    const PlayerFigure *figure = nullptr;
    if (this->person_menu_id != 0)
    {
        for (const std::unique_ptr<CompanionFigure> &own : this->companion_figures)
            if (own->id == this->person_menu_id && own->figure.ready)
                figure = &own->figure;
    }
    else if (this->hud.walkingMenuOpen() && loadPlayerFigure())
        figure = &this->player_figure;
    QVector<MapBgfxHud::AnimationGroup> groups;
    if (figure)
        for (const MapGlobeFigureConfig::AnimationGroup &group : figure->asset.config.animation_groups)
        {
            MapBgfxHud::AnimationGroup shown{group.name, {}, -1};
            for (const MapGlobeFigureConfig::Animation &animation : group.animations)
            {
                if (animation.clip == figure->animator.idlesBy().animation())
                    shown.playing = int(shown.animations.size());
                shown.animations.append(animation.title);
            }
            groups.append(shown);
        }
    this->hud.setAnimations(groups);
}

void MapBgfxMapView::playAnimation(int group, int animation)
{
    PlayerFigure *figure = &this->player_figure;
    for (const std::unique_ptr<CompanionFigure> &own : this->companion_figures)
        if (this->person_menu_id != 0 && own->id == this->person_menu_id)
            figure = &own->figure;
    const bool player = figure == &this->player_figure;
    if (player != (this->person_menu_id == 0))
        return; // gone meanwhile
    MapGlobeFigureConfig::Animation chosen;
    if (animation >= 0)
    {
        const std::vector<MapGlobeFigureConfig::AnimationGroup> &groups = figure->asset.config.animation_groups;
        if (group < 0 || std::size_t(group) >= groups.size() || std::size_t(animation) >= groups[std::size_t(group)].animations.size())
            return;
        chosen = groups[std::size_t(group)].animations[std::size_t(animation)];
    }
    if (player)
        this->player_animation = chosen;
    else if (chosen.clip < 0)
        figure->animator.stopAnimation();
    else
    {
        // Who walks about has to stand for it; who follows does so until the player goes on.
        for (const MapGlobeTerrainPhysics::Companion &one : this->terrain_physics.companions())
            if (one.id == this->person_menu_id && one.behaviour == MapGlobeTerrainPhysics::Companion::Behaviour::Roam)
            {
                this->terrain_physics.setCompanionBehaviour(one.id, MapGlobeTerrainPhysics::Companion::Behaviour::Stand);
                break;
            }
        figure->animator.playAnimation(chosen.clip, chosen.repeats);
    }
    requestRedraw();
}

void MapBgfxMapView::turnPlacedPerson(double steps)
{
    constexpr double StepDeg = 15.0;
    if (this->placing && std::isfinite(steps))
        this->placing->heading_wanted += StepDeg * steps;
}

bool MapBgfxMapView::placingGroundHeight(double longitude_deg, double latitude_deg, double *height_m) const
{
    const MapGlobeSurfacePreparation::DrawnSurfaceHeight kind = this->globe_surface->preparation().drawnSurfaceHeightAt(
        CoordinateWGS84{longitude_deg, latitude_deg}, 9000.0 * MapModel::MaxView3dVerticalExaggeration + 1000.0, height_m);
    if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Flat)
        *height_m = 0.0;
    if (kind != MapGlobeSurfacePreparation::DrawnSurfaceHeight::Unknown && std::isfinite(*height_m))
        return true;
    MapBgfxGlobeHeightCache::Source source;
    return drawnTerrainHeight(longitude_deg, latitude_deg, height_m, &source);
}

namespace
{
QVector2D overGround(const QVector3D &ecef, const GeoWgs84Ellipsoid::LocalFrame &frame)
{
    return QVector2D(QVector3D::dotProduct(ecef, frame.east), QVector3D::dotProduct(ecef, frame.north));
}
}

QVector2D MapBgfxMapView::placingTarget(const MapGlobeWalking &walking, const GeoWgs84Ellipsoid::LocalFrame &frame) const
{
    constexpr double HipM = 0.95;
    constexpr float FarthestM = 15.0f;
    const MapGlobeEyePose &eye = *this->map_model->globeEyePose();
    const QVector3D sight = eye.orientation.rotatedVector(QVector3D(0, 0, -1));
    const double heading = qDegreesToRadians(walking.headingDeg());
    QVector2D forward = overGround(sight, frame);
    const double level = double(forward.length());
    forward = level > 0.02 ? forward / float(level) : QVector2D(float(std::sin(heading)), float(std::cos(heading)));
    const QVector2D start = overGround(fromTo(this->player_feet, eye.eye), frame);
    // The camera may stand behind the player.
    const double reach = std::min(60.0, (double(FarthestM) + double(start.length())) / std::max(0.05, level));
    const std::optional<double> way = mapGlobeAimAboveGround([&](double along) -> std::optional<double>
    {
        double longitude = 0.0, latitude = 0.0, height = 0.0, ground = 0.0;
        const GeoWgs84Ellipsoid::EcefPositionD place{eye.eye.x + along * double(sight.x()), eye.eye.y + along * double(sight.y()),
                                                     eye.eye.z + along * double(sight.z())};
        if (!GeoWgs84Ellipsoid::ecefToGeodetic(place, &longitude, &latitude, &height)
            || !placingGroundHeight(longitude, latitude, &ground))
            return std::nullopt;
        return height - ground;
    }, HipM, reach);
    const QVector2D target = way ? start + overGround(sight, frame) * float(*way) : forward * FarthestM;
    // Never behind the player's back.
    const float ahead = QVector2D::dotProduct(target, forward);
    if (ahead < 0.05f)
        return forward * 0.05f;
    return target.length() > FarthestM ? target.normalized() * FarthestM : target;
}

void MapBgfxMapView::measurePlacing(const MapGlobeWalking &walking, const GeoWgs84Ellipsoid::LocalFrame &frame,
                                    const QVector2D &direction)
{
    Placing &now = *this->placing;
    const std::vector<std::unique_ptr<CompanionFigure>>::const_iterator own = std::find_if(this->companion_figures.begin(),
        this->companion_figures.end(), [&now](const std::unique_ptr<CompanionFigure> &one) { return one->id == now.id; });
    if (own == this->companion_figures.end() || !(*own)->figure.ready || !(*own)->figure.surface)
    {
        now.contact_m = 0.7;
        return;
    }
    const PlayerFigure &him = (*own)->figure;
    // Who looks out of eyes without a figure is as big as whom he places.
    const PlayerFigure &player = this->player_figure.ready && this->player_figure.surface ? this->player_figure : him;
    const bool shown = &player == &this->player_figure && player.visible && player.feet;
    MapGlobeCharacterAnimator standing;
    if (!shown)
    {
        standing.useStridesOf(player.asset);
        standing.reset(walking.headingDeg());
        standing.setCrouch(walking.crouchShare());
        standing.setPosture(walking.posture());
    }
    const MapGlobeCharacterAnimator &animator = shown ? player.animator : standing;
    const std::vector<QVector3D> first = player.surface->places(animator.skinMatrices(player.asset),
                                                                   {}, animator.headingDeg());
    const std::vector<QVector3D> second = him.surface->places(him.animator.skinMatrices(him.asset), {}, now.heading);
    const double higher = double(QVector3D::dotProduct(fromTo(this->player_feet, now.feet), frame.up));
    // Hair and cloth give way.
    now.contact_m = mapGlobeFigureContactM(std::span(first).first(player.surface->bodyPlaces()),
                                           std::span(second).first(him.surface->bodyPlaces()), direction, higher);
}

bool MapBgfxMapView::roomForPlaced() const
{
    constexpr double NearM = 2.5;
    const Placing &now = *this->placing;
    if (!this->terrain_physics.personFits(now.feet))
        return false;
    double longitude = 0.0, latitude = 0.0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(now.feet, &longitude, &latitude))
        return false;
    const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(longitude, latitude, 0.0);
    const PlayerFigure *him = nullptr;
    for (const std::unique_ptr<CompanionFigure> &own : this->companion_figures)
        if (own->id == now.id && own->figure.ready && own->figure.surface)
            him = &own->figure;
    std::vector<QVector3D> his;
    for (const MapGlobeTerrainPhysics::Companion &one : this->terrain_physics.companions())
    {
        if (one.id == now.id || one.place != MapGlobeTerrainPhysics::Companion::Place::OnFoot)
            continue;
        const QVector3D between = fromTo(one.feet, now.feet);
        const QVector2D away = overGround(between, frame);
        const double distance = double(away.length());
        const double higher = double(QVector3D::dotProduct(between, frame.up));
        if (distance > NearM || std::abs(higher) > NearM)
            continue;
        const PlayerFigure *other = nullptr;
        for (const std::unique_ptr<CompanionFigure> &own : this->companion_figures)
            if (own->id == one.id && own->figure.ready && own->figure.surface && own->figure.visible)
                other = &own->figure;
        if (!him || !other || distance < 0.05)
        {
            if (distance < 0.7)
                return false;
            continue;
        }
        if (his.empty())
            his = him->surface->places(him->animator.skinMatrices(him->asset), {}, now.heading);
        const std::vector<QVector3D> theirs = other->surface->places(other->animator.skinMatrices(other->asset), {},
                                                                     other->animator.headingDeg());
        if (distance < mapGlobeFigureContactM(std::span(theirs).first(other->surface->bodyPlaces()), std::span(his).first(him->surface->bodyPlaces()),
                                              away / float(distance), higher))
            return false;
    }
    return true;
}

void MapBgfxMapView::advancePlacing(const MapGlobeWalking &walking, double seconds)
{
    if (!this->placing || !(seconds > 0.0))
        return;
    // The bodies are measured this often, and only when they are close.
    constexpr double MeasuredEveryS = 0.05;
    constexpr double CloseM = 3.0;
    Placing &now = *this->placing;
    double longitude = 0.0, latitude = 0.0, height = 0.0;
    if (GeoWgs84Ellipsoid::ecefToGeodetic(this->player_feet, &longitude, &latitude, &height))
    {
        const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(longitude, latitude, 0.0);
        const QVector2D target = placingTarget(walking, frame);
        // Close behind the view, calmer than the hand that moves it.
        const QVector2D before = overGround(fromTo(this->player_feet, now.feet), frame);
        QVector2D place = before + (target - before) * float(1.0 - std::exp(-22.0 * seconds));
        const QVector2D direction = place.length() > 0.02f ? place.normalized() : target.normalized();
        now.heading += (now.heading_wanted - now.heading) * (1.0 - std::exp(-9.0 * seconds));
        now.contact_seconds += seconds;
        const bool measured = now.contact_seconds >= MeasuredEveryS;
        if (measured)
        {
            now.contact_seconds = 0.0;
            if (double(place.length()) < CloseM)
                measurePlacing(walking, frame, direction);
        }
        if (double(place.length()) < now.contact_m)
            place = direction * float(now.contact_m);
        const GeoWgs84Ellipsoid::EcefPositionD over{
            this->player_feet.x + double(place.x()) * double(frame.east.x()) + double(place.y()) * double(frame.north.x()),
            this->player_feet.y + double(place.x()) * double(frame.east.y()) + double(place.y()) * double(frame.north.y()),
            this->player_feet.z + double(place.x()) * double(frame.east.z()) + double(place.y()) * double(frame.north.z())};
        double ground = 0.0;
        if (GeoWgs84Ellipsoid::ecefToGeodetic(over, &longitude, &latitude, &height) && placingGroundHeight(longitude, latitude, &ground))
            now.feet = GeoWgs84Ellipsoid::geodeticToEcefD(longitude, latitude, ground);
        if (measured)
            now.room = roomForPlaced();
    }
    if (!this->terrain_physics.carryCompanion(now.id, now.feet))
    {
        this->placing.reset();
        this->hud.setPlacing(false);
    }
    requestRedraw();
}

bool MapBgfxMapView::finishPlacingPerson(bool confirmed)
{
    if (!this->placing)
        return true;
    const Placing now = *this->placing;
    if (confirmed)
    {
        if (!roomForPlaced())
        {
            this->hud.setPlacing(true, true);
            requestRedraw();
            QTimer::singleShot(2500, this, [this]()
            {
                this->hud.setPlacing(this->placing.has_value());
                requestRedraw();
            });
            return false;
        }
    }
    else
        this->terrain_physics.carryCompanion(now.id, now.from);
    this->terrain_physics.releaseCompanion(now.id, confirmed);
    for (const std::unique_ptr<CompanionFigure> &own : this->companion_figures)
        if (own->id == now.id)
        {
            own->figure.animator.hold(confirmed ? now.heading_wanted : now.heading_from);
            if (!confirmed)
            {
                own->figure.feet = now.from;
                own->figure.carried_mps = {};
                own->figure.cloth.restart();
            }
        }
    this->placing.reset();
    this->hud.setPlacing(false);
    requestRedraw();
    return true;
}

void MapBgfxMapView::loadPlayerTemplate()
{
    if (this->player_template.upload_attempted)
        return;
    FigureSources sources{this->player_figure_source, explorerFigure};
    for (const FigureModel &one : this->figure_models)
        if (one.id == this->player_model_shown)
            sources.insert(sources.begin(), one.load);
    startFigureLoad(this->player_template, sources);
}

bool MapBgfxMapView::loadPlayerFigure()
{
    if (!this->player_figure.upload_attempted)
    {
        loadPlayerTemplate();
        if (!this->player_template.load)
            copyFigure(this->player_figure, this->player_template, 0, this->player_variant_shown);
    }
    return this->player_figure.ready;
}

namespace
{
// The camera in the axes of a figure's model: right, up, forwards.
QVector3D cameraInModel(const GeoWgs84Ellipsoid::EcefPositionD &camera, const GeoWgs84Ellipsoid::EcefPositionD &origin,
                        const QMatrix4x4 &basis)
{
    const QVector3D away(float(camera.x - origin.x), float(camera.y - origin.y), float(camera.z - origin.z));
    return {QVector3D::dotProduct(away, basis.column(0).toVector3D()), QVector3D::dotProduct(away, basis.column(2).toVector3D()),
            QVector3D::dotProduct(away, basis.column(1).toVector3D())};
}

// Where a camera looks, in the same axes.
QVector3D directionInModel(const QQuaternion &orientation, const QMatrix4x4 &basis)
{
    const QVector3D forward = orientation.rotatedVector(QVector3D(0, 0, -1));
    return {QVector3D::dotProduct(forward, basis.column(0).toVector3D()), QVector3D::dotProduct(forward, basis.column(2).toVector3D()),
            QVector3D::dotProduct(forward, basis.column(1).toVector3D())};
}
}

std::optional<MapBgfxMapView::VehiclePose> MapBgfxMapView::occupiedVehiclePose(MapGlobeSeat *seat) const
{
    for (const MapGlobeVehiclePlacement &vehicle : this->vehicles)
    {
        if (vehicle.id != this->terrain_physics.occupiedVehicleId() || !vehicle.physical_state)
            continue;
        const std::optional<MapGlobeVehicleBounds> &bounds = vehicle.kind == MapGlobeVehicleKind::Sherp ? this->vehicle_bounds
            : vehicle.kind == MapGlobeVehicleKind::Motorbike ? this->motorbike_bounds
            : vehicle.kind == MapGlobeVehicleKind::Buggy ? this->buggy.bounds : this->desert_buggy.bounds;
        if (!bounds)
            return std::nullopt;
        // As it is drawn.
        const aowis::physics::BodyState &state = *vehicle.physical_state;
        const aowis::physics::Vector origin = mapGlobeVehicleModelOrigin(state, *bounds);
        VehiclePose pose;
        pose.origin = {origin.x, origin.y, origin.z};
        pose.basis.setColumn(0, QVector4D(float(state.axisX.x), float(state.axisX.y), float(state.axisX.z), 0.0f));
        pose.basis.setColumn(1, QVector4D(float(-state.axisZ.x), float(-state.axisZ.y), float(-state.axisZ.z), 0.0f));
        pose.basis.setColumn(2, QVector4D(float(state.axisY.x), float(state.axisY.y), float(state.axisY.z), 0.0f));
        *seat = mapGlobeSeat(vehicle.kind);
        if (vehicle.kind == MapGlobeVehicleKind::Motorbike && vehicle.wheel_states && this->motorbike_gpu.wheelRig())
            mapGlobeTurnHandlebar(*seat, this->motorbike_gpu.wheelRig()->steeringPivot,
                                  this->motorbike_gpu.wheelRig()->steeringAxis, (*vehicle.wheel_states)[0].steerAngle);
        return pose;
    }
    return std::nullopt;
}

bool MapBgfxMapView::placeOwnEyes(MapGlobeWalking &walking, const std::optional<QVector3D> &before, double seconds)
{
    const PlayerFigure &figure = this->player_figure;
    std::optional<QVector3D> offset;
    if (this->own_view != OwnView::None && figure.ready && walking.ownEyes())
    {
        const MapGlobeEyePose usual = walking.eyePose();
        std::vector<QMatrix4x4> matrices;
        std::optional<VehiclePose> place;
        if (this->own_view == OwnView::Seated)
        {
            MapGlobeSeat seat;
            place = occupiedVehiclePose(&seat);
            if (place)
                matrices = mapGlobeSeatedPose(figure.asset, seat, float(figure.bounds.maximum.y));
        }
        else if (figure.feet)
        {
            place = VehiclePose{*figure.feet, figureBasis(figure)};
            matrices = figure.animator.skinMatrices(figure.asset);
        }
        std::optional<QVector3D> eye = !place || matrices.empty() ? std::nullopt
            : figure.eyes.eye(matrices, directionInModel(usual.orientation, place->basis),
                              this->own_view == OwnView::Seated ? 0.0 : figure.animator.uprightShare());
        if (eye)
        {
            // Steps rock the head; eyes make up for some of that.
            if (this->own_eyes && (*eye - *this->own_eyes).length() < 0.6f)
                eye = *this->own_eyes + (*eye - *this->own_eyes) * float(1.0 - std::exp(-std::max(0.0, seconds) / 0.10));
            this->own_eyes = eye;
            const QVector3D away = place->basis.mapVector(QVector3D(eye->x(), eye->z(), eye->y()))
                * float(this->own_view == OwnView::OnFoot ? figure.scale : 1.0);
            const QVector3D by(float(place->origin.x - usual.eye.x + double(away.x())), float(place->origin.y - usual.eye.y + double(away.y())),
                               float(place->origin.z - usual.eye.z + double(away.z())));
            // Somebody else's idea of where he is.
            if (by.length() < 1.5f)
                offset = by;
        }
    }
    if (!offset)
        this->own_eyes.reset();
    walking.setFigureEyes(offset);
    return offset.has_value() != before.has_value() || (offset && (*offset - *before).length() > 1e-4f);
}

void MapBgfxMapView::showPlayerFigure(PlayerFigure &figure, const std::vector<QMatrix4x4> &matrices)
{
    if (figure.loose == PlayerFigure::Loose::Carried)
        figure.gpu.pose(matrices);
    else if (figure.loose == PlayerFigure::Loose::AsBefore && figure.gpu.posedByCard())
        figure.gpu.poseAgain(matrices);
    else
        figure.gpu.pose(matrices, figure.cloth.vertices(), figure.cloth.fibreBends());
}

void MapBgfxMapView::appendSeatedFigures(const MapGlobeVehiclePlacement &vehicle, std::vector<MapBgfxGlobeVehicleDrawPose> &poses)
{
    if (vehicle.id != this->terrain_physics.occupiedVehicleId())
        return;
    const MapBgfxGlobeVehicleDrawPose pose = poses.back();
    const bool own = this->own_view == OwnView::Seated;
    const bool shown = this->terrain_physics.seatedFigureVisible() || own;
    const bool settles = vehicle.kind == MapGlobeVehicleKind::Sherp && this->player_figure.ready
        && !(this->player_figure.seated && this->player_figure.settled());
    if (shown || settles)
    {
        MapGlobeSeat seat = mapGlobeSeat(vehicle.kind);
        if (vehicle.kind == MapGlobeVehicleKind::Motorbike && vehicle.wheel_states && this->motorbike_gpu.wheelRig())
            mapGlobeTurnHandlebar(seat, this->motorbike_gpu.wheelRig()->steeringPivot,
                                  this->motorbike_gpu.wheelRig()->steeringAxis, (*vehicle.wheel_states)[0].steerAngle);
        if (loadPlayerFigure())
        {
            const std::size_t before = poses.size();
            appendSeatedFigure(this->player_figure, seat, vehicle, pose, poses);
            if (poses.size() > before && shown)
                poses.back().without_head = own;
            else
                poses.resize(before);
        }
    }
    // The passengers are also seen from the driver's own eyes.
    const std::vector<MapGlobeSeat> seats = mapGlobePassengerSeats(vehicle.kind);
    const std::vector<MapGlobeTerrainPhysics::Companion> &companions = this->terrain_physics.companions();
    for (std::size_t i = 0; i < std::min(companions.size(), this->companion_figures.size()); ++i)
        if (companions[i].place == MapGlobeTerrainPhysics::Companion::Place::Riding
            && companions[i].seat < seats.size() && loadCompanionFigure(*this->companion_figures[i]))
            appendSeatedFigure(this->companion_figures[i]->figure, seats[companions[i].seat], vehicle, pose, poses);
}

// The pose is the simulated transform of the vehicle's body.
void MapBgfxMapView::appendSeatedFigure(PlayerFigure &figure, const MapGlobeSeat &seat, const MapGlobeVehiclePlacement &vehicle,
                                        MapBgfxGlobeVehicleDrawPose pose, std::vector<MapBgfxGlobeVehicleDrawPose> &poses)
{
    std::vector<QMatrix4x4> matrices = mapGlobeSeatedPose(figure.asset, seat, float(figure.bounds.maximum.y));
    if (matrices.empty())
        return;
    mapGlobeBreathe(figure.asset, matrices, figure.exertion, 1.0);
    pose.origin = movedBy(pose.origin, mapGlobeTurnToSeat(seat, pose.basis));
    const QVector3D forward = pose.basis.column(1).toVector3D();
    double longitude = 0.0;
    double latitude = 0.0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(pose.origin, &longitude, &latitude))
        return;
    const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(longitude, latitude, 0.0);
    const double heading = std::atan2(double(QVector3D::dotProduct(forward, frame.east)),
                                      double(QVector3D::dotProduct(forward, frame.north)));
    // Along the vehicle's own axes; the wind settles at what the seat gets.
    QVector3D moving;
    if (vehicle.physical_state)
    {
        const aowis::physics::Vector &v = vehicle.physical_state->linearVelocity;
        const QVector3D speed(float(v.x), float(v.y), float(v.z));
        moving = QVector3D(QVector3D::dotProduct(speed, pose.basis.column(0).toVector3D()),
                           QVector3D::dotProduct(speed, forward), QVector3D::dotProduct(speed, pose.basis.column(2).toVector3D()));
        const float fast = moving.length();
        if (fast > 0.1f)
        {
            figure.rest_seconds = 0.0;
            moving *= seat.most_wind_mps * std::tanh(fast / seat.most_wind_mps) / fast;
        }
    }
    if (!figure.seated)
    {
        figure.seated = true;
        figure.cloth.restart();
        figure.cloth_seconds = figure.rest_seconds = figure.settled_seconds = 0.0;
    }
    std::vector<MapGlobeCharacterCloth::Support> supports;
    for (const MapGlobeSeatSupport &one : mapGlobeSeatSupports(seat, vehicle.kind))
        supports.push_back({one.middle, one.half});
    figure.cloth.sit(true, mapGlobeSitsAstride(vehicle.kind), supports);
    std::optional<QVector3D> camera;
    if (this->map_model->globeEyePose())
        camera = cameraInModel(this->map_model->globeEyePose()->eye, pose.origin, pose.basis);
    if (this->own_view == OwnView::Seated && &figure == &this->player_figure && this->map_model->globeEyePose())
        figure.eyes.look(matrices, directionInModel(this->map_model->globeEyePose()->orientation, pose.basis));
    else
        figure.face.advance(figure.cloth_seconds, matrices, camera, figure.exertion.level(), figure.exertion.breath());
    const bool closed = vehicle.kind == MapGlobeVehicleKind::Sherp;
    const double east = std::sin(heading) * moving.y() + std::cos(heading) * moving.x();
    const double north = std::cos(heading) * moving.y() - std::sin(heading) * moving.x();
    figure.advanceLoose(matrices, heading * 180.0 / std::numbers::pi, closed ? QVector3D() : QVector3D(float(east), float(north), moving.z()), false, 0.0,
                        camera ? double(camera->length()) : 0.0, closed);
    showPlayerFigure(figure, matrices);
    figure.seated_bounds.minimum = {seat.hip.x() - 0.9, seat.hip.y() - 1.0, seat.hip.z() - 1.0};
    figure.seated_bounds.maximum = {seat.hip.x() + 0.9, seat.hip.y() + 1.2, seat.hip.z() + 1.3};
    pose.wheels = nullptr;
    pose.entrance = {};
    pose.gpu = &figure.gpu;
    pose.bounds = &figure.seated_bounds;
    pose.sheltered = closed;
    poses.push_back(pose);
}

std::vector<MapGlobeCharacterCloth::Neighbour> MapBgfxMapView::neighboursOf(const PlayerFigure *figure, std::span<const Body> bodies)
{
    constexpr float NearM = 1.5f, FarthestM = 2.4f; // standing, and lying at full length
    const std::span<const Body>::iterator own = std::find_if(bodies.begin(), bodies.end(), [figure](const Body &one) { return one.figure == figure; });
    std::vector<MapGlobeCharacterCloth::Neighbour> result;
    if (own == bodies.end())
        return result;
    const std::function<QVector3D(const QVector3D &)> turned = [&own](const QVector3D &v)
    {
        return QVector3D(QVector3D::dotProduct(v, own->basis.column(0).toVector3D()), QVector3D::dotProduct(v, own->basis.column(2).toVector3D()),
                         QVector3D::dotProduct(v, own->basis.column(1).toVector3D()));
    };
    for (const Body &other : bodies)
    {
        const QVector3D between = fromTo(own->feet, other.feet);
        const bool upright = !other.hanging.empty() && !own->hanging.empty();
        if (other.figure == figure || other.parts.empty() || between.length() > (upright ? NearM : FarthestM))
            continue;
        MapGlobeCharacterCloth::Neighbour one;
        one.feet = turned(between);
        one.hanging = other.hanging;
        for (const aowis::physics::RagdollPart &part : other.parts)
        {
            const std::array<QVector3D, 2> ends = MapGlobeCharacterRagdoll::ends(part);
            const std::function<QVector3D(const QVector3D &)> placed = [&](const QVector3D &v)
            {
                return one.feet + turned(other.basis.mapVector(QVector3D(v.x(), v.z(), v.y())));
            };
            one.limbs.push_back({placed(ends[0]), placed(ends[1]), float(part.radius)});
        }
        result.push_back(std::move(one));
    }
    return result;
}

void MapBgfxMapView::appendFiguresOnFoot(std::vector<MapBgfxGlobeVehicleDrawPose> &poses)
{
    const bool on_ground = walkingOnGround();
    if (this->player_figure.visible && !on_ground && this->companion_figures.empty())
        return;
    MapGlobeCameraBasis basis;
    this->globe_camera.viewProjectionMatrix(&basis);
    GeoWgs84Ellipsoid::EcefPositionD eye = this->globe_camera.renderOriginEcef();
    eye = {eye.x + double(basis.eye.x()), eye.y + double(basis.eye.y()), eye.z + double(basis.eye.z())};
    if (!on_ground)
    {
        // Everybody stands where he was, still, as long as he can be made out.
        constexpr double SeenM = 1500.0;
        const std::vector<MapGlobeTerrainPhysics::Companion> &companions = this->terrain_physics.companions();
        for (std::size_t i = 0; i < std::min(companions.size(), this->companion_figures.size()); ++i)
        {
            const GeoWgs84Ellipsoid::EcefPositionD &feet = companions[i].feet;
            PlayerFigure &figure = this->companion_figures[i]->figure;
            figure.visible = companions[i].place == MapGlobeTerrainPhysics::Companion::Place::OnFoot
                && std::hypot(eye.x - feet.x, eye.y - feet.y, eye.z - feet.z) < SeenM;
            if (figure.visible)
                figure.feet = onDrawnTerrain(feet);
        }
    }
    struct Step
    {
        PlayerFigure *figure;
        std::vector<QMatrix4x4> matrices;
        QVector3D camera;
        std::optional<QVector3D> own_look; // out of these eyes
        MapGlobeCharacterRagdoll::Parts parts = {};
    };
    std::vector<Step> steps;
    const std::function<void(PlayerFigure &)> add = [&](PlayerFigure &figure)
    {
        if (figure.visible && figure.feet && figure.ready)
            steps.push_back({&figure, {}, cameraInModel(eye, *figure.feet, figureBasis(figure)) / float(figure.scale), std::nullopt});
    };
    if (on_ground && this->player_figure.visible && loadPlayerFigure())
    {
        add(this->player_figure);
        if (this->own_view == OwnView::OnFoot && !steps.empty())
            steps.front().own_look = directionInModel(this->map_model->globeEyePose()->orientation, figureBasis(this->player_figure));
    }
    for (const std::unique_ptr<CompanionFigure> &companion : this->companion_figures)
        if (companion->figure.visible && loadCompanionFigure(*companion))
            add(companion->figure);
    const std::function<void(Step &)> pose = [this](Step &step)
    {
        PlayerFigure &figure = *step.figure;
        figure.cloth.sit(false);
        // Bent over, cloth has to follow the legs as well.
        figure.cloth.lie(figure.animator.posture().low() > 0.0 || figure.animator.leansOnKnees(), figure.animator.posture().low() <= 0.0);
        if (figure.fallen && figure.ragdoll && figure.ragdoll->ready())
        {
            step.matrices = fallenPose(figure);
            tumbleCloth(figure, step.matrices);
        }
        else
        {
            figure.cloth.stopTumbling();
            step.matrices = figure.animator.skinMatrices(figure.asset);
        }
        mapGlobeBreathe(figure.asset, step.matrices, figure.exertion, figure.fallen || step.own_look ? 1.0 : figure.animator.posture().low());
        constexpr float HandsSeenM = 30.0f;
        if (!figure.fallen && figure.animator.posture().low() <= 0.0 && step.camera.length() < HandsSeenM)
            figure.hands.keepOut(step.matrices);
        if (step.own_look)
            figure.eyes.look(step.matrices, *step.own_look);
        else
            figure.face.advance(figure.cloth_seconds, step.matrices, step.camera,
                                std::max(figure.exertion.level(), 0.3 * figure.animator.runShare()), figure.exertion.breath());
        if (figure.ragdoll)
            step.parts = figure.ragdoll->parts(step.matrices);
    };
    const std::function<void(Step &)> hang = [this](Step &step)
    {
        PlayerFigure &figure = *step.figure;
        if (!figure.ground_normal.isNull())
        {
            const QMatrix4x4 basis = figureBasis(figure);
            figure.cloth.setGround(QVector3D(QVector3D::dotProduct(figure.ground_normal, basis.column(0).toVector3D()),
                                           QVector3D::dotProduct(figure.ground_normal, basis.column(2).toVector3D()),
                                           QVector3D::dotProduct(figure.ground_normal, basis.column(1).toVector3D())));
        }
        figure.advanceLoose(step.matrices, figure.animator.headingDeg(),
                            figure.carried_mps + QVector3D(float(figure.animator.eastMps()), float(figure.animator.northMps()), float(figure.up_mps)),
                            figure.airborne, std::max(figure.animator.crouchShare(), figure.animator.posture().low()),
                            step.own_look ? 0.0 : double(step.camera.length()));
    };
#ifndef Q_OS_WASM
    const std::function<void(const std::function<void(Step &)> &)> each = [this, &steps](const std::function<void(Step &)> &act)
    {
        for (std::size_t i = 1; i < steps.size(); ++i)
            this->figure_workers.start([&act, &steps, i]() { act(steps[i]); });
        if (!steps.empty())
            act(steps.front());
        this->figure_workers.waitForDone();
    };
#else
    const std::function<void(const std::function<void(Step &)> &)> each = [&steps](const std::function<void(Step &)> &act)
    {
        for (Step &step : steps)
            act(step);
    };
#endif
    each(pose);
    std::vector<Body> bodies;
    for (const Step &step : steps)
        bodies.push_back({step.figure, *step.figure->feet, figureBasis(*step.figure), step.parts, step.figure->cloth.hangingWidths()});
    // Cloth gives way to the player also when his own view does not show him.
    if (on_ground && (steps.empty() || steps.front().figure != &this->player_figure))
    {
        double longitude = 0.0, latitude = 0.0;
        MapGlobeCharacterRagdoll::Parts parts = MapGlobeCharacterRagdoll::standing();
        // Where his arms are nobody knows.
        parts.erase(parts.begin() + MapGlobeCharacterRagdoll::UpperArmL, parts.begin() + MapGlobeCharacterRagdoll::HandR + 1);
        if (GeoWgs84Ellipsoid::ecefToGeodetic(this->player_feet, &longitude, &latitude))
        {
            const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(longitude, latitude, 0.0);
            QVector2D ahead(-QVector3D::dotProduct(basis.right, frame.north), QVector3D::dotProduct(basis.right, frame.east));
            ahead = ahead.length() > 0.01f ? ahead.normalized() : QVector2D(0.0f, 1.0f);
            QMatrix4x4 place;
            place.setColumn(0, QVector4D(frame.east * ahead.y() - frame.north * ahead.x(), 0.0f));
            place.setColumn(1, QVector4D(frame.east * ahead.x() + frame.north * ahead.y(), 0.0f));
            place.setColumn(2, QVector4D(frame.up, 0.0f));
            bodies.push_back({nullptr, this->player_feet, place, std::move(parts), {}});
        }
    }
    for (Step &step : steps)
        step.figure->cloth.setNeighbours(neighboursOf(step.figure, bodies));
    // Each has a physics world of its own.
    each(hang);
    for (const Step &step : steps)
    {
        const std::size_t before = poses.size();
        appendPlayerFigure(*step.figure, step.matrices, poses);
        if (poses.size() > before)
            poses.back().without_head = step.own_look.has_value();
    }
}

bool MapBgfxMapView::walkingOnGround() const
{
    const std::optional<MapGlobeEyePose> &eye = this->map_model->globeEyePose();
    return eye && eye->ground_walk && !(eye->transition_distance_m > 0.0);
}

GeoWgs84Ellipsoid::EcefPositionD MapBgfxMapView::onDrawnTerrain(const GeoWgs84Ellipsoid::EcefPositionD &origin) const
{
    CoordinateWGS84 place;
    double stored = 0.0, height = 0.0;
    if (walkingOnGround() || !GeoWgs84Ellipsoid::ecefToGeodetic(origin, &place.longitude_deg, &place.latitude_deg, &stored))
        return origin;
    const MapGlobeSurfacePreparation::DrawnSurfaceHeight kind = this->globe_surface->preparation().drawnSurfaceHeightAt(
        place, 9000.0 * MapModel::MaxView3dVerticalExaggeration + 1000.0, &height);
    if (kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Unknown || !std::isfinite(height))
        return origin;
    return GeoWgs84Ellipsoid::geodeticToEcefD(place.longitude_deg, place.latitude_deg,
        kind == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Flat ? 0.0 : height);
}

QMatrix4x4 MapBgfxMapView::figureBasis(const PlayerFigure &figure) const
{
    double longitude = 0.0;
    double latitude = 0.0;
    if (!figure.feet || !GeoWgs84Ellipsoid::ecefToGeodetic(*figure.feet, &longitude, &latitude))
        return {};
    const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(longitude, latitude, 0.0);
    QMatrix4x4 basis;
    basis.setColumn(0, QVector4D(frame.east, 0.0f));
    basis.setColumn(1, QVector4D(frame.north, 0.0f));
    basis.setColumn(2, QVector4D(frame.up, 0.0f));
    basis.rotate(-float(figure.animator.headingDeg()), 0.0f, 0.0f, 1.0f);
    const double low = figure.animator.posture().low();
    if (low > 0.0 && !figure.ground_normal.isNull())
    {
        // Whoever crawls lies along the slope, up to what the player can climb.
        const float slope = qRadiansToDegrees(std::acos(std::clamp(QVector3D::dotProduct(frame.up, figure.ground_normal), -1.0f, 1.0f)));
        const QVector3D axis = QVector3D::crossProduct(frame.up, figure.ground_normal);
        if (slope > 0.05f && axis.lengthSquared() > 1.0e-10f)
        {
            QMatrix4x4 tilt;
            tilt.rotate(std::min(slope, 45.0f) * float(low), axis.normalized());
            basis = tilt * basis;
        }
    }
    return basis;
}

void MapBgfxMapView::appendPlayerFigure(PlayerFigure &figure, const std::vector<QMatrix4x4> &matrices,
                                        std::vector<MapBgfxGlobeVehicleDrawPose> &poses)
{
    showPlayerFigure(figure, matrices);
    double longitude = 0.0;
    double latitude = 0.0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(*figure.feet, &longitude, &latitude))
        return;
    const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(longitude, latitude, 0.0);
    QMatrix4x4 basis = figureBasis(figure);
    basis.scale(float(figure.scale));
    const QVector3D enu = mapBgfxHillshadeLightEnu();
    const QVector3D light = frame.east * enu.x() + frame.north * enu.y() + frame.up * enu.z();
    poses.push_back({*figure.feet, basis, light, frame.up, nullptr, {}, &figure.gpu,
                     figure.fallen || figure.animator.posture().low() > 0.0 ? &figure.low_bounds : &figure.bounds});
}

bool MapBgfxMapView::cachedTerrainElevationAtCoordinate(const CoordinateWGS84 &coordinate,
                                                        double *elevation_m) const
{
    return this->terrain_navigation.cachedTerrainElevationAtCoordinate(coordinate, elevation_m);
}

bool MapBgfxMapView::globeSurfaceRayHitAtScreen(const QPointF &screen_position,
                                                MapGlobeSurfaceHit *hit) const
{
    // Viewport as of the last frame or resize.
    return this->terrain_navigation.surfaceRayHitAtScreen(screen_position, hit);
}

bool MapBgfxMapView::globeSurfacePointAtScreen(const QPointF &screen_position,
                                               GeoWgs84Ellipsoid::EcefPositionD *point)
{
    if (!this->globe_ready)
        return false;
    this->terrain_navigation.setViewportSize(globeViewportSize());
    MapGlobeSurfaceHit hit;
    if (!this->terrain_navigation.surfaceRayHitAtScreen(screen_position, &hit))
        return false;
    *point = hit.ecef_position;
    return true;
}

void MapBgfxMapView::setTerrainWireframeVisible(bool visible)
{
    requestRedraw();
    this->globe_surface->setWireframeVisible(visible);
}

void MapBgfxMapView::setMapTilesVisible(bool visible)
{
    requestRedraw();
    this->globe_surface->setMapVisible(visible);
}

void MapBgfxMapView::setTerrainHillshadeVisible(bool visible)
{
    requestRedraw();
    this->globe_surface->setHillshadeVisible(visible);
}

bool MapBgfxMapView::terrainHillshadeVisible() const
{
    return this->globe_surface->hillshadeVisible();
}

bool MapBgfxMapView::terrainWireframeVisible() const
{
    return this->globe_surface->preparation().wireframeVisible();
}

bool MapBgfxMapView::mapTilesVisible() const
{
    return this->globe_surface->mapVisible();
}

void MapBgfxMapView::setNetworkSnapshot(const NetworkRenderSnapshot &snapshot)
{
    requestRedraw();
    // The globe builds its geometry on its next frame (implicitly shared).
    this->globe_network.setNetworkSnapshot(snapshot);
    // Retained geometry revisions change only with model changes, not zoom.
    const MapRetainedNetworkUpdate update = this->retained_scene.setSnapshot(snapshot);
    // New entities or renamed ones: the labels read the IDs again.
    if (update.geometry_changed || update.visual_changed)
        this->labels_dirty = true;
    if (update.geometry_changed)
    {
        // Identity for picking (hit -> uuid) and highlights (uuid -> entity).
        this->uuid_by_entity_key.clear();
        this->entity_key_by_uuid.clear();
        const NetworkRenderSnapshot &retained = this->retained_scene.snapshot();
        for (const NetworkRenderNode &node : retained.nodes)
        {
            const quint64 key = MapBgfx2dScene::entityKey(node.entity_type, node.render_id);
            this->uuid_by_entity_key.insert(key, node.uuid);
            this->entity_key_by_uuid.insert(node.uuid, key);
        }
        for (const NetworkRenderLink &link : retained.links)
        {
            const quint64 key = MapBgfx2dScene::entityKey(link.entity_type, link.render_id);
            this->uuid_by_entity_key.insert(key, link.uuid);
            this->entity_key_by_uuid.insert(link.uuid, key);
        }
        this->highlights_dirty = true;
        // New render ids: entity classes and the uuid-based states again.
        this->entity_classes_dirty = true;
        this->entity_state_dirty = true;
    }
    // A network opened in Globe mode: load the DEM of the current camera now
    // and arm the one-shot for the fitted camera that normally follows
    // (signalNetworkLoaded fits after the snapshot).
    if (update.geometry_changed && this->globe_ready && this->terrain_repository != nullptr
        && this->map_model->viewMode() == MapViewMode::Globe)
    {
        this->globe_terrain_prime_pending = true;
        syncGlobeCameraHeight(true);
        this->globe_surface->requestTerrainForCurrentView(globeViewportSize());
    }
    if (update.geometry_changed && this->prepared_2d_scenes.prepare(mapBgfx2dNetworkInput(this->retained_scene)))
    {
        MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::Bgfx2dScenePrepared);
        qInfo() << "bgfx retained geometry prepared" << snapshot.geometry_revision
                << "links" << this->prepared_2d_scenes.active().linkPolylines().size()
                << "link segments" << this->prepared_2d_scenes.active().linkSegmentCount()
                // Demand points are snapshot nodes (entity DemandPoint).
                << "nodes incl. demand points" << this->prepared_2d_scenes.active().networkNodes().size()
                << "attachments" << this->prepared_2d_scenes.active().attachments().size();
    }
    // The heatmap's markers sit on the nodes.
    if (update.geometry_changed)
        syncGlobeHeatmap();
}

void MapBgfxMapView::setNodeDeclutteringEnabled(bool enabled)
{
    if (this->prepared_2d_scenes.active().declutteringEnabled() == enabled)
        return;
    requestRedraw();
    // Editor and monitor share one retained geometry revision but need two
    // node placements. Cache both derived scenes; revisiting an unchanged
    // variant must not perform another CPU geometry preparation.
    if (this->prepared_2d_scenes.setDeclutteringEnabled(enabled, mapBgfx2dNetworkInput(this->retained_scene)))
        MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::Bgfx2dScenePrepared);
    this->globe_network.setNodeDeclutteringEnabled(enabled);
}

void MapBgfxMapView::setSelectedEntity(InfrastructureEntity entity_type, const QUuid &uuid)
{
    requestRedraw();
    if (this->selected_entity_type == entity_type && this->selected_entity_uuid == uuid)
        return;
    this->selected_entity_type = entity_type;
    this->selected_entity_uuid = uuid;
    this->highlights_dirty = true;
    this->entity_state_dirty = true;
    this->globe_network.setSelectedEntity(entity_type, uuid);
}

void MapBgfxMapView::setSimulationErrorEntities(
    const QHash<QUuid, InfrastructureEntity> &error_entities,
    const QSet<QUuid> &stale_entity_uuids)
{
    requestRedraw();
    if (this->simulation_error_entities == error_entities
        && this->simulation_stale_entity_uuids == stale_entity_uuids)
        return;
    this->simulation_error_entities = error_entities;
    this->simulation_stale_entity_uuids = stale_entity_uuids;
    this->highlights_dirty = true;
    this->entity_state_dirty = true;
    this->globe_network.setSimulationErrorEntities(error_entities, stale_entity_uuids);
}

MapRenderHit MapBgfxMapView::hitTest(const QPointF &screen_position) const
{
    MapRenderHit no_hit;
    if (!this->distribution_network_visible || this->map_model == nullptr
        || !this->prepared_2d_scenes.active().isPrepared())
        return no_hit;
    const QSizeF logical = logicalSize();
    if (!std::isfinite(screen_position.x()) || !std::isfinite(screen_position.y())
        || screen_position.x() < 0.0 || screen_position.y() < 0.0
        || screen_position.x() > logical.width() || screen_position.y() > logical.height())
        return no_hit;
    // The model's current camera, not the last presented frame: a click
    // right after a zoom step must hit what the next frame shows.
    const MapCameraViewState state = this->map_model->cameraViewState();
    if (state.mode == MapViewMode::Globe)
    {
        // The network as the globe draws it (only while it is shown).
        if (!this->globe_network_ready)
            return no_hit;
        const QSize viewport = globeViewportSize();
        MapGlobeCamera camera;
        camera.setViewportSize(viewport);
        camera.syncFromMapModel(*this->map_model);
        return this->globe_network.hitTest(screen_position, camera, viewport);
    }
    if (state.mode != MapViewMode::TwoD)
        return no_hit;
    const MapBgfx2d::Camera camera = MapBgfx2d::cameraFor(
        state.center_lon_deg, state.center_lat_deg, state.continuous_2d_zoom,
        logical.width(), logical.height());
    const MapBgfx2dSymbology::Sizes sizes = MapBgfx2dSymbology::sizes(
        this->symbology, state.center_lat_deg, state.continuous_2d_zoom);
    MapBgfx2dPicking::Options options;
    options.icon_size_px = sizes.icon_size_px;
    options.node_half_px = sizes.node_half_px;
    options.link_width_px = sizes.link_width_px;
    options.show_icons = this->symbology.show_icons;
    options.show_junctions = this->symbology.show_junctions;
    options.has_icon = [](InfrastructureEntity entity_type) { return mapHasIcon(entity_type); };
    const MapBgfx2dPicking::Hit hit = MapBgfx2dPicking::pick(
        this->prepared_2d_scenes.active(), camera, {screen_position.x(), screen_position.y()}, options);
    if (!hit.isValid())
        return no_hit;
    MapRenderHit result;
    result.render_id = hit.render_id;
    result.entity_type = hit.entity_type;
    result.uuid = this->uuid_by_entity_key.value(
        MapBgfx2dScene::entityKey(hit.entity_type, hit.render_id));
    return result;
}

void MapBgfxMapView::synchronizeHighlights()
{
    if (!this->prepared_2d_scenes.active().isPrepared())
        return;
    if (!this->highlights_dirty
        && this->highlight_preparation_id == this->prepared_2d_scenes.active().preparationId()
        && this->highlight_show_junctions == this->symbology.show_junctions)
        return;

    // A uuid only counts when it still resolves to an entity of that type.
    const std::function<bool(const QUuid &, InfrastructureEntity, quint64 *)> resolve =
        [this](const QUuid &uuid, InfrastructureEntity entity_type, quint64 *key)
    {
        if (uuid.isNull() || entity_type == InfrastructureEntity::Unknown)
            return false;
        const QHash<QUuid, quint64>::const_iterator found = this->entity_key_by_uuid.constFind(uuid);
        if (found == this->entity_key_by_uuid.cend()
            || found.value() != MapBgfx2dScene::entityKey(entity_type, quint32(found.value())))
            return false;
        *key = found.value();
        return true;
    };

    // Colours (selection; errors red, stale results grey) come from the
    // entity flags (synchronizeEntityStyle()); only the geometry is here.
    QSet<quint64> selected_keys;
    quint64 selected_key = 0;
    const bool selected_has_error =
        resolve(this->selected_entity_uuid, this->selected_entity_type, &selected_key)
        && this->simulation_error_entities.value(this->selected_entity_uuid,
                                                 InfrastructureEntity::Unknown)
            == this->selected_entity_type;
    if (selected_key != 0)
        selected_keys.insert(selected_key);

    QSet<quint64> diagnostic_keys;
    for (QHash<QUuid, InfrastructureEntity>::const_iterator error =
             this->simulation_error_entities.cbegin();
         error != this->simulation_error_entities.cend(); ++error)
    {
        quint64 key = 0;
        if (resolve(error.key(), error.value(), &key))
            diagnostic_keys.insert(key);
    }

    const bool show_junctions = this->symbology.show_junctions;
    if (!this->gpu_2d_scene.setHighlights(this->prepared_2d_scenes.active().filtered(selected_keys), selected_has_error,
                                          this->prepared_2d_scenes.active().filtered(diagnostic_keys)))
        qWarning() << "bgfx selection/error highlight upload failed";
    this->highlights_dirty = false;
    this->highlight_preparation_id = this->prepared_2d_scenes.active().preparationId();
    this->highlight_show_junctions = show_junctions;
}

void MapBgfxMapView::releaseGpuResources()
{
    this->terrain_physics.reset();
    this->globe_interaction_projector = GlobeProjector();
    this->entity_style.release();
    this->vehicle_shadow_gpu.release();
    this->ambient_occlusion_gpu.release();
    this->vehicle_lighting.release();
    this->vehicle_lighting_attempted = false;
    this->vehicle_gpu.clear();
    this->vehicle_bounds.reset();
    this->vehicle_upload_attempted = false;
    this->vehicle_ready = false;
    this->motorbike_gpu.clear();
    this->motorbike_bounds.reset();
    this->motorbike_upload_attempted = false;
    this->motorbike_ready = false;
    this->buggy.clear();
    this->desert_buggy.clear();
    this->companion_figures.clear();
    for (const std::pair<const QString, std::unique_ptr<PlayerFigure>> &one : this->figure_templates)
        one.second->clear();
    this->figure_templates.clear();
    this->player_template.clear();
    this->player_figure.clear();
    this->figure_posing.release();
    this->figure_posing_attempted = false;
    this->hud.setFigureLoading(std::nullopt);
    this->globe_network.release();
    this->globe_network_ready = false;
    this->globe_surface->release();
    this->globe_ready = false;
    this->imagery_gpu.release();
    this->gpu_2d_scene.release();
    this->hud_gpu.release();
    this->overlay_gpu.release();
    this->terrain_lines_gpu.release();
    this->overlay_label_gpu.release();
    this->label_gpu.release();
    this->panorama_gpu.release();
    this->panini_gpu.release();
    this->panorama_upload_pending = !this->panorama_image.isNull();
    // Everything staged on the GPU is gone with the device.
    this->highlights_dirty = true;
    this->labels_dirty = true;
    this->imagery_layout_key = 0;
    this->imagery_requests_dirty = true;
    this->last_physical_size = QSize();
}

#if defined(Q_OS_LINUX) && !defined(Q_OS_WASM)
void MapBgfxMapView::startMultiViewProbe()
{
    if (!this->initialized || !this->host->mapViewVisible() || this->multi_view_probe_window != nullptr
        || this->multi_view_probe_unavailable)
        return;

    if ((bgfx::getCaps()->supported & BGFX_CAPS_SWAP_CHAIN) == 0)
    {
        qWarning() << "bgfx multi-view probe: backend has no swap-chain capability";
        this->multi_view_probe_unavailable = true;
        return;
    }
    this->multi_view_probe_window = new QWindow();
    this->multi_view_probe_window->setTitle(
        QStringLiteral("AOWIS bgfx secondary target (diagnostic)"));
    this->multi_view_probe_window->setSurfaceType(QSurface::OpenGLSurface);
    this->multi_view_probe_window->resize(480, 320);
    this->multi_view_probe_window->installEventFilter(this);
    this->multi_view_probe_window->show();
    // QWindow::show() may not synchronously establish a native Wayland
    // surface. Expose events call tryAttachMultiViewProbe() once it exists.
    QTimer::singleShot(0, this, [this]() { tryAttachMultiViewProbe(); });
}

void MapBgfxMapView::tryAttachMultiViewProbe()
{
    if (!this->initialized || this->multi_view_probe_attached || this->multi_view_probe_unavailable
        || this->multi_view_probe_window == nullptr
        || !this->multi_view_probe_window->isExposed())
        return;
    QWindow *window = this->multi_view_probe_window;
    const BgfxNativeSurface surface = captureNativeSurface(window);
    if (!surface.valid())
    {
        qWarning() << "bgfx multi-view probe: no native window handle";
        return; // Expose retry may succeed after Qt creates its native surface.
    }
    const QSize target_pixels(
        std::max(1, qRound(window->width() * window->devicePixelRatio())),
        std::max(1, qRound(window->height() * window->devicePixelRatio())));
    BgfxDeviceManager &device = BgfxDeviceManager::shared();
    this->multi_view_probe_generation = device.generation();
    if (!device.registerClient(window, this->multi_view_probe_generation,
                               [this]() { detachMultiViewProbe(); }))
    {
        this->multi_view_probe_generation = 0;
        return;
    }
    const BgfxFrameCoordinator::ViewRange views = device.frames().reserve(window, 1);
    if (!views.valid())
    {
        qWarning() << "bgfx multi-view probe: could not allocate an independent view";
        this->multi_view_probe_unavailable = true;
        device.unregisterClient(window, this->multi_view_probe_generation);
        this->multi_view_probe_generation = 0;
        return;
    }
    if (!device.targets().attachWindow(window, views.first, surface, true))
    {
        device.frames().release(window);
        device.unregisterClient(window, this->multi_view_probe_generation);
        this->multi_view_probe_generation = 0;
        this->multi_view_probe_unavailable = true;
        qWarning() << "bgfx multi-view probe: native swap-chain creation failed";
        return;
    }
    this->multi_view_probe_view_id = views.first;
    this->multi_view_probe_pixels = target_pixels;
    this->multi_view_probe_attached = true;
    qInfo() << "bgfx multi-view probe: active, primary view" << this->map_view_id
            << "secondary view" << this->multi_view_probe_view_id
            << "secondary pixels" << target_pixels;
    requestRedraw();
}

void MapBgfxMapView::detachMultiViewProbe()
{
    if (!this->multi_view_probe_attached || this->multi_view_probe_window == nullptr)
        return;
    BgfxDeviceManager &device = BgfxDeviceManager::shared();
    const bool current = device.isCurrent(this->multi_view_probe_window,
                                          this->multi_view_probe_generation);
    if (current)
    {
        device.targets().release(this->multi_view_probe_window);
        device.frames().release(this->multi_view_probe_window);
        device.unregisterClient(this->multi_view_probe_window,
                                this->multi_view_probe_generation);
    }
    // A replaced device already owns none of the old GPU handles. Never
    // submit a stale view or destroy an obsolete framebuffer.
    this->multi_view_probe_attached = false;
    this->multi_view_probe_generation = 0;
    this->multi_view_probe_view_id = 0;
    this->multi_view_probe_pixels = QSize();
    this->multi_view_probe_resize_warning = false;
    // Flush bgfx destroy commands before Qt deletes the native window.
    if (current && this->initialized && this->native_window != nullptr
        && this->native_window->isExposed()
        && !device.frames().renderAndPresent({{this, {}}}))
        qWarning() << "bgfx multi-view probe: could not flush retired swap-chain";
    if (current && this->initialized)
        requestRedraw();
    qInfo() << "bgfx multi-view probe: detached; primary window remains active";
}

void MapBgfxMapView::stopMultiViewProbe()
{
    if (this->multi_view_probe_window == nullptr)
        return;
    detachMultiViewProbe();
    QWindow *window = this->multi_view_probe_window;
    this->multi_view_probe_window = nullptr;
    window->removeEventFilter(this);
    delete window;
}

void MapBgfxMapView::drawMultiViewProbe()
{
    if (this->multi_view_probe_window == nullptr || !this->multi_view_probe_attached
        || !this->multi_view_probe_window->isExposed())
        return;
    const std::uint16_t width = static_cast<std::uint16_t>(
        std::min(65535, this->multi_view_probe_pixels.width()));
    const std::uint16_t height = static_cast<std::uint16_t>(
        std::min(65535, this->multi_view_probe_pixels.height()));
    bgfx::setViewRect(this->multi_view_probe_view_id, 0, 0, width, height);
    bgfx::setViewMode(this->multi_view_probe_view_id, bgfx::ViewMode::Sequential);
    bgfx::setViewTransform(this->multi_view_probe_view_id, nullptr, nullptr);
    // Pulse between two visible colors to prove the secondary swapchain is
    // presenting fresh frames rather than showing an unchanging Qt window.
    const uint32_t color = (this->frame_count / 30) % 2 == 0
        ? 0x146778ffu : 0x178b63ffu;
    bgfx::setViewClear(this->multi_view_probe_view_id, BGFX_CLEAR_COLOR | BGFX_CLEAR_DEPTH,
                       color, 1.0f, 0);
    bgfx::touch(this->multi_view_probe_view_id);
}
#endif

#if defined(Q_OS_LINUX) && !defined(Q_OS_WASM)
void MapBgfxMapView::startThreeViewProbe()
{
    if (!this->initialized || !this->host->mapViewVisible() || this->three_view_probes[0].window != nullptr
        || (bgfx::getCaps()->supported & BGFX_CAPS_SWAP_CHAIN) == 0)
        return;
    for (int index = 0; index < int(this->three_view_probes.size()); ++index)
    {
        ThreeViewProbe &probe = this->three_view_probes[std::size_t(index)];
        probe.camera.reset(this->camera_state.center_lon_deg,
                           this->camera_state.center_lat_deg,
                           this->camera_state.continuous_2d_zoom + (index == 0 ? -0.5 : 0.5));
        probe.window = new QWindow();
        probe.window->setTitle(QStringLiteral("AOWIS independent map %1 (Step 5 test)").arg(index + 2));
        probe.window->setSurfaceType(QSurface::OpenGLSurface);
        probe.window->resize(520, 350);
        probe.window->installEventFilter(this);
        probe.window->show();
        QTimer::singleShot(0, this, [this, index]() { attachThreeViewProbe(index); });
    }
}

void MapBgfxMapView::attachThreeViewProbe(int index)
{
    ThreeViewProbe &probe = this->three_view_probes[std::size_t(index)];
    if (!this->initialized || probe.window == nullptr || probe.attached
        || probe.unavailable || !probe.window->isExposed())
        return;
    QWindow *window = probe.window;
    const BgfxNativeSurface surface = captureNativeSurface(window);
    if (!surface.valid())
        return; // Wait for the native Wayland surface to be exposed.

    const QSize pixels(std::max(1, qRound(window->width() * window->devicePixelRatio())),
                       std::max(1, qRound(window->height() * window->devicePixelRatio())));
    BgfxDeviceManager &device = BgfxDeviceManager::shared();
    probe.generation = device.generation();
    if (!device.registerClient(window, probe.generation,
                               [this, index, window]()
                               {
                                   if (this->three_view_probes[std::size_t(index)].window == window)
                                       detachThreeViewProbe(index);
                               }))
    {
        probe.generation = 0;
        return;
    }
    const BgfxFrameCoordinator::ViewRange range = device.frames().reserve(window, 1);
    if (!range.valid())
    {
        probe.unavailable = true;
        device.unregisterClient(window, probe.generation);
        probe.generation = 0;
        qWarning() << "bgfx three-view: no view ID for" << index + 2;
        return;
    }
    if (!device.targets().attachWindow(window, range.first, surface, true))
    {
        device.frames().release(window);
        device.unregisterClient(window, probe.generation);
        probe.generation = 0;
        probe.unavailable = true;
        qWarning() << "bgfx three-view: could not attach native swapchain" << index + 2;
        return;
    }
    probe.view_id = range.first;
    probe.pixels = pixels;
    probe.attached = true;
    probe.imagery_layout_key = 0;
    qInfo() << "bgfx three-view: attached independent map" << index + 2
            << "bgfx view" << probe.view_id << "pixels" << pixels;
    requestRedraw();
}

void MapBgfxMapView::detachThreeViewProbe(int index)
{
    ThreeViewProbe &probe = this->three_view_probes[std::size_t(index)];
    if (!probe.attached || probe.window == nullptr)
        return;
    BgfxDeviceManager &device = BgfxDeviceManager::shared();
    const bool current = device.isCurrent(probe.window, probe.generation);
    if (current)
    {
        device.targets().release(probe.window);
        device.frames().release(probe.window);
        device.unregisterClient(probe.window, probe.generation);
    }
    probe.attached = false;
    probe.generation = 0;
    probe.view_id = 0;
    probe.pixels = QSize();
    probe.imagery_layout_key = 0;
    probe.imagery_request_batch = 0;
    probe.dragging = false;
    // The native surface must outlive the bgfx destroy command. Do not call
    // the single-client present(), which rejects additional view leases.
    if (current && this->initialized && this->native_window != nullptr
        && this->native_window->isExposed() && device.frames().views(this).valid())
        device.frames().renderAndPresent({{this, {}}});
    qInfo() << "bgfx three-view: detached independent map" << index + 2;
}

void MapBgfxMapView::stopThreeViewProbe()
{
    for (int index = 0; index < int(this->three_view_probes.size()); ++index)
    {
        ThreeViewProbe &probe = this->three_view_probes[std::size_t(index)];
        if (probe.window == nullptr)
            continue;
        detachThreeViewProbe(index);
        QWindow *window = probe.window;
        probe.window = nullptr;
        window->removeEventFilter(this);
        delete window;
        probe = ThreeViewProbe();
    }
}

void MapBgfxMapView::drawThreeViewProbe(int index)
{
    ThreeViewProbe &probe = this->three_view_probes[std::size_t(index)];
    if (probe.window == nullptr || !probe.attached || !probe.window->isExposed())
        return;
    const QSizeF logical(std::max(1, probe.window->width()),
                         std::max(1, probe.window->height()));
    const MapBgfx2d::Camera map_camera = probe.camera.camera(logical.width(), logical.height());
    const bgfx::ViewId view_id = probe.view_id;
    bgfx::setViewRect(view_id, 0, 0,
                      std::uint16_t(std::min(65535, probe.pixels.width())),
                      std::uint16_t(std::min(65535, probe.pixels.height())));
    bgfx::setViewMode(view_id, bgfx::ViewMode::Sequential);
    bgfx::setViewTransform(view_id, nullptr, nullptr);
    bgfx::setViewClear(view_id, BGFX_CLEAR_COLOR | BGFX_CLEAR_DEPTH, 0x16324affu, 1.0f, 0);
    bgfx::touch(view_id);

    // The same imagery renderer/atlas as the primary map, but a completely
    // independent camera and viewport-specific tile-request batch.
    MapBgfx2dImagery::Camera imagery_camera;
    imagery_camera.center_x = map_camera.center.x;
    imagery_camera.center_y = map_camera.center.y;
    imagery_camera.zoom = probe.camera.zoom();
    imagery_camera.viewport_width = logical.width();
    imagery_camera.viewport_height = logical.height();
    const MapBgfx2dImagery::Availability resident = [this](const MapBgfx2dImagery::TileId &tile)
    {
        return this->imagery_gpu.hasTexture(tile);
    };
    MapBgfx2dImagery::Layout layout = MapBgfx2dImagery::buildLayout(
        imagery_camera, MapModel::MinZoom, this->map_model->imageryMaximumZoom(), resident);
    this->imagery_gpu.markUsed(layout);
    if (this->tile_repository != nullptr
        && !this->map_model->tileSourcePath(layout.imagery_zoom).isEmpty())
    {
        if (probe.imagery_layout_key != layout.layout_key)
        {
            probe.imagery_layout_key = layout.layout_key;
            probe.imagery_request_batch = this->tile_repository->beginTileRequestBatch(
                probe.window, QStringLiteral("bgfx-three-view|%1|%2")
                    .arg(index).arg(layout.layout_key));
        }
        int uploads = 0;
        for (const MapBgfx2dImagery::Request &request : layout.requests)
        {
            const QString key = this->map_model->tileCacheKey(
                request.tile.x, request.tile.y, request.tile.zoom);
            const QImage *image = this->tile_repository->tile(key);
            if (image != nullptr)
            {
                if (uploads < 3 && this->imagery_gpu.uploadTexture(request.tile, *image))
                    ++uploads;
            }
            else
            {
                this->tile_repository->requestTile(
                    this->map_model->tileEndpoint(request.tile.x, request.tile.y, request.tile.zoom),
                    key, request.tile.x, request.tile.y, request.priority,
                    probe.imagery_request_batch);
            }
        }
        if (uploads > 0)
            layout = MapBgfx2dImagery::buildLayout(
                imagery_camera, MapModel::MinZoom,
                this->map_model->imageryMaximumZoom(), resident);
    }
    this->imagery_gpu.markUsed(layout);
    this->imagery_gpu.draw(view_id, layout, logical.width(), logical.height(),
                           this->host->mapViewPalette().color(QPalette::Window),
                           double(this->background_opacity) / 100.0);

    // Existing uploaded hydraulic network and entity-colour tables are shared
    // read-only between views; only projection and symbol size differ.
    if (this->distribution_network_visible)
    {
        const double latitude = std::atan(std::sinh(
            MapBgfx2d::Pi * (1.0 - 2.0 * map_camera.center.y)))
            / MapBgfx2d::DegreesToRadians;
        const MapBgfx2dSymbology::Sizes sizes = MapBgfx2dSymbology::sizes(
            this->symbology, latitude, probe.camera.zoom());
        MapBgfx2dGpu::Style style;
        style.link_width_px = sizes.link_width_px;
        style.attachment_width_px = sizes.attachment_width_px;
        style.node_half_px = sizes.node_half_px;
        style.icon_size_px = sizes.icon_size_px;
        // Deliberately omit flow/heatmap overlays from this diagnostic. The
        // same network topology and retained GPU mesh are displayed.
        this->gpu_2d_scene.draw(view_id, map_camera, style, this->entity_style);
    }

    // A lightweight geographic reference grid keeps the diagnostic useful
    // without a map server and visibly follows each independent camera.
    // It is only drawn in the opt-in secondary windows, never the real map.
    MapBgfxHudCanvas grid;
    grid.setWhiteTexel(this->hud_text_cache.whiteU(), this->hud_text_cache.whiteV());
    const double world_step = std::clamp(
        std::exp2(std::ceil(std::log2(90.0 / map_camera.world_pixels))),
        1.0 / 262144.0, 0.25);
    for (int index = -1; index < int(logical.width() / 40.0) + 3; ++index)
    {
        const double first = std::floor((map_camera.center.x
            - 0.5 * logical.width() / map_camera.world_pixels) / world_step) * world_step;
        const double screen_x = 0.5 * logical.width()
            + (first + index * world_step - map_camera.center.x) * map_camera.world_pixels;
        if (screen_x >= 0.0 && screen_x <= logical.width())
            grid.line(screen_x, 0.0, screen_x, logical.height(), 1.0, 0x6698baca);
    }
    for (int index = -1; index < int(logical.height() / 40.0) + 3; ++index)
    {
        const double first = std::floor((map_camera.center.y
            - 0.5 * logical.height() / map_camera.world_pixels) / world_step) * world_step;
        const double screen_y = 0.5 * logical.height()
            + (first + index * world_step - map_camera.center.y) * map_camera.world_pixels;
        if (screen_y >= 0.0 && screen_y <= logical.height())
            grid.line(0.0, screen_y, logical.width(), screen_y, 1.0, 0x6698baca);
    }
    // View-centre marker, always visible even if no tiles have loaded yet.
    const double cx = logical.width() * 0.5;
    const double cy = logical.height() * 0.5;
    grid.line(cx - 8.0, cy, cx + 8.0, cy, 1.5, 0xffd5e6ef);
    grid.line(cx, cy - 8.0, cx, cy + 8.0, 1.5, 0xffd5e6ef);
    this->hud_gpu.draw(view_id, grid, logical);
}
#endif

void MapBgfxMapView::shutdownBackend()
{
    if (!this->initialized)
        return;
    // A second GUI client (such as Projects) may still hold shaders and a
    // swapchain on this device. Retire it before releasing the primary GPU
    // resources. The manager refuses shutdown if any lease remains.
    if (!BgfxDeviceManager::shared().retireClients(this))
    {
        qWarning() << "bgfx map: cannot shut down while a secondary GPU client is active";
        return;
    }
    finishGlobeBenchmark(QStringLiteral("device shutdown"));
    stopFrameLoop();
#if defined(Q_OS_LINUX) && !defined(Q_OS_WASM)
    // Keep Qt's native secondary window alive until bgfx has finished
    // destroying its swapchain. Qt/Wayland may otherwise destroy wl_surface
    // while the GPU still has an outstanding reference to it.
    detachMultiViewProbe();
    stopThreeViewProbe();
#endif
    this->globe_overlay_height_cache.clear();
    BgfxDeviceManager::shared().targets().release(this);
    releaseGpuResources();
    BgfxDeviceManager::shared().shutdown(this);
#if defined(Q_OS_LINUX) && !defined(Q_OS_WASM)
    stopMultiViewProbe();
    this->multi_view_probe_unavailable = false;
#endif
    MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::BgfxDeviceStopped);
    this->initialized = false;
    this->reinitialize_on_surface = true;
}

void MapBgfxMapView::scheduleBackendRestart()
{
    // Queued: the platform window must be fully set up, and the widget may
    // become visible only after the surface was created (or the other way
    // round); show, SurfaceCreated and Expose all end here and the first one
    // that finds a mapped, exposed window starts the backend. Starting on an
    // unexposed Wayland surface would block the first vsync swap.
    QTimer::singleShot(0, this, [this]()
    {
        if (!this->reinitialize_on_surface || this->initialized || this->failed || !this->host->mapViewVisible())
            return;
#ifndef Q_OS_WASM
        if (this->native_window == nullptr || this->native_window->handle() == nullptr
            || !this->native_window->isExposed())
        {
            return;
        }
#endif
        this->reinitialize_on_surface = false;
        if (initializeBackend())
        {
            startFrameLoop();
            return;
        }
        if (this->device_busy)
        {
            // Another visible map still renders; try again shortly.
            this->reinitialize_on_surface = true;
            QTimer::singleShot(250, this, [this]() { scheduleBackendRestart(); });
            return;
        }
        fail(QStringLiteral("bgfx could not restart on the recreated map window"));
    });
}

void MapBgfxMapView::suspendForNativeWindowChange()
{
    // bgfx::shutdown() destroys the swapchain and the VkSurface / EGL window
    // while the native surface still exists. Without this, Qt Wayland
    // destroys the wl_surface under a live Vulkan swapchain on reparent and
    // Mesa's explicit-sync object then hits a dead surface: fatal Wayland
    // protocol error ("Surface got destroyed already").
    shutdownBackend();
}

void MapBgfxMapView::resumeAfterNativeWindowChange()
{
    requestRedraw();
    // Restarts when the window is exposed again (see the Expose handling in
    // eventFilter()); no-op when the backend was not running.
    scheduleBackendRestart();
}

void MapBgfxMapView::setHudActionHandler(std::function<void(const MapBgfxHud::Command &)> handler)
{
    this->hud_action_handler = std::move(handler);
}

void MapBgfxMapView::setHudLegend(const MapBgfxHud::Legend &legend)
{
    requestRedraw();
    this->hud.setLegend(legend);
}

void MapBgfxMapView::closeHudPopup()
{
    requestRedraw();
    this->hud.closePopup();
}

void MapBgfxMapView::setHudWalkingAvailable(bool available)
{
    this->hud.setWalkingAvailable(available);
    requestRedraw();
}

void MapBgfxMapView::setHudViewSwitchVisible(bool visible)
{
    requestRedraw();
    this->hud.setViewSwitchVisible(visible);
}

void MapBgfxMapView::requestRedraw()
{
    this->redraw_requested = true;
    if (this->render_target == RenderTarget::HostContext)
        emit hostFrameRequested();
}

void MapBgfxMapView::setOverlayBuilder(OverlayBuilder builder)
{
    requestRedraw();
    // Text of the former builder must not outlive it.
    this->overlay_glyph_canvas.clear();
    this->overlay_builder = std::move(builder);
}

void MapBgfxMapView::setGlobeOverlayBuilder(GlobeOverlayBuilder builder)
{
    requestRedraw();
    this->globe_interaction_projector = GlobeProjector();
    this->overlay_glyph_canvas.clear();
    this->globe_overlay_builder = std::move(builder);
}

void MapBgfxMapView::setGlobeRasterOverlay(MapBgfxGlobeSurface::RasterTileProvider provider,
                                            quint64 revision, double opacity)
{
    this->globe_surface->setRasterHeatmapProvider(std::move(provider), revision);
    this->globe_raster_opacity = std::clamp(opacity, 0.0, 1.0);
    requestRedraw();
}

MapBgfxOverlayGlyphs MapBgfxMapView::beginOverlayGlyphs()
{
    if (!this->overlay_glyph_atlas)
        this->overlay_glyph_atlas = std::make_unique<MapBgfxGlyphAtlas>(1024);
    MapBgfxOverlayGlyphs glyphs;
    glyphs.canvas = &this->overlay_glyph_canvas;
    glyphs.atlas = this->overlay_glyph_atlas.get();
    glyphs.beginFrame();
    return glyphs;
}

void MapBgfxMapView::drawOverlayGlyphs(const MapBgfxOverlayGlyphs &glyphs,
                                       const QSizeF &logical, const QPointF &offset)
{
    this->overlay_glyphs_deferred = glyphs.deferred;
    if (!this->overlay_label_gpu.ready() || this->overlay_glyph_canvas.vertices().isEmpty())
        return;
    this->overlay_label_gpu.uploadAtlas(this->overlay_glyph_atlas.get());
    this->overlay_label_gpu.draw(this->scene_view_id, this->overlay_glyph_canvas, logical,
                                 MapBgfxOverlayGlyphs::HaloColor, MapBgfxOverlayGlyphs::HaloPx,
                                 viewDevicePixelRatio(), offset);
}

void MapBgfxMapView::setLabelSettings(const MapLabelSettings &settings)
{
    requestRedraw();
    if (this->label_settings == settings)
        return;
    this->label_settings = settings;
    this->labels_dirty = true;
}

void MapBgfxMapView::setLabelValueFormats(const MapBgfxLabelValueFormat &node_format,
                                          const MapBgfxLabelValueFormat &link_format)
{
    requestRedraw();
    if (this->label_node_format == node_format && this->label_link_format == link_format)
        return;
    this->label_node_format = node_format;
    this->label_link_format = link_format;
    this->labels_dirty = true;
}

void MapBgfxMapView::setLabelSymbolRects(MapBgfxLabels::SymbolRect node_symbol,
                                         MapBgfxLabels::SymbolRect link_symbol)
{
    requestRedraw();
    this->label_node_symbol = std::move(node_symbol);
    this->label_link_symbol = std::move(link_symbol);
    this->labels_dirty = true;
}

void MapBgfxMapView::setHiddenEntityUuids(const QSet<QUuid> &uuids)
{
    requestRedraw();
    if (this->hidden_entity_uuids == uuids)
        return;
    this->hidden_entity_uuids = uuids;
    // Only an entity flag changes (the shaders drop hidden entities).
    this->entity_state_dirty = true;
    this->globe_network.setHiddenEntityUuids(uuids);
    syncGlobeHeatmap();
    // Moved entities lose their labels during the move.
    this->labels_dirty = true;
}

void MapBgfxMapView::setNetworkScreenTranslation(const QPointF &translation)
{
    requestRedraw();
    this->network_screen_translation = translation;
}

bool MapBgfxMapView::handleHudWheelEvent(QWheelEvent *event)
{
    requestRedraw();
    if (!this->host->mapViewHudEnabled() || event == nullptr || !this->initialized)
        return false;
    const std::optional<MapGlobeEyePose> &pose = this->map_model->globeEyePose();
    if (this->hud.walkingMenuOpen() || (pose && pose->transition_distance_m > 0.0))
        return true;
    // The pointer is captured and not seen: the wheel is the camera's distance,
    // whatever would be below it.
    if (pose && pose->ground_walk)
        return false;
    const QPointF position = event->position();
    if (this->hud.wheelZoomsAtCrosshair(position.x(), position.y()) && this->navigation_wheel)
    {
        // Over the joystick / zoom buttons: the map zooms about the
        // crosshair, as if the pointer were there.
        const QSizeF logical = logicalSize();
        const QPointF centre(0.5 * logical.width(), 0.5 * logical.height());
        QWheelEvent anchored(centre, event->globalPosition() - position + centre, event->pixelDelta(),
                             event->angleDelta(), event->buttons(), event->modifiers(), event->phase(),
                             event->inverted(), event->source());
        this->navigation_wheel(&anchored);
        return true;
    }
    const bool consumed = this->hud.mouseWheel(position.x(), position.y(), double(event->angleDelta().y()));
    // The wheel over the compass turns the globe.
    dispatchHudCommands();
    return consumed;
}

void MapBgfxMapView::dispatchHudCommands()
{
    const QVector<MapBgfxHud::Command> commands = this->hud.takeCommands();
    if (commands.isEmpty() || !this->hud_action_handler)
        return;
    // Deferred as the button actions (handleHudMouseEvent), in order and in
    // one go: a drag's Begin / Move / End reach the handler as they came.
    const std::function<void(const MapBgfxHud::Command &)> handler = this->hud_action_handler;
    QTimer::singleShot(0, this, [handler, commands]()
    {
        for (const MapBgfxHud::Command &command : commands)
            handler(command);
    });
}

MapBgfxMapView::WalkingKey MapBgfxMapView::walkingKey(const QKeyEvent &event) const
{
    if (this->walking_key_resolver)
        return this->walking_key_resolver(event);
    switch (event.key())
    {
        case Qt::Key_C: return WalkingKey::Camera;
        case Qt::Key_M: return WalkingKey::Map;
        default: return WalkingKey::None;
    }
}

bool MapBgfxMapView::handleHudKeyPress(QKeyEvent *event)
{
    requestRedraw();
    const std::optional<MapGlobeEyePose> &eye_pose = this->map_model->globeEyePose();
    if (eye_pose && eye_pose->transition_distance_m > 0.0)
        return false;
    if (eye_pose && eye_pose->ground_walk)
    {
        if (this->hud.walkingMenuOpen())
            return false;
        switch (event ? walkingKey(*event) : WalkingKey::None)
        {
            case WalkingKey::Map:
                if (!event->isAutoRepeat())
                    this->minimap_expanded = !this->minimap_expanded;
                return true;
            case WalkingKey::Camera:
                if (!event->isAutoRepeat() && this->terrain_physics.boardingVehicleId() == 0)
                    this->vehicle_camera_toggle_pending = !this->vehicle_camera_toggle_pending;
                return true;
            case WalkingKey::None:
                break;
        }
        return false;
    }
    if (handleGlobeBenchmarkKey(event))
        return true;
    if (!this->host->mapViewHudEnabled() || event == nullptr || !this->initialized || event->key() != Qt::Key_Escape)
        return false;
    return this->hud.closePopup();
}

void MapBgfxMapView::setHudGpsPosition(bool valid, double longitude_deg, double latitude_deg)
{
    requestRedraw();
    this->hud.setGps(valid, longitude_deg, latitude_deg);
}

void MapBgfxMapView::setHudDownloadActivity(int tiles_active, int tiles_queued,
                                            int terrain_active, int terrain_queued)
{
    // The monitor polls these every 400 ms: unchanged numbers present no
    // frame (while busy, the busy bars animate the HUD anyway).
    const int activity[4] = {tiles_active, tiles_queued, terrain_active, terrain_queued};
    if (!std::equal(std::begin(activity), std::end(activity), std::begin(this->hud_download_activity)))
        requestRedraw();
    std::copy(std::begin(activity), std::end(activity), std::begin(this->hud_download_activity));
    this->hud.setDownloadActivity(tiles_active, tiles_queued, terrain_active, terrain_queued);
}

void MapBgfxMapView::setHudFullscreen(bool active)
{
    requestRedraw();
    this->hud.setFullscreen(active);
}

void MapBgfxMapView::setHudJoystick(const QPointF &deflection, bool active)
{
    requestRedraw();
    this->hud.setJoystick(deflection, active);
}

void MapBgfxMapView::setHudNavigationGesture(MapBgfxHud::NavigationGesture gesture)
{
    requestRedraw();
    this->hud.setNavigationGesture(gesture);
}

void MapBgfxMapView::showHudGlobeHelpFor(double seconds)
{
    requestRedraw();
    this->hud.showGlobeHelpFor(seconds);
}

void MapBgfxMapView::setHudKeyboardPan(const QPointF &direction)
{
    requestRedraw();
    this->hud.setKeyboardPan(direction);
}

MapBgfxMapView::HudPointer MapBgfxMapView::handleHudMouseEvent(QMouseEvent *event)
{
    HudPointer result;
    if (!this->host->mapViewHudEnabled() || event == nullptr || !this->initialized)
        return result;
    const std::optional<MapGlobeEyePose> &pose = this->map_model->globeEyePose();
    if (pose && pose->transition_distance_m > 0.0)
        return result; // the navigation controller captures transition input
    const QPointF position = event->position();
    result.over_panel = this->hud.blocksInput(position.x(), position.y());
    switch (event->type())
    {
        case QEvent::MouseButtonPress:
        case QEvent::MouseButtonDblClick:
            requestRedraw();
            if (event->button() == Qt::LeftButton)
                result.consumed = this->hud.mousePress(position.x(), position.y());
            else if (event->button() == Qt::RightButton)
                result.consumed = this->hud.mousePressRight(position.x(), position.y());
            else
                result.consumed = result.over_panel;
            // A press on a globe slider or the compass starts its drag.
            dispatchHudCommands();
            break;
        case QEvent::MouseButtonRelease:
            requestRedraw();
            if (event->button() == Qt::LeftButton)
            {
                MapBgfxHud::Command command;
                const MapBgfxHud::Action action = this->hud.mouseRelease(
                    position.x(), position.y(), &result.consumed, &command);
                if (action != MapBgfxHud::Action::None && this->hud_action_handler)
                {
                    // Deferred: an action may reparent this widget (fullscreen),
                    // which must not happen inside the native window's event.
                    const std::function<void(const MapBgfxHud::Command &)> handler =
                        this->hud_action_handler;
                    QTimer::singleShot(0, this, [handler, command]() { handler(command); });
                }
                // The end of a slider / compass drag (after the button
                // action, which a drag never has).
                dispatchHudCommands();
            }
            else
            {
                result.consumed = result.over_panel;
            }
            break;
        case QEvent::MouseMove:
        {
            result.consumed = this->hud.mouseMove(position.x(), position.y(), nullptr);
            // Slider and compass drags.
            dispatchHudCommands();
            switch (this->hud.cursor())
            {
                case MapBgfxHud::Cursor::PointingHand:
                    result.cursor = Qt::PointingHandCursor;
                    break;
                case MapBgfxHud::Cursor::Cross:
                    result.cursor = Qt::CrossCursor;
                    break;
                case MapBgfxHud::Cursor::Arrow:
                    result.cursor = Qt::ArrowCursor;
                    break;
            }
            // Hover feedback (button highlight, ramp swatch, tooltip) only
            // where the HUD is under the pointer, and once more when it
            // leaves it: plain moves over the map present nothing.
            const bool hud_involved = result.consumed || result.over_panel
                || result.cursor != Qt::ArrowCursor;
            if (hud_involved || this->hud_pointer_involved)
                requestRedraw();
            this->hud_pointer_involved = hud_involved;
            break;
        }
        default:
            break;
    }
    return result;
}

void MapBgfxMapView::setMapCursor(Qt::CursorShape shape)
{
#ifndef Q_OS_WASM
    // The embedded native window has its own cursor; MapWidget's cursor is
    // never shown over it. Without one (host context) the host sets it.
    if (this->native_window == nullptr)
    {
        this->host->mapViewSetCursor(shape);
        return;
    }
    if (shape != Qt::ArrowCursor)
        this->native_window->setCursor(shape);
    else
        this->native_window->unsetCursor();
#else
    this->host->mapViewSetCursor(shape);
#endif
}

void MapBgfxMapView::renderOverlay(const QSizeF &logical, const MapBgfx2d::Camera &camera)
{
    if (!this->overlay_builder || !this->overlay_gpu.ready())
        return;
    const qreal ratio = viewDevicePixelRatio();
    const QScreen *overlay_screen = viewScreen();
    this->overlay_text_cache.setDevicePixelRatio(ratio);
    if (overlay_screen != nullptr)
        this->overlay_text_cache.setLogicalDpi(overlay_screen->logicalDotsPerInch());
    MapBgfxOverlayGlyphs glyphs = beginOverlayGlyphs();
    const QPointF offset = this->overlay_builder(&this->overlay_canvas, &this->overlay_text_cache,
                                                 &glyphs, camera, logical);
    this->overlay_gpu.uploadAtlas(&this->overlay_text_cache);
    this->overlay_gpu.draw(this->map_view_id, this->overlay_canvas, logical, offset, [&]
    {
        const MapBgfxHudCanvas::TerrainLines &lines = this->overlay_canvas.terrainLines();
        this->terrain_lines_gpu.drawFlat(terrainLineScreen(logical), lines.lines, lines.style, camera);
    });
    drawOverlayGlyphs(glyphs, logical, offset);
}

void MapBgfxMapView::setPanorama(const QImage &equirectangular)
{
    this->panorama_image = equirectangular.isNull()
        ? QImage() : equirectangular.convertToFormat(QImage::Format_RGBA8888);
    this->panorama_upload_pending = !this->panorama_image.isNull();
    if (this->panorama_image.isNull())
        this->panorama_gpu.releaseImage();
    requestRedraw();
}

bool MapBgfxMapView::panoramaShown() const
{
    return !this->panorama_image.isNull() && this->map_model != nullptr
        && this->map_model->globeEyePose().has_value();
}

void MapBgfxMapView::renderPanorama(const QSizeF &logical)
{
    if (!this->panorama_gpu.ready() && !this->panorama_gpu.initialize(&MapBgfxBackend::loadProgram))
        return;
    if (this->panorama_upload_pending)
    {
        this->panorama_upload_pending = false;
        QImage image = this->panorama_image;
        const bgfx::Caps *caps = bgfx::getCaps();
        const int limit = caps != nullptr ? int(caps->limits.maxTextureSize) : 4096;
        if (image.width() > limit || image.height() > limit)
            image = image.scaled(std::min(image.width(), limit), std::min(image.height(), limit),
                                 Qt::KeepAspectRatio, Qt::SmoothTransformation)
                        .convertToFormat(QImage::Format_RGBA8888);
        // Tightly packed rows, top row first.
        std::vector<std::uint8_t> pixels(std::size_t(image.width()) * std::size_t(image.height()) * 4u);
        for (int row = 0; row < image.height(); ++row)
            std::copy_n(image.constScanLine(row), std::size_t(image.width()) * 4u,
                        pixels.data() + std::size_t(row) * std::size_t(image.width()) * 4u);
        if (!this->panorama_gpu.setImage(image.width(), image.height(), pixels.data()))
            qWarning() << "bgfx panorama: texture upload failed" << image.size();
    }
    const std::optional<MapGlobeEyePose> &pose = this->map_model->globeEyePose();
    if (!pose)
        return;
    // The globe's own camera for this frame: same orientation, field of view
    // (with the magnification) and viewport as renderGlobe() would use.
    const QSize viewport(std::max(1, qRound(logical.width())), std::max(1, qRound(logical.height())));
    this->globe_camera.setViewportSize(viewport);
    this->globe_camera.syncFromMapModel(*this->map_model);
    this->globe_camera.updateRenderOrigin();
    MapGlobeCameraBasis basis;
    this->globe_camera.viewProjectionMatrix(&basis);
    double longitude_deg = 0.0;
    double latitude_deg = 0.0;
    double height_m = 0.0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(pose->eye, &longitude_deg, &latitude_deg, &height_m))
        return;
    // View rays as the sky's (MapBgfxGlobeSurface::drawSky()).
    const QVector3D forward = QVector3D::crossProduct(basis.up, basis.right).normalized();
    const double tan_half_height = std::tan(qDegreesToRadians(this->map_model->globeFieldOfViewDeg() * 0.5));
    const double aspect = double(viewport.width()) / double(viewport.height());
    const QVector3D right = basis.right.normalized() * float(tan_half_height * aspect);
    const QVector3D up = basis.up.normalized() * float(tan_half_height);
    // Local east, north and up (geodetic) at the eye, in ECEF.
    const double lon = qDegreesToRadians(longitude_deg);
    const double lat = qDegreesToRadians(latitude_deg);
    MapPanoramaView view;
    view.forward = {forward.x(), forward.y(), forward.z()};
    view.right = {right.x(), right.y(), right.z()};
    view.up = {up.x(), up.y(), up.z()};
    view.east = {-std::sin(lon), std::cos(lon), 0.0};
    view.north = {-std::sin(lat) * std::cos(lon), -std::sin(lat) * std::sin(lon), std::cos(lat)};
    view.zenith = {std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat)};
    MapPanoramaGrid::build(view, MapPanoramaGrid::DefaultColumns, MapPanoramaGrid::DefaultRows,
                           &this->panorama_vertices);
    this->panorama_gpu.draw(this->map_view_id, this->panorama_vertices);
}

void MapBgfxMapView::setEyeHeightM(double metres)
{
    this->eye_height_m = std::clamp(metres, MapGlobeWalking::LowestEyesM, MapGlobeWalking::HighestEyesM);
    requestRedraw();
}

double MapBgfxMapView::eyeHeightAtM(double slider)
{
    const double metres = std::lerp(MapGlobeWalking::LowestEyesM, MapGlobeWalking::HighestEyesM, std::clamp(slider, 0.0, 1.0));
    return std::round(100.0 * metres) / 100.0;
}

void MapBgfxMapView::setHudLengthFormatter(std::function<QString(double)> format)
{
    this->length_formatter = std::move(format);
    requestRedraw();
}

void MapBgfxMapView::setPaniniProjection(bool enabled)
{
    this->panini_wanted = enabled;
    this->hud.setPaniniProjection(enabled);
    requestRedraw();
}

void MapBgfxMapView::setSmoothWalkingTerrain(bool enabled)
{
    this->globe_surface->setSmoothWalkingTerrain(enabled);
    this->hud.setSmoothTerrain(enabled);
    requestRedraw();
}

void MapBgfxMapView::setFrameRateShown(bool shown)
{
    this->frame_rate_shown = shown;
    this->frame_rate_meter.reset();
    this->hud.setFrameRateShown(shown);
    requestRedraw();
}

bool MapBgfxMapView::smoothWalkingTerrain() const
{
    return this->globe_surface->preparation().smoothWalkingTerrain();
}

std::optional<MapPaniniProjection> MapBgfxMapView::beginPanini(const QSizeF &logical, const QSize &pixels)
{
    this->map_model->setGlobeViewWidening(1.0);
    this->scene_view_id = this->map_view_id;
    this->scene_pixels = pixels;
    this->scene_widening = 1.0;
    if (this->panini_share <= 0.0 || logical.isEmpty())
    {
        this->panini_gpu.releaseTarget();
        return std::nullopt;
    }
    const int samples = this->antialiasing_samples_source ? this->antialiasing_samples_source() : BgfxAntialiasingDefaultSamples;
    if (!this->panini_gpu.begin(this->panini_view_id, pixels.width(), pixels.height(), samples,
                                MapBgfxGlobeSurface::SpaceColorRgba, &MapBgfxBackend::loadProgram))
        return std::nullopt;
    const double share = this->panini_share, strength = share * share * (3.0 - 2.0 * share);
    const MapPaniniProjection projection = MapPaniniProjection::make(
        std::tan(qDegreesToRadians(0.5 * this->map_model->globeFieldOfViewDeg())), logical.width() / logical.height(), strength);
    const double ordinary = std::tan(qDegreesToRadians(0.5 * this->map_model->globeFieldOfViewDeg()));
    this->map_model->setGlobeViewWidening(projection.source_y / ordinary);
    this->scene_widening = projection.magnification();
    this->scene_view_id = this->panini_view_id;
    this->scene_pixels = QSize(this->panini_gpu.width(), this->panini_gpu.height());
    return projection;
}

void MapBgfxMapView::renderGlobe(const QSizeF &logical, bool camera_moving)
{
    // The camera is the model's, sampled for this frame like the 2D one; its
    // viewport is logical pixels (as the QRhi globe's), its sticky origin is
    // advanced once per frame.
    const QSize screen(std::max(1, qRound(logical.width())), std::max(1, qRound(logical.height())));
    // A wider picture with more of the same pixels: what is in the middle stays as large.
    const QSize viewport(std::max(1, qRound(screen.width() * this->scene_widening)),
                         std::max(1, qRound(screen.height() * this->scene_widening)));
    this->globe_camera.setViewportSize(viewport);
    // Rays between frames use the viewport drawn last.
    this->terrain_navigation.setViewportSize(screen);
    this->globe_camera.syncFromMapModel(*this->map_model);
    // Hair and chest are closer to the eyes than anything else.
    this->globe_camera.setNearestM(this->own_view != OwnView::None ? 0.05 : MapGlobeCamera::NearestM);
    this->globe_camera.updateRenderOrigin();
    MapBgfxGlobeSurface::FrameInputs inputs;
    inputs.logical_viewport = viewport;
    inputs.physical_viewport = QSize(qRound(physicalSize().width() * this->scene_widening),
                                     qRound(physicalSize().height() * this->scene_widening));
    inputs.background = this->host->mapViewPalette().color(QPalette::Window);
    inputs.background_opacity = double(this->background_opacity) / 100.0;
    inputs.upload_budget = imageryUploadBudget(true, camera_moving);
    inputs.heatmap_opacity = this->distribution_network_visible
        && this->symbology.visual_heatmap != VisualHeatmap::None
        ? double(this->symbology.heatmap_opacity) / 100.0 : 0.0;
    inputs.raster_heatmap_opacity = this->distribution_network_visible ? 0.0 : this->globe_raster_opacity;
    std::vector<MapBgfxGlobeVehicleDrawPose> vehicle_poses;
    MapBgfxGlobeGpu::Input vehicle_resources;
    bool entranceAnimating = false;
    if (this->globe_network_ready && std::any_of(this->vehicles.cbegin(),this->vehicles.cend(),
        [](const MapGlobeVehiclePlacement &p) {return p.kind==MapGlobeVehicleKind::Sherp;}))
    {
        if (!this->vehicle_upload_attempted)
        {
            this->vehicle_upload_attempted = true;
            MapGlobeVehicleAsset asset;
            QString error;
            if (!mapGlobeLoadVehicleAsset(QStringLiteral(":/vehicles/sherp.glb"), asset, error))
                qWarning() << "SHERP vehicle asset loading failed:" << error;
            else
            {
                this->vehicle_ready = this->vehicle_gpu.upload(asset);
                if (!this->vehicle_ready)
                    qWarning() << "SHERP vehicle GPU upload failed";
                else
                {
                    if (!this->vehicle_gpu.wheelRig())
                        qWarning() << "SHERP has no valid four-wheel rig; using rigid visual and approximate wheels";
                    if (!this->vehicle_gpu.entranceRig())
                        qWarning() << "SHERP has no valid front entrance rig; keeping doors static";
                    this->vehicle_bounds = mapGlobeVehicleBounds(asset);
                    if (!this->vehicle_bounds || !mapGlobeVehicleHalfExtent(*this->vehicle_bounds))
                    {
                        this->vehicle_bounds.reset();
                        qWarning() << "SHERP vehicle has no valid collision bounds";
                    }
                }
            }
        }
        if (this->vehicle_ready)
        {
            vehicle_resources = this->globe_network.vehicleDrawResources();
            vehicle_poses.reserve(std::size_t(this->vehicles.size()));
            const double now = double(this->hud_clock.elapsed()) / 1000.0;
            const bool walking = this->map_model->globeEyePose() && this->map_model->globeEyePose()->ground_walk;
            const std::optional<MapGlobeBoarding::Sample> boarding = this->terrain_physics.boardingSample();
            for (MapGlobeVehiclePlacement &vehicle : this->vehicles)
            {
                if (vehicle.kind!=MapGlobeVehicleKind::Sherp) continue;
                if (!walking)
                    vehicle.resetEntrances();
                else
                {
                    const bool active = boarding && vehicle.id == this->terrain_physics.boardingVehicleId();
                    for (bool rear : {false,true})
                    {
                        MapGlobeEntranceMotion &motion = vehicle.entranceMotion(rear);
                        if (active && boarding->rear == rear)
                        {
                            motion.synchronizeBoarding(boarding->door_seconds,now);
                            entranceAnimating = true;
                        }
                        else
                        {
                            if (motion.targetOpen() && (active || this->terrain_physics.drivingVehicle()
                                || !vehicle.physical_state || !mapGlobeVehicleAccessStopped(*vehicle.physical_state)))
                                motion.setOpen(false,now);
                            motion.advanceTo(now);
                            entranceAnimating = entranceAnimating || motion.moving();
                        }
                    }
                }
                GeoWgs84Ellipsoid::EcefPositionD origin;
                QMatrix4x4 basis;
                if (vehicle.physical_state && this->vehicle_bounds)
                {
                    const aowis::physics::BodyState &state = *vehicle.physical_state;
                    const aowis::physics::Vector model_origin = mapGlobeVehicleModelOrigin(state, *this->vehicle_bounds);
                    origin = {model_origin.x, model_origin.y, model_origin.z};
                    QVector4D (*const axis)(aowis::physics::Vector) = [](aowis::physics::Vector v) {
                        return QVector4D(float(v.x), float(v.y), float(v.z), 0.0f);
                    };
                    basis.setColumn(0, axis(state.axisX)); // right
                    basis.setColumn(1, axis({-state.axisZ.x, -state.axisZ.y, -state.axisZ.z})); // forward
                    basis.setColumn(2, axis(state.axisY)); // up, including roll and pitch
                }
                else
                {
                    origin = GeoWgs84Ellipsoid::geodeticToEcefD(
                        vehicle.longitude, vehicle.latitude, vehicle.height);
                    const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(
                        vehicle.longitude, vehicle.latitude, vehicle.height);
                    basis.setColumn(0, QVector4D(frame.east, 0.0f));
                    basis.setColumn(1, QVector4D(frame.north, 0.0f));
                    basis.setColumn(2, QVector4D(frame.up, 0.0f));
                    basis.rotate(-float(vehicle.heading), 0.0f, 0.0f, 1.0f);
                }
                origin = onDrawnTerrain(origin);
                double longitude = vehicle.longitude;
                double latitude = vehicle.latitude;
                GeoWgs84Ellipsoid::ecefToGeodetic(origin, &longitude, &latitude);
                const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(longitude, latitude, 0.0);
                const QVector3D enu = mapBgfxHillshadeLightEnu();
                const QVector3D lightEcef = frame.east * enu.x() + frame.north * enu.y() + frame.up * enu.z();
                vehicle_poses.push_back({origin,basis,lightEcef,frame.up,
                    vehicle.wheel_states ? &*vehicle.wheel_states : nullptr,vehicle.entrancePose(),
                    &this->vehicle_gpu,this->vehicle_bounds ? &*this->vehicle_bounds : nullptr});
                appendSeatedFigures(vehicle, vehicle_poses);
            }
        }
    }
    if (this->globe_network_ready && std::any_of(this->vehicles.cbegin(),this->vehicles.cend(),
        [](const MapGlobeVehiclePlacement &p) {return p.kind==MapGlobeVehicleKind::Motorbike;}))
    {
        if (!this->motorbike_upload_attempted)
        {
            this->motorbike_upload_attempted = true;
            MapGlobeVehicleAsset asset;
            QString error;
            if (!mapGlobeLoadVehicleAsset(QStringLiteral(":/vehicles/motorbike.glb"), asset, error))
                qWarning() << "Motorbike asset loading failed:" << error;
            else
            {
                this->motorbike_bounds = mapGlobeVehicleBounds(asset);
                this->motorbike_ready = this->motorbike_bounds
                    && mapGlobeVehicleHalfExtent(*this->motorbike_bounds)
                    && this->motorbike_gpu.upload(asset, false, true)
                    && this->motorbike_gpu.wheelRig().has_value();
                if (!this->motorbike_ready)
                    qWarning() << "Motorbike bounds, two-wheel rig or GPU upload failed";
            }
        }
        if (this->motorbike_ready)
        {
            vehicle_resources = this->globe_network.vehicleDrawResources();
            for (const MapGlobeVehiclePlacement &bike : this->vehicles)
            {
                if (bike.kind!=MapGlobeVehicleKind::Motorbike) continue;
                GeoWgs84Ellipsoid::EcefPositionD origin;
                QMatrix4x4 basis;
                if (bike.physical_state)
                {
                    const aowis::physics::BodyState &state = *bike.physical_state;
                    const aowis::physics::Vector model_origin = mapGlobeVehicleModelOrigin(state,*this->motorbike_bounds);
                    origin = {model_origin.x,model_origin.y,model_origin.z};
                    basis.setColumn(0,QVector4D(state.axisX.x,state.axisX.y,state.axisX.z,0));
                    basis.setColumn(1,QVector4D(-state.axisZ.x,-state.axisZ.y,-state.axisZ.z,0));
                    basis.setColumn(2,QVector4D(state.axisY.x,state.axisY.y,state.axisY.z,0));
                }
                else
                {
                    origin = GeoWgs84Ellipsoid::geodeticToEcefD(bike.longitude,bike.latitude,bike.height);
                    const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(bike.longitude,bike.latitude,bike.height);
                    basis.setColumn(0,QVector4D(frame.east,0));
                    basis.setColumn(1,QVector4D(frame.north,0));
                    basis.setColumn(2,QVector4D(frame.up,0));
                    basis.rotate(-float(bike.heading),0,0,1);
                }
                origin = onDrawnTerrain(origin);
                double lon=bike.longitude,lat=bike.latitude;
                GeoWgs84Ellipsoid::ecefToGeodetic(origin,&lon,&lat);
                const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(lon,lat,0);
                const QVector3D enu = mapBgfxHillshadeLightEnu();
                const QVector3D lightEcef = frame.east * enu.x() + frame.north * enu.y() + frame.up * enu.z();
                vehicle_poses.push_back({origin,basis,lightEcef,frame.up,
                    bike.wheel_states ? &*bike.wheel_states : nullptr,{},
                    &this->motorbike_gpu,&*this->motorbike_bounds});
                appendSeatedFigures(bike, vehicle_poses);
            }
        }
    }
    for (BuggyModel *const model : {&this->buggy, &this->desert_buggy})
    {
        if (this->globe_network_ready && std::any_of(this->vehicles.cbegin(),this->vehicles.cend(),
            [model](const MapGlobeVehiclePlacement &p) {return p.kind==model->kind;}))
        {
            if (!model->upload_attempted)
            {
                model->upload_attempted = true;
                MapGlobeVehicleAsset asset;
                QString error;
                if (!mapGlobeLoadVehicleAsset(model->asset_path, asset, error))
                    qWarning() << "Buggy asset loading failed:" << model->asset_path << error;
                else
                {
                    model->bounds = mapGlobeVehicleBounds(asset);
                    model->ready = model->bounds
                        && mapGlobeVehicleHalfExtent(*model->bounds)
                        && model->gpu.upload(asset, false, false, true)
                        && model->gpu.wheelRig().has_value();
                    if (!model->ready)
                        qWarning() << "Buggy bounds, four-wheel rig or GPU upload failed:" << model->asset_path;
                }
            }
            if (model->ready)
            {
                vehicle_resources = this->globe_network.vehicleDrawResources();
                for (const MapGlobeVehiclePlacement &buggy : this->vehicles)
                {
                    if (buggy.kind!=model->kind) continue;
                    GeoWgs84Ellipsoid::EcefPositionD origin;
                    QMatrix4x4 basis;
                    if (buggy.physical_state)
                    {
                        const aowis::physics::BodyState &state = *buggy.physical_state;
                        const aowis::physics::Vector model_origin = mapGlobeVehicleModelOrigin(state,*model->bounds);
                        origin = {model_origin.x,model_origin.y,model_origin.z};
                        basis.setColumn(0,QVector4D(state.axisX.x,state.axisX.y,state.axisX.z,0));
                        basis.setColumn(1,QVector4D(-state.axisZ.x,-state.axisZ.y,-state.axisZ.z,0));
                        basis.setColumn(2,QVector4D(state.axisY.x,state.axisY.y,state.axisY.z,0));
                    }
                    else
                    {
                        origin = GeoWgs84Ellipsoid::geodeticToEcefD(buggy.longitude,buggy.latitude,buggy.height);
                        const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(buggy.longitude,buggy.latitude,buggy.height);
                        basis.setColumn(0,QVector4D(frame.east,0));
                        basis.setColumn(1,QVector4D(frame.north,0));
                        basis.setColumn(2,QVector4D(frame.up,0));
                        basis.rotate(-float(buggy.heading),0,0,1);
                    }
                    origin = onDrawnTerrain(origin);
                    double lon=buggy.longitude,lat=buggy.latitude;
                    GeoWgs84Ellipsoid::ecefToGeodetic(origin,&lon,&lat);
                    const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(lon,lat,0);
                    const QVector3D enu = mapBgfxHillshadeLightEnu();
                    const QVector3D lightEcef = frame.east * enu.x() + frame.north * enu.y() + frame.up * enu.z();
                    vehicle_poses.push_back({origin,basis,lightEcef,frame.up,
                        buggy.wheel_states ? &*buggy.wheel_states : nullptr,{},
                        &model->gpu,&*model->bounds});
                    appendSeatedFigures(buggy, vehicle_poses);
                }
            }
        }
    }
    if (this->globe_network_ready)
    {
        appendFiguresOnFoot(vehicle_poses);
        if (!vehicle_poses.empty())
            vehicle_resources = this->globe_network.vehicleDrawResources();
    }
    // Bake before submitting terrain. Terrain samples this atlas in its
    // normal material, independently of the engineering heatmap.
    MapBgfxGlobeVehicleShadowFrame shadows;
    if (!vehicle_poses.empty())
    {
        if (!this->vehicle_lighting_attempted)
        {
            this->vehicle_lighting_attempted = true;
            if (!this->vehicle_lighting.initialize(&MapBgfxBackend::loadProgram))
                qWarning() << "Vehicle lighting unavailable, using the plain model shader";
        }
        shadows = this->vehicle_shadow_gpu.bake(this->vehicle_shadow_view_id,
            vehicle_resources,this->globe_camera,vehicle_poses);
        if (shadows.draw_calls>0 && this->globe_surface->mapVisible()
            && this->globe_surface->vehicleShadowsReady())
            inputs.vehicle_shadows = &shadows;
    }
    const MapBgfxGlobeSurface::FrameResult result =
        this->globe_surface->render(this->scene_view_id, this->globe_camera, &this->imagery_gpu, inputs);
    // The atlas' frame (LRU, budget trim) advances in either mode.
    this->imagery_gpu.endFrame();
    this->globe_pending = result.pending || entranceAnimating;
    if (entranceAnimating)
        this->frame_animating = true;
    // The surface has resolved its final CPU topology (including fallback).
    // Only walking sessions retain collision terrain. The next navigation
    // tick can advance the character once this coverage is complete.
    const std::optional<MapGlobeEyePose> &walking_pose = this->map_model->globeEyePose();
    if (walking_pose && walking_pose->ground_walk)
    {
        const bool collision_pending = this->terrain_physics.sync(
            this->globe_surface->preparation(), *walking_pose);
        this->globe_pending = this->globe_pending || collision_pending;
        if (collision_pending)
            requestRedraw();
    }
    else
        this->terrain_physics.reset();
    this->imagery_quad_count = result.tiles_drawn;
    const std::optional<MapBgfxAmbientOcclusionCamera> occlusion =
        drawAmbientOcclusion(vehicle_poses, vehicle_resources);
    if (shadows.draw_calls>0 || occlusion || this->scene_view_id != this->map_view_id)
    {
        // The surface orders its existing heatmap bakes before main.
        // Include our silhouette atlas and the ambient occlusion in that
        // same reserved view range.
        const std::array<bgfx::ViewId,kMapBgfxViewCount> order =
            mapGlobeVehicleShadowViewOrder<MapBgfxGlobeSurface::HeatmapPageCount>(this->map_view_id);
        bgfx::setViewOrder(this->map_view_id,kMapBgfxViewCount,order.data());
        this->network_frame_stats.draw_calls += shadows.draw_calls;
    }
    // The network on top of the terrain, in the same view (its depth
    // tests run against the terrain's depth).
    if (this->distribution_network_visible && this->globe_network_ready)
    {
        // The terrain as drawn this frame (demand points are draped on it).
        this->globe_network.setTerrainSurfaceRevision(this->globe_surface->surfaceRevision());
        // The themed icon fill of the globe (globeSymbology()).
        this->entity_style.setIconDefaultFill(globeSymbology().icon_default_fill_color);
        synchronizeEntityStyle();
        const MapBgfxGlobeNetwork::FrameResult network = this->globe_network.render(
            this->scene_view_id, this->globe_camera, viewport, this->gpu_2d_scene.iconAtlasTexture(),
            this->entity_style, this->scene_widening);
        this->network_frame_stats.draw_calls += network.draw_calls;
    }
    // Visible vehicles use the identical poses (including wheel motion)
    // that just cast their shadows onto the terrain.
    MapGlobeCameraBasis camera_basis;
    if (!vehicle_poses.empty())
        this->globe_camera.viewProjectionMatrix(&camera_basis);
    const GeoWgs84Ellipsoid::EcefPositionD render_origin = this->globe_camera.renderOriginEcef();
    for (std::size_t index = 0; index < vehicle_poses.size(); ++index)
    {
        const MapBgfxGlobeVehicleDrawPose &pose = vehicle_poses[index];
        const QMatrix4x4 to_model = pose.basis.inverted();
        const QVector3D lightLocal = to_model.mapVector(pose.light_ecef).normalized();
        MapBgfxGlobeVehicleLighting::Scene scene;
        scene.sun = lightLocal;
        scene.up = to_model.mapVector(pose.vertical).normalized();
        scene.eye = to_model.mapVector(QVector3D(
            float(render_origin.x - pose.origin.x + double(camera_basis.eye.x())),
            float(render_origin.y - pose.origin.y + double(camera_basis.eye.y())),
            float(render_origin.z - pose.origin.z + double(camera_basis.eye.z()))));
        shadows.applyTo(index, pose, scene);
        QMatrix4x4 clip = this->globe_camera.viewProjectionMatrixForOrigin(pose.origin) * pose.basis;
        if (deviceDepthFromZero())
        {
            const QMatrix4x4 correction(1,0,0,0, 0,1,0,0, 0,0,0.5f,0.5f, 0,0,0,1);
            clip = correction * clip;
        }
        this->network_frame_stats.draw_calls += pose.gpu->draw(this->scene_view_id,
            vehicle_resources.programs[static_cast<std::size_t>(MapBgfxGlobeProgram::Model)],
            vehicle_resources.uniforms.view_projection,vehicle_resources.albedo_sampler,clip,
            pose.wheels,vehicle_resources.uniforms.model_light,lightLocal,BGFX_INVALID_HANDLE,pose.entrance,
            &this->vehicle_lighting,scene,false,pose.without_head);
    }
    if (occlusion)
    {
        this->ambient_occlusion_gpu.apply(this->scene_view_id, *occlusion);
        this->network_frame_stats.draw_calls += 1;
    }
}

std::optional<MapBgfxAmbientOcclusionCamera> MapBgfxMapView::drawAmbientOcclusion(
    const std::vector<MapBgfxGlobeVehicleDrawPose> &poses, const MapBgfxGlobeGpu::Input &resources)
{
    if (poses.empty() || !this->globe_surface->mapVisible()
        || (this->ambient_occlusion_source && !this->ambient_occlusion_source()))
        return std::nullopt;
    MapGlobeCameraBasis basis;
    const QMatrix4x4 from_render_origin = this->globe_camera.viewProjectionMatrix(&basis);
    const GeoWgs84Ellipsoid::EcefPositionD render_origin = this->globe_camera.renderOriginEcef();
    const GeoWgs84Ellipsoid::EcefPositionD eye{render_origin.x + double(basis.eye.x()),
        render_origin.y + double(basis.eye.y()), render_origin.z + double(basis.eye.z())};
    constexpr double reach_m = MapBgfxAmbientOcclusionGpu::ReachM;
    std::vector<const MapBgfxGlobeVehicleDrawPose *> close_by;
    for (const MapBgfxGlobeVehicleDrawPose &pose : poses)
        if (pose.gpu != nullptr
            && std::hypot(pose.origin.x - eye.x, pose.origin.y - eye.y, pose.origin.z - eye.z) < reach_m)
            close_by.push_back(&pose);
    double longitude = 0.0;
    double latitude = 0.0;
    if (close_by.empty() || !GeoWgs84Ellipsoid::ecefToGeodetic(eye, &longitude, &latitude))
        return std::nullopt;
    const MapBgfxAmbientOcclusionCamera camera = MapBgfxAmbientOcclusionCamera::make(
        this->globe_camera.viewProjectionMatrixForOrigin(eye), reach_m);
    const bgfx::ProgramHandle program =
        resources.programs[static_cast<std::size_t>(MapBgfxGlobeProgram::Model)];
    if (!camera.valid() || !bgfx::isValid(program) || !bgfx::isValid(resources.uniforms.model_light)
        || !this->ambient_occlusion_gpu.begin(this->occlusion_depth_view_id, this->occlusion_view_id,
            this->scene_pixels.width(), this->scene_pixels.height(), &MapBgfxBackend::loadProgram))
        return std::nullopt;
    const bool from_zero = deviceDepthFromZero();
    unsigned draws = unsigned(this->globe_surface->drawDepth(this->occlusion_depth_view_id,
        camera.depthMatrix(from_render_origin, from_zero), longitude, latitude, reach_m));
    for (const MapBgfxGlobeVehicleDrawPose *const pose : close_by)
        draws += pose->gpu->draw(this->occlusion_depth_view_id, program, resources.uniforms.view_projection,
            resources.albedo_sampler,
            camera.depthMatrix(this->globe_camera.viewProjectionMatrixForOrigin(pose->origin), from_zero)
                * pose->basis,
            pose->wheels, resources.uniforms.model_light, QVector3D(0, 0, 1),
            this->ambient_occlusion_gpu.opaquePixel(), pose->entrance, nullptr, {}, true, pose->without_head);
    this->ambient_occlusion_gpu.occlude(this->occlusion_view_id, camera);
    this->network_frame_stats.draw_calls += draws + 1;
    return camera;
}

bool MapBgfxMapView::drawnTerrainHeight(double longitude_deg, double latitude_deg, double *height_m,
                                        MapBgfxGlobeHeightCache::Source *source) const
{
    // drawnSurfaceHeightAt()'s ray start, above any exaggerated relief (as
    // MapGlobeTerrainNavigation::drawnSurfaceHeightAtCoordinate()).
    constexpr double ray_start_height_m = 9000.0 * MapModel::MaxView3dVerticalExaggeration + 1000.0;
    const MapGlobeSurfacePreparation &preparation = this->globe_surface->preparation();
    // On the surface as drawn: the relief (vertical exaggeration
    // included) of the drawn tile under the coordinate, the ellipsoid
    // where none is drawn (off screen, flat tiles).
    //
    // The mesh ray (drawnSurfaceHeightAt()) misses at many lattice points:
    // the lattice is aligned with tile borders, so its points lie on the
    // drawn meshes' cell edges, vertices and tile borders, where the
    // ray-triangle test can slip through every adjacent triangle (and a
    // tile border's neighbour tile is never tried). Those points fell to
    // sea level (spikes down through the terrain). For them the DEM the
    // drawn tile was built from gives the same height: its samples are
    // the mesh's vertices (elevation x exaggeration, as
    // MapGlobeVerticalTransform::terrainHeightM()), bilinear between.
    // Not the navigation's all-tiles ray scan: far too slow for a
    // lattice per frame.
    CoordinateWGS84 coordinate;
    coordinate.longitude_deg = longitude_deg;
    coordinate.latitude_deg = latitude_deg;
    MapGlobeSurfacePreparation::DrawnTile tile;
    const MapGlobeSurfacePreparation::DrawnSurfaceHeight drawn =
        preparation.drawnSurfaceHeightAt(coordinate, ray_start_height_m, height_m, &tile);
    *source = {tile.position_key, tile.collision_revision};
    if (drawn == MapGlobeSurfacePreparation::DrawnSurfaceHeight::Relief && std::isfinite(*height_m))
        return true;
    int visible_terrain_zoom = -1;
    double visible_cell_size_m = 0.0;
    if (!preparation.visibleTerrainSamplingAtCoordinate(
            coordinate, &visible_terrain_zoom, &visible_cell_size_m))
        return false;
    double elevation_m = 0.0;
    double cell_size_m = 0.0;
    if (!this->terrain_navigation.terrainElevationAtCoordinate(coordinate, &elevation_m, &cell_size_m)
        || !std::isfinite(elevation_m))
        return false;
    *height_m = elevation_m * this->map_model->view3dVerticalExaggeration();
    return std::isfinite(*height_m);
}

MapBgfxTerrainLinesGpu::Screen MapBgfxMapView::terrainLineScreen(const QSizeF &logical) const
{
    return {this->scene_view_id, logical.width(), logical.height(), viewDevicePixelRatio()};
}

void MapBgfxMapView::drawGlobeTerrainLines(const QSizeF &logical, const MapBgfxTerrainLineMesh::Sight &sight)
{
    const MapBgfxHudCanvas::TerrainLines &lines = this->overlay_canvas.terrainLines();
    MapBgfxTerrainLineMesh::Terrain terrain;
    terrain.revision = this->globe_surface->surfaceRevision();
    terrain.vertical_exaggeration = this->map_model->view3dVerticalExaggeration();
    terrain.height = [this](double longitude_deg, double latitude_deg, MapBgfxGlobeHeightCache::Source *source)
    {
        double height_m = 0.0;
        return drawnTerrainHeight(longitude_deg, latitude_deg, &height_m, source) ? height_m : 0.0;
    };
    terrain.unchanged = [this](const MapBgfxGlobeHeightCache::Source &source)
    {
        return this->globe_surface->preparation().drawnTileUnchanged({source.tile, source.revision});
    };
    // The terrain changes in nearly every frame that moves. Lines that are a
    // little off the ground for a moment are better than a map that jerks.
    QElapsedTimer clock;
    clock.start();
    const std::function<bool(bool)> time_left = [&clock](bool missing)
    {
        return clock.nsecsElapsed() < (missing ? 5000000 : 1500000);
    };
    if (!this->terrain_lines_gpu.prepareGlobe(lines.lines, terrain, sight, time_left))
        requestRedraw();
    // Relative to the origin of the lines: precise at Earth scale.
    const QMatrix4x4 matrix =
        this->globe_camera.viewProjectionMatrixForOrigin(this->terrain_lines_gpu.globeOrigin());
    const std::array<float, 16> view_projection = deviceDepthMatrix(matrix);
    this->terrain_lines_gpu.drawGlobe(terrainLineScreen(logical), lines.style, view_projection, sight.eye);
}

void MapBgfxMapView::renderGlobeOverlay(const QSizeF &logical)
{
    if (!this->globe_overlay_builder || !this->overlay_gpu.ready())
        return;
    const qreal ratio = viewDevicePixelRatio();
    const QScreen *overlay_screen = viewScreen();
    this->overlay_text_cache.setDevicePixelRatio(ratio);
    if (overlay_screen != nullptr)
        this->overlay_text_cache.setLogicalDpi(overlay_screen->logicalDotsPerInch());

    // The camera renderGlobe() just drew with (its viewport and sticky
    // render origin): canonical clip space as the globe network's picking
    // projects (projectToScreen() there), NDC y up -> logical px y down.
    const QSize viewport(std::max(1, qRound(logical.width())), std::max(1, qRound(logical.height())));
    MapGlobeCameraBasis basis;
    const QMatrix4x4 view_projection = this->globe_camera.viewProjectionMatrix(&basis);
    const GeoWgs84Ellipsoid::EcefPositionD origin = this->globe_camera.renderOriginEcef();
    const double eye_x = origin.x + double(basis.eye.x());
    const double eye_y = origin.y + double(basis.eye.y());
    const double eye_z = origin.z + double(basis.eye.z());
    const double vertical_exaggeration = this->map_model->view3dVerticalExaggeration();
    this->globe_overlay_height_cache.synchronize(
        this->globe_surface->surfaceRevision(), vertical_exaggeration);
    // One camera transform for terrain and network projections. Keep these
    // callbacks frame-local; they capture the camera and render origin by value.
    const std::function<bool(double, double, double, QPointF *, double *)> project_at_height =
        [view_projection, origin, eye_x, eye_y, eye_z, viewport](
            double longitude_deg, double latitude_deg, double height_m,
            QPointF *screen_position, double *distance_m) -> bool
    {
        if (!std::isfinite(longitude_deg) || !std::isfinite(latitude_deg)
            || !std::isfinite(height_m) || screen_position == nullptr)
            return false;
        // Beyond the horizon: the eye lies below the point's tangent plane
        // (geodetic up), so the globe hides it. Tested on the ellipsoid
        // first, before any relief lookup (a peak just past the horizon is
        // not worth one).
        const double longitude_rad = qDegreesToRadians(longitude_deg);
        const double latitude_rad = qDegreesToRadians(latitude_deg);
        const double up_x = std::cos(latitude_rad) * std::cos(longitude_rad);
        const double up_y = std::cos(latitude_rad) * std::sin(longitude_rad);
        const double up_z = std::sin(latitude_rad);
        const GeoWgs84Ellipsoid::EcefPositionD surface_point =
            GeoWgs84Ellipsoid::geodeticToEcefD(longitude_deg, latitude_deg, 0.0);
        if ((eye_x - surface_point.x) * up_x + (eye_y - surface_point.y) * up_y
            + (eye_z - surface_point.z) * up_z < 0.0)
            return false;
        const GeoWgs84Ellipsoid::EcefPositionD point =
            GeoWgs84Ellipsoid::geodeticToEcefD(longitude_deg, latitude_deg, height_m);
        // Relative to the render origin before the float conversion
        // (precision at Earth scale).
        const QVector4D clip = view_projection * QVector4D(float(point.x - origin.x),
                                                           float(point.y - origin.y),
                                                           float(point.z - origin.z), 1.0f);
        if (!(clip.w() > 1e-6f))
            return false;
        const double ndc_x = double(clip.x()) / double(clip.w());
        const double ndc_y = double(clip.y()) / double(clip.w());
        // Far off screen (grazing views): no use to a line, only float trouble.
        if (!(std::abs(ndc_x) < 1.0e4) || !(std::abs(ndc_y) < 1.0e4))
            return false;
        *screen_position = QPointF((ndc_x + 1.0) * double(viewport.width()) / 2.0,
                                   (1.0 - ndc_y) * double(viewport.height()) / 2.0);
        if (distance_m != nullptr)
        {
            const double dx = point.x - eye_x;
            const double dy = point.y - eye_y;
            const double dz = point.z - eye_z;
            *distance_m = std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        return true;
    };
    // Both the draped and raised overlay use this exact same cached height.
    const std::function<double(double,double)> ground_height_at =
        [this](double longitude_deg, double latitude_deg) -> double
    {
        double height_m = 0.0;
        const bool height_known = this->globe_overlay_height_cache.height(
            longitude_deg, latitude_deg, &height_m,
            [this, longitude_deg, latitude_deg](double *sampled_height_m,
                                                MapBgfxGlobeHeightCache::Source *source) -> bool
        {
            return drawnTerrainHeight(longitude_deg, latitude_deg, sampled_height_m, source);
        }, [this](const MapBgfxGlobeHeightCache::Source &source)
        {
            return this->globe_surface->preparation().drawnTileUnchanged({source.tile, source.revision});
        });
        return height_known ? height_m : 0.0; // ellipsoid without relief
    };
    const GlobeProjector projector =
        [ground_height_at, project_at_height](double longitude_deg, double latitude_deg,
                                              QPointF *screen_position, double *distance_m) -> bool
    {
        if (!std::isfinite(longitude_deg) || !std::isfinite(latitude_deg))
            return false;
        return project_at_height(longitude_deg, latitude_deg,
            ground_height_at(longitude_deg, latitude_deg), screen_position, distance_m);
    };
    this->globe_height_above_ground_projector =
        [ground_height_at, project_at_height](double longitude_deg, double latitude_deg,
            double height_m, QPointF *screen_position, double *distance_m) -> bool
    {
        if (!std::isfinite(longitude_deg) || !std::isfinite(latitude_deg)
            || !std::isfinite(height_m) || height_m < 0.0)
            return false;
        // A flag is presentation geometry, not hydraulic elevation. Its
        // physical metre length stays independent of network lift and terrain
        // exaggeration; its base follows the exaggerated drawn surface.
        return project_at_height(longitude_deg, latitude_deg,
            ground_height_at(longitude_deg, latitude_deg) + height_m, screen_position, distance_m);
    };
    const MapGlobeVerticalTransform vertical_transform(
        vertical_exaggeration, this->map_model->view3dNetworkGroundOffsetM());
    const GlobeElevatedProjector elevated_projector =
        [project_at_height, vertical_transform](double longitude_deg, double latitude_deg,
                                                double elevation_m, QPointF *screen_position,
                                                double *distance_m) -> bool
    {
        if (!std::isfinite(elevation_m))
            return false;
        return project_at_height(longitude_deg, latitude_deg,
                                 vertical_transform.networkHeightM(elevation_m),
                                 screen_position, distance_m);
    };
    // The editor uses the precise same projection that drew the sprite hit
    // rectangles. Keep a value-capturing copy, never frame-local references.
    this->globe_interaction_projector = projector;
    // Query retained ECEF icon anchors against the view before consulting
    // terrain. Use only side planes: near/far clipping can differ between
    // Vulkan/GL/WebGL, whereas these four side inequalities are universal.
    // The same margin used by the Editor pixel cull keeps edge sprites.
    const double logical_margin = 2.0 * 240.0 + 24.0; // maximum editor icon width (40 px * 600%)
    MapBgfxGlobeIconIndex::Frustum frustum;
    frustum.valid = true;
    // The ray's start uses the *maximum possible* exaggeration, but the
    // index can bound the actually drawn height at the current exaggeration.
    // A conservative 9000 m DEM elevation cap plus 1000 m covers negative
    // elevations and leaves headroom for displaced terrain.
    frustum.relief_allowance_m = 9000.0 * vertical_exaggeration + 1000.0;
    frustum.lowest_m = -1000.0 * vertical_exaggeration;
    frustum.highest_m = 9000.0 * vertical_exaggeration;
    const int side_axis[4] = {0, 0, 1, 1};
    const double side_sign[4] = {1.0, -1.0, 1.0, -1.0};
    const std::function<MapBgfxGlobeIconIndex::Plane(int, double)> side_plane =
        [&](int side, double margin) -> MapBgfxGlobeIconIndex::Plane
    {
        const int row = side_axis[side];
        const double sign = side_sign[side];
        const double extent = row == 0 ? viewport.width() : viewport.height();
        const double expansion = 1.0 + 2.0 * margin / extent;
        MapBgfxGlobeIconIndex::Plane plane;
        plane.x = expansion * double(view_projection(3, 0))
                  + sign * double(view_projection(row, 0));
        plane.y = expansion * double(view_projection(3, 1))
                  + sign * double(view_projection(row, 1));
        plane.z = expansion * double(view_projection(3, 2))
                  + sign * double(view_projection(row, 2));
        plane.offset = expansion * double(view_projection(3, 3))
                     + sign * double(view_projection(row, 3))
                     - plane.x * origin.x - plane.y * origin.y - plane.z * origin.z;
        return plane;
    };
    for (int side = 0; side < 4; ++side)
    {
        frustum.sides[std::size_t(side)] = side_plane(side, logical_margin);
        frustum.screen_sides[std::size_t(side)] =
            side_plane(side, MapBgfxGlobeIconIndex::Frustum::ScreenMarginPixels);
    }
    const std::uint64_t cache_hits_before = this->globe_overlay_height_cache.hits();
    const std::uint64_t terrain_samples_before = this->globe_overlay_height_cache.samples();
    const std::uint64_t unavailable_reuses_before = this->globe_overlay_height_cache.unavailableReuses();
    const std::uint64_t evictions_before = this->globe_overlay_height_cache.evictionCount();
    MapBgfxOverlayGlyphs glyphs = beginOverlayGlyphs();
    this->globe_overlay_builder(&this->overlay_canvas, &this->overlay_text_cache, &glyphs,
                                projector, elevated_projector, logical, frustum);
    this->overlay_canvas.endGroundMark();
    this->globe_height_above_ground_projector = {};
    MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::GlobeTerrainHeightCacheHit,
                              quint64(this->globe_overlay_height_cache.hits() - cache_hits_before));
    MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::GlobeTerrainHeightSample,
                              quint64(this->globe_overlay_height_cache.samples() - terrain_samples_before));
    MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::GlobeTerrainHeightUnavailableReuse,
                              quint64(this->globe_overlay_height_cache.unavailableReuses()
                                      - unavailable_reuses_before));
    MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::GlobeTerrainHeightEviction,
                              quint64(this->globe_overlay_height_cache.evictionCount()
                                      - evictions_before));
    this->overlay_gpu.uploadAtlas(&this->overlay_text_cache);
    this->overlay_canvas.endGroundMark();
    std::array<float, 16> matrix;
    std::copy_n(view_projection.constData(), matrix.size(), matrix.begin());
    const MapBgfxGroundDepth ground_depth(matrix, {double(basis.eye.x()), double(basis.eye.y()), double(basis.eye.z())},
                                          viewport.width(), viewport.height(), deviceDepthFromZero());
    const MapBgfxHudCanvas::GroundMark *placed_mark = nullptr;
    MapBgfxGroundDepth::Vector mark_centre, mark_up;
    this->overlay_gpu.draw(this->scene_view_id, this->overlay_canvas, logical, QPointF(), [&]
    {
        drawGlobeTerrainLines(logical, {frustum, {eye_x, eye_y, eye_z}});
    }, [&](const MapBgfxHudCanvas::GroundMark &mark, double x, double y) -> float
    {
        if (&mark != placed_mark)
        {
            placed_mark = &mark;
            const double longitude = qDegreesToRadians(mark.longitude), latitude = qDegreesToRadians(mark.latitude);
            const GeoWgs84Ellipsoid::EcefPositionD place = GeoWgs84Ellipsoid::geodeticToEcefD(
                mark.longitude, mark.latitude, ground_height_at(mark.longitude, mark.latitude));
            mark_centre = {place.x - origin.x, place.y - origin.y, place.z - origin.z};
            mark_up = {std::cos(latitude) * std::cos(longitude), std::cos(latitude) * std::sin(longitude),
                       std::sin(latitude)};
        }
        return ground_depth.at(mark_centre, mark_up, x, y);
    });
    drawOverlayGlyphs(glyphs, logical, QPointF());
}

void MapBgfxMapView::renderLabels(const QSizeF &logical, const MapBgfx2d::Camera &network_camera,
                                  const MapBgfx2dSymbology::Sizes &sizes)
{
    const MapRenderDiagnostics::Scope timing(MapRenderDiagnostics::Counter::Bgfx2dLabels);
    if (!this->label_settings.anyEnabled() || !this->label_gpu.ready()
        || !this->retained_scene.hasSnapshot() || !this->prepared_2d_scenes.active().isPrepared())
    {
        return;
    }
    const qreal ratio = viewDevicePixelRatio();
    const QScreen *label_screen = viewScreen();
    if (!this->label_glyphs)
        this->label_glyphs = std::make_unique<MapBgfxGlyphAtlas>(1024);
    MapBgfxGlyphAtlas *glyphs = this->label_glyphs.get();
    const double dpi = label_screen != nullptr ? label_screen->logicalDotsPerInch() : 96.0;

    LabelBuildKey key;
    key.world_pixels = network_camera.world_pixels;
    key.viewport_width = logical.width();
    key.viewport_height = logical.height();
    key.node_half_px = sizes.node_half_px;
    key.icon_size_px = sizes.icon_size_px;
    key.device_pixel_ratio = ratio;
    key.preparation_id = this->prepared_2d_scenes.active().preparationId();
    key.atlas_generation = glyphs->generation();
    // Unchanged content and zoom: a pure pan draws the last build translated
    // (it was built with a margin around the viewport, map_bgfx_pan_reuse.h).
    QPointF offset;
    if (this->labels_dirty || !(key == this->label_build_key)
        || !this->label_pan.reuse(network_camera, logical, ratio, &offset))
    {
        // The application font one step smaller, pixel sized (the glyph
        // layout and the placement metrics then agree on every screen).
        QFont font = QGuiApplication::font();
        const double point_size = font.pointSizeF() > 0.0 ? font.pointSizeF() : 9.0;
        font.setPixelSize(std::max(9, int(std::lround(0.92 * point_size * dpi / 72.0))));

        // Hidden entities (editor move preview) by entity key.
        QSet<quint64> hidden_keys;
        for (const QUuid &uuid : this->hidden_entity_uuids)
        {
            const QHash<QUuid, quint64>::const_iterator found =
                this->entity_key_by_uuid.constFind(uuid);
            if (found != this->entity_key_by_uuid.cend())
                hidden_keys.insert(found.value());
        }
        // Default symbol boxes: what the GPU network draws (dots, or icons
        // of icon_size_px with the atlas aspect; pipes have none).
        const MapNetworkRenderSymbology &symbology = this->symbology;
        const MapBgfxLabels::SymbolRect icon_box = [sizes](InfrastructureEntity entity_type)
        {
            const MapIconAtlasEntry entry = mapIconAtlasEntry(entity_type);
            const double half_width = sizes.icon_size_px * entry.width_ratio * 0.5;
            const double half_height = sizes.icon_size_px * entry.height_ratio * 0.5;
            return MapBgfxHudRect{-half_width, -half_height, 2.0 * half_width, 2.0 * half_height};
        };
        const MapBgfxLabels::SymbolRect default_node_symbol =
            [&symbology, sizes, icon_box](InfrastructureEntity entity_type)
        {
            if (entity_type != InfrastructureEntity::Junction && symbology.show_icons
                && mapHasIcon(entity_type))
                return icon_box(entity_type);
            if (entity_type == InfrastructureEntity::Junction && !symbology.show_junctions)
                return MapBgfxHudRect();
            const double half = sizes.node_half_px;
            return MapBgfxHudRect{-half, -half, 2.0 * half, 2.0 * half};
        };
        const MapBgfxLabels::SymbolRect default_link_symbol =
            [&symbology, icon_box](InfrastructureEntity entity_type)
        {
            if (entity_type != InfrastructureEntity::Pipe && symbology.show_icons
                && mapHasIcon(entity_type))
                return icon_box(entity_type);
            return MapBgfxHudRect();
        };

        // Labels have no screen-anchored parts: a rebuild while panning gets
        // the margin, so the labels scrolling in from the edges are placed
        // already (and decluttered against what lies beyond the edge).
        const MapBgfxPanReuse::Build build =
            this->label_pan.begin(network_camera, logical, ratio, true);
        offset = build.offset;
        MapBgfxLabels::Inputs inputs;
        inputs.viewport = build.viewport;
        inputs.camera = build.camera;
        inputs.scene = &this->prepared_2d_scenes.active();
        inputs.snapshot = &this->retained_scene.snapshot();
        inputs.settings = this->label_settings;
        inputs.node_values = &this->symbology.node_values;
        inputs.link_values = &this->symbology.link_values;
        inputs.node_value_format = this->label_node_format;
        inputs.link_value_format = this->label_link_format;
        inputs.hidden_keys = &hidden_keys;
        inputs.node_symbol = this->label_node_symbol ? this->label_node_symbol : default_node_symbol;
        inputs.link_symbol = this->label_link_symbol ? this->label_link_symbol : default_link_symbol;
        inputs.font = font;
        inputs.device_pixel_ratio = ratio;
        inputs.time_s = double(this->hud_clock.elapsed()) / 1000.0;
        const bool complete = this->labels.build(&this->label_canvas, glyphs, inputs);
        // Deferred or fading labels: build again next frame even without a
        // change (labels_dirty keeps frames coming, see frame_animating).
        this->labels_dirty = !complete;
        key.atlas_generation = glyphs->generation();
        this->label_build_key = key;
    }
    this->label_gpu.uploadAtlas(glyphs);
    this->label_gpu.draw(this->map_view_id, this->label_canvas, logical, MapBgfxLabels::HaloColor,
                         MapBgfxLabels::HaloPx, ratio, offset);
}

void MapBgfxMapView::renderHud(const QSizeF &logical, const MapBgfx2d::Camera &camera)
{
    const MapRenderDiagnostics::Scope timing(MapRenderDiagnostics::Counter::BgfxHud);
    if (!this->hud_gpu.ready())
        return;
    const qreal ratio = viewDevicePixelRatio();
    const QScreen *hud_screen = viewScreen();
    this->hud_text_cache.setDevicePixelRatio(ratio);
    if (hud_screen != nullptr)
        this->hud_text_cache.setLogicalDpi(hud_screen->logicalDotsPerInch());
    // 3D is offered when the globe surface initialized.
    this->hud.setViewMode(this->camera_state.mode == MapViewMode::TwoD, this->globe_ready);
    const std::optional<MapGlobeEyePose> &eye_pose = this->map_model->globeEyePose();
    this->hud.setWalkingActive(eye_pose && eye_pose->ground_walk);
    this->hud.setDrivingActive(this->terrain_physics.drivingVehicle(),this->terrain_physics.occupiedMotorbike(),this->terrain_physics.occupiedBuggy());
    const std::optional<MapGlobeBoarding::Sample> boarding = this->terrain_physics.boardingSample();
    this->hud.setBoardingStage(boarding ? std::optional(boarding->stage) : std::nullopt);
    showAnimations();
    this->hud.setFrameRate(this->frame_rate_meter.reading());
    if (this->length_formatter)
        this->hud.setEyeHeight((this->eye_height_m - MapGlobeWalking::LowestEyesM) / (MapGlobeWalking::HighestEyesM - MapGlobeWalking::LowestEyesM),
                               this->length_formatter(this->eye_height_m), this->length_formatter(MapGlobeWalking::HighestEyesM));
    MapBgfxHud::FrameInputs inputs;
    inputs.viewport = logical;
    inputs.layout_direction = this->host->mapViewLayoutDirection();
    inputs.two_d = this->camera_state.mode == MapViewMode::TwoD;
    inputs.camera = camera;
    inputs.time_s = double(this->hud_clock.elapsed()) / 1000.0;
    // Keep benchmark notifications out of comparison screenshots. Text is
    // stable during each phase; only the small progress bar changes per frame.
    if (!this->globe_benchmark_capture)
    {
        if (this->globe_benchmark.active())
        {
            inputs.benchmark_title = this->globe_benchmark.combinedMode()
                ? tr("Terrain benchmark %1 / 4 · %2")
                    .arg(int(this->globe_benchmark.index()) + 1)
                    .arg(QString::fromLatin1(this->globe_benchmark.combinedName()))
                : this->globe_benchmark.errorMode()
                ? tr("Terrain benchmark %1 / %2 · Error %3 px (0 = off)")
                    .arg(int(this->globe_benchmark.index()) + 1)
                    .arg(int(MapGlobeBenchmarkSequence::ErrorThresholds.size()))
                    .arg(this->globe_benchmark.errorThreshold(), 0, 'f', 1)
                : tr("Terrain benchmark %1 / %2 · LOD floor %3")
                .arg(int(this->globe_benchmark.index()) + 1)
                .arg(int(MapGlobeBenchmarkSequence::Floors.size()))
                .arg(this->globe_benchmark.floor(), 0, 'f', 3);
            inputs.benchmark_detail = this->globe_benchmark.measuring()
                ? tr("Measuring (20 s) · B: cancel")
                : this->globe_benchmark.settling()
                    ? tr("Stabilizing (5 s) · B: cancel")
                    : tr("Waiting for terrain and imagery · B: cancel");
            inputs.benchmark_progress = this->globe_benchmark.phaseProgress(
                this->globe_benchmark_clock.elapsed());
        }
        else
        {
            inputs.benchmark_title = this->globe_benchmark_notice_title;
            inputs.benchmark_detail = this->globe_benchmark_notice_detail;
#if !defined(Q_OS_WASM) && !defined(Q_OS_ANDROID) && !defined(Q_OS_IOS)
            if (inputs.benchmark_title.isEmpty() && !inputs.two_d
                && this->render_target == RenderTarget::NativeWindow
                && qEnvironmentVariableIntValue("AOWIS_GLOBE_BENCHMARK") == 1)
            {
                inputs.benchmark_title = tr("Terrain benchmark ready");
                inputs.benchmark_detail = tr("B: start fixed-camera sweep");
            }
#endif
        }
    }
    // Globe controls (slice 5): camera state from the model, the toggles,
    // underground mode and terrain-mesh progress from this surface.
    MapBgfxHud::Globe globe;
    globe.visible = this->camera_state.mode == MapViewMode::Globe && this->globe_ready;
    if (globe.visible)
    {
        if (this->globe_hud_state_provider)
            this->globe_hud_state_provider(*this->map_model, globeViewportSize(), &globe);
        globe.underground_mode = int(this->underground_mode);
        globe.wireframe = terrainWireframeVisible();
        globe.map_tiles = mapTilesVisible();
        globe.hillshade = terrainHillshadeVisible();
        this->globe_surface->terrainMeshProgress(&globe.mesh_completed, &globe.mesh_total, &globe.mesh_active);
    }
    this->hud.setGlobe(globe);
    // The globe draws coarser tiles towards the horizon, so it credits every
    // source of the provider's fallback chain; 2D only the one in view.
    QVector<MapCredit> credits;
    if (globe.visible)
    {
        if (globe.map_tiles)
            credits = this->map_model->imageryCredits(MapModel::MinZoom, MapModel::MaxTileZoom);
        const MapTerrainDatasetInfo *terrain = this->terrain_repository != nullptr
            ? this->terrain_repository->activeDataset() : nullptr;
        if (terrain != nullptr)
            MapCredits::merge(&credits, MapCredits::terrain(terrain->dataset));
    }
    else
    {
        const int zoom = MapBgfx2dImagery::imageryZoomFor(this->camera_state.continuous_2d_zoom,
                                                          MapModel::MinZoom, MapModel::MaxTileZoom);
        credits = this->map_model->imageryCredits(zoom, zoom);
    }
    this->hud.setCredits(credits);
    this->hud.build(&this->hud_canvas, &this->hud_text_cache, inputs,
                    MapBgfxHud::Palette::fromQPalette(this->host->mapViewPalette()));
    this->hud_gpu.uploadAtlas(&this->hud_text_cache);
    this->hud_gpu.draw(this->map_view_id, this->hud_canvas, logical);
}

void MapBgfxMapView::handleHostShown()
{
    // Host context: the host's next render pass initializes and draws.
    if (this->render_target == RenderTarget::HostContext)
    {
        requestRedraw();
        return;
    }
    if (this->initialized) {
        synchronizeGeometry();
        startFrameLoop();
#if defined(Q_OS_LINUX) && !defined(Q_OS_WASM)
        if (qEnvironmentVariableIntValue("AOWIS_BGFX_THREE_VIEW_PROBE") != 0)
            QTimer::singleShot(0, this, [this]() { startThreeViewProbe(); });
        else if (qEnvironmentVariableIntValue("AOWIS_BGFX_TWO_VIEW_PROBE") != 0)
            QTimer::singleShot(0, this, [this]() { startMultiViewProbe(); });
#endif
        return;
    }
    if (this->reinitialize_on_surface)
    {
        scheduleBackendRestart();
        return;
    }
    if (this->failed || this->initialization_attempted)
        return;
    beginInitialization();
}

void MapBgfxMapView::beginInitialization()
{
    // Native platform window and Qt's WASM shadow-root must exist first.
    QTimer::singleShot(0, this, [this]() {
        if (!this->host->mapViewVisible() || this->failed || this->initialization_attempted || this->initialized)
            return;
        this->initialization_attempted = true;
        qInfo() << "bgfx map: initializing at" << physicalSize() << "physical pixels";
        if (initializeBackend())
        {
            qInfo() << "bgfx map: initialized, waiting for the first frame";
            startFrameLoop();
            return;
        }
        if (this->device_busy)
        {
            // The other map tab has not released the device yet (it is
            // still visible); not a failure.
            this->initialization_attempted = false;
            QTimer::singleShot(250, this, [this]() { beginInitialization(); });
            return;
        }
        fail(QStringLiteral("bgfx initialization failed (%1)").arg(startupDiagnostics()));
    });
}

void MapBgfxMapView::handleHostHidden(bool minimized)
{
    if (!minimized || !walkingOnGround())
    {
        for (MapGlobeVehiclePlacement &vehicle : this->vehicles)
            vehicle.resetEntrances();
        this->terrain_physics.reset();
    }
    finishGlobeBenchmark(QStringLiteral("map hidden"));
    stopFrameLoop();
#if defined(Q_OS_LINUX) && !defined(Q_OS_WASM)
    // Do not keep a visible native probe when the Maps page is hidden.
    // Retire its swapchain before Qt destroys the platform surface.
    stopMultiViewProbe();
    stopThreeViewProbe();
#endif
    // No popup survives the map being hidden (tab switch, fullscreen).
    this->hud.closePopup();
    // A main-navigation tab change hides this widget, not its native window
    // *identity*. Retain the bgfx device, shaders, textures and terrain GPU
    // caches; only rendering pauses. Re-entering the tab takes the cheap
    // initialized branch of handleHostShown() instead of bgfx::init(). Genuine
    // native-surface destruction is handled in eventFilter(), and explicit
    // native-window replacement still calls suspendForNativeWindowChange().
#ifdef Q_OS_WASM
    // Unlike the desktop's embedded QWindow, the browser canvas lives above
    // Qt's widgets. Hide it explicitly so it cannot cover another main page.
    // Never hide a canvas already handed over to a different surface.
    if (BgfxDeviceManager::shared().owns(this) || !BgfxDeviceManager::shared().hasOwner())
        aowisBgfxMapGeometry(0, 0, 0, 0, 0);
#endif
}

void MapBgfxMapView::handleHostChange(QEvent::Type type)
{
    if (type == QEvent::LanguageChange || type == QEvent::LayoutDirectionChange)
    {
        // The HUD remeasures translated text and reanchors RTL controls in
        // the next frame. Do not reset the camera, atlas, or active popup.
        this->hud.languageChanged();
        this->labels_dirty = true;
        requestRedraw();
        if (type == QEvent::LanguageChange)
            emit localizedPresentationRefreshRequested();
    }
    if (type == QEvent::FontChange)
        this->hud.setFont(this->host->mapViewFont());
    if (type == QEvent::PaletteChange || type == QEvent::FontChange
        || type == QEvent::StyleChange || type == QEvent::ApplicationPaletteChange)
    {
        requestRedraw();
        // The globe network's icon fill follows the theme.
        if (type != QEvent::FontChange)
            this->globe_network.setSymbology(globeSymbology());
    }
}

void MapBgfxMapView::handleHostResized()
{
    synchronizeGeometry();
}

QSize MapBgfxMapView::physicalSize() const
{
    const QSize logical = viewLogicalPixels();
    const qreal ratio = viewDevicePixelRatio();
    return QSize(std::max(1, qRound(logical.width() * ratio)),
                 std::max(1, qRound(logical.height() * ratio)));
}

// The camera works in logical (device-independent) pixels like MapModel,
// MapWidget, the scale bar and the CPU renderer: one 2D zoom level means
// 256 * 2^zoom *logical* pixels per world. Passing physical pixels made the
// bgfx map one octave too small at devicePixelRatio 2 (and fixed-pixel
// markers half-size). The clip transform only needs the ratio, so the
// physical framebuffer size is still used for the view rectangle.
QSizeF MapBgfxMapView::logicalSize() const
{
    const QSize logical = viewLogicalPixels();
    return QSizeF(std::max(1, logical.width()), std::max(1, logical.height()));
}

// The native window when the view renders into its own (desktop), else the
// host's area (WASM canvas, host context).
QSize MapBgfxMapView::viewLogicalPixels() const
{
#ifndef Q_OS_WASM
    if (this->native_window != nullptr)
        return this->native_window->size();
#endif
    return this->host->mapViewLogicalSize();
}

qreal MapBgfxMapView::viewDevicePixelRatio() const
{
#ifndef Q_OS_WASM
    if (this->native_window != nullptr)
        return this->native_window->devicePixelRatio();
#endif
    return this->host->mapViewDevicePixelRatio();
}

QScreen *MapBgfxMapView::viewScreen() const
{
#ifndef Q_OS_WASM
    if (this->native_window != nullptr)
        return this->native_window->screen();
#endif
    return this->host->mapViewScreen();
}

double MapBgfxMapView::refreshPeriodSeconds() const
{
#ifdef Q_OS_WASM
    // Unknown in the browser; MapFramePacer estimates it from rAF stamps.
    return 0.0;
#else
    const QScreen *screen = this->native_window != nullptr
        ? this->native_window->screen() : nullptr;
    const double rate = screen != nullptr ? double(screen->refreshRate()) : 0.0;
    if (!std::isfinite(rate) || rate < 20.0 || rate > 500.0)
        return 0.0;
    return 1.0 / rate;
#endif
}

void MapBgfxMapView::startFrameLoop()
{
    // Host context: the host's render passes are the frame loop.
    if (this->render_target == RenderTarget::HostContext)
    {
        requestRedraw();
        return;
    }
    if (this->frame_loop_running || !this->initialized || this->failed)
        return;
    this->frame_loop_running = true;
    // A (re)started loop presents its first frame unconditionally.
    this->presented_valid = false;
    this->redraw_requested = true;
    this->frame_pacer.reset();
    this->frame_clock.invalidate();
    this->frame_rate_meter.reset();
    this->last_frame_time_ms = -1.0;
#ifdef Q_OS_WASM
    g_bgfx_frame_loop_surface = this;
    ++g_bgfx_frame_loop_generation;
    emscripten_request_animation_frame_loop(
        &MapBgfxMapView::animationFrameCallback,
        reinterpret_cast<void *>(g_bgfx_frame_loop_generation));
#else
    // Fire slightly faster than the display: bgfx::frame() blocks in the
    // vsync swap, so every tick presents exactly one refresh. A timer
    // *slower* than the display (e.g. 17 ms at 59.94 Hz) would instead
    // repeat a frame every ~1 s. One timer only -- see MapWidget.
    const double period_s = refreshPeriodSeconds() > 0.0
        ? refreshPeriodSeconds() : 1.0 / kFallbackRefreshHz;
    this->frame_timer.setInterval(std::max(1, int(std::floor(period_s * 1000.0)) - 1));
    this->frame_timer.start();
#endif
}

void MapBgfxMapView::stopFrameLoop()
{
    this->frame_loop_running = false;
    this->frame_timer.stop();
#ifdef Q_OS_WASM
    ++g_bgfx_frame_loop_generation;
#endif
}

#ifdef Q_OS_WASM
EM_BOOL MapBgfxMapView::animationFrameCallback(double time_ms, void *user_data)
{
    MapBgfxMapView *surface = g_bgfx_frame_loop_surface;
    if (surface == nullptr || !surface->frame_loop_running
        || reinterpret_cast<quintptr>(user_data) != g_bgfx_frame_loop_generation)
        return EM_FALSE;

    // rAF timestamps are the browser's frame (vsync) times: they are the
    // presentation clock, unlike Qt's setTimeout-based QTimer on WASM.
    double elapsed_seconds = 0.0;
    if (surface->last_frame_time_ms >= 0.0)
        elapsed_seconds = surface->frame_pacer.advance(
            (time_ms - surface->last_frame_time_ms) / 1000.0, 0.0);
    surface->last_frame_time_ms = time_ms;
    surface->renderFrameAt(elapsed_seconds);
    return surface->frame_loop_running ? EM_TRUE : EM_FALSE;
}
#endif

void MapBgfxMapView::synchronizeGeometry()
{
#ifdef Q_OS_WASM
    // The shared canvas follows the map that owns the device.
    if (BgfxDeviceManager::shared().owns(this) || !BgfxDeviceManager::shared().hasOwner())
    {
        const QPoint position = this->host->mapViewGlobalPosition();
        const QSize logical_size = this->host->mapViewLogicalSize();
        aowisBgfxMapGeometry(position.x(), position.y(),
                             logical_size.width(), logical_size.height(),
                             this->host->mapViewVisible() && this->initialized ? 1 : 0);
    }
#endif
    if (!this->initialized)
        return;
    if (this->render_target == RenderTarget::HostContext)
    {
        // The host resizes its own framebuffer; bgfx only learns the new
        // back-buffer size (GL viewport origin). No swap, no vsync.
        const QSize host_pixels = physicalSize();
        if (host_pixels == this->last_physical_size)
            return;
        this->last_physical_size = host_pixels;
        const bgfx::SwapChain host_chain = BgfxNativeSurface::resizeSwapChain(
            static_cast<std::uint32_t>(host_pixels.width()),
            static_cast<std::uint32_t>(host_pixels.height()));
        bgfx::reset(BGFX_RESET_NONE, &host_chain);
        return;
    }
#ifndef Q_OS_WASM
    // Tab changes unmap the embedded QWindow. Do not reset a Vulkan/GL
    // swapchain until the native window is exposed again; Qt may resize it
    // while its page is hidden. The first resumed frame applies that resize.
    if (!this->host->mapViewVisible() || this->native_window == nullptr || !this->native_window->isExposed())
        return;
#endif
    const QSize pixels = physicalSize();
    // Polled every frame (synchronizeGeometry() runs per tick): the setting
    // is a plain function call, the reset happens only when it changed.
    const uint32_t swap_chain_flags = currentSwapChainFlags();
    const bool antialiasing_changed = swap_chain_flags != this->last_swap_chain_flags;
    if (pixels == this->last_physical_size && !antialiasing_changed)
        return;
    this->last_physical_size = pixels;
    if (antialiasing_changed && MapRenderDiagnostics::enabled())
        qInfo() << "bgfx map: back buffer reset for antialiasing, swap chain flags"
                << Qt::hex << swap_chain_flags;
    // Preserve a depth attachment across resize. The default SwapChain()
    // requests none, even though bgfx::Init defaults to D24S8.
    bgfx::SwapChain swap_chain = BgfxNativeSurface::resizeSwapChain(
        static_cast<std::uint32_t>(pixels.width()),
        static_cast<std::uint32_t>(pixels.height()));
    swap_chain.flags = swap_chain_flags;
    bgfx::reset(BgfxWindowDevice::ResetFlags, &swap_chain);
    this->last_swap_chain_flags = swap_chain_flags;
    // An antialiasing change alone moves no camera: present it.
    if (antialiasing_changed)
        requestRedraw();
}

uint32_t MapBgfxMapView::currentSwapChainFlags() const
{
#ifdef Q_OS_WASM
    return BGFX_SWAP_CHAIN_NONE;
#else
    const int samples = this->antialiasing_samples_source
        ? this->antialiasing_samples_source()
        : BgfxAntialiasingDefaultSamples;
    return bgfxMsaaSwapChainFlag(samples);
#endif
}

void MapBgfxMapView::setAmbientOcclusionSource(std::function<bool()> source)
{
    this->ambient_occlusion_source = std::move(source);
    requestRedraw();
}

void MapBgfxMapView::setAntialiasingSamplesSource(std::function<int()> source)
{
    this->antialiasing_samples_source = std::move(source);
    requestRedraw();
}

bool MapBgfxMapView::initializeBackend()
{
    this->device_busy = false;
    if (!BgfxDeviceManager::shared().prepareFor(this))
    {
        // Step 1 deliberately retains the single-visible-surface contract.
        qInfo() << "bgfx map: the device is in use by another visible map; waiting";
        this->device_busy = true;
        return false;
    }
    bgfx::Init settings{};
    settings.limits.maxTransientVbSize = kTransientVertexBytes;
    settings.limits.maxTransientIbSize = kTransientIndexBytes;
    this->startup_step = "preparing the render target";
#ifdef Q_OS_WASM
    if (!aowisBgfxMapPrepare())
    {
        // window.aowisBgfxMap missing (aowis-bgfx-map.js not loaded), Qt's
        // screen element not found, or specialHTMLTargets unavailable.
        qWarning() << "bgfx map: the browser canvas could not be prepared";
        return false;
    }
    settings.swapChain.nwh = const_cast<char *>("!aowis-bgfx-map");
    {
        const EMSCRIPTEN_WEBGL_CONTEXT_HANDLE context = createBrowserContext();
        if (context <= 0)
        {
            qWarning() << "bgfx map: the WebGL 2 context could not be created, error"
                       << int(context);
            return false;
        }
        settings.platformData.context =
            reinterpret_cast<void *>(static_cast<intptr_t>(context));
    }
#else
    const BgfxNativeSurface surface = captureNativeSurface(this->native_window);
    if (!surface.valid())
    {
        qWarning() << "bgfx monitor: native surface unavailable for Qt platform"
                   << QGuiApplication::platformName();
        return false;
    }
    surface.configurePrimary(&settings);
#endif
    const QSize pixels = physicalSize();
    settings.swapChain.width = static_cast<uint32_t>(pixels.width());
    settings.swapChain.height = static_cast<uint32_t>(pixels.height());
    settings.reset = BgfxWindowDevice::ResetFlags;
    settings.swapChain.flags = currentSwapChainFlags();
    this->last_swap_chain_flags = settings.swapChain.flags;

    BgfxWindowDevice::Request request;
    request.owner = this;
    request.name = "bgfx map";
    request.settings = settings;
    request.visibility = [this]() { return this->host->mapViewVisible(); };
    request.retire = [this]() { shutdownBackend(); };
    request.attempting = [this]() { this->startup_step = "bgfx::init()"; };
    request.adopt = [this]() { return adoptInitializedDevice(); };
    return BgfxWindowDevice::start(request);
}

// After a successful bgfx::init() with a renderer this build has shaders for:
// reserves the map's views and default target and creates every GPU part. On
// false the device is shut down again (the caller may try the next renderer).
bool MapBgfxMapView::adoptInitializedDevice()
{
    const bgfx::RendererType::Enum selected = bgfx::getRendererType();
    const BgfxFrameCoordinator::ViewRange views =
        BgfxDeviceManager::shared().frames().reserve(this, kMapBgfxViewCount);
    if (!views.valid())
    {
        qWarning() << "bgfx map could not reserve its rendering views";
        BgfxDeviceManager::shared().shutdown(this);
        return false;
    }
    this->map_view_id = views.at(0);
    this->vehicle_shadow_view_id = views.at(kMapBgfxViewCount - 5);
    this->minimap_view_id = views.at(kMapBgfxViewCount - 4);
    this->occlusion_depth_view_id = views.at(kMapBgfxViewCount - 3);
    this->occlusion_view_id = views.at(kMapBgfxViewCount - 2);
    this->panini_view_id = views.at(kMapBgfxViewCount - 1);
    this->scene_view_id = this->map_view_id;
    bgfx::setViewFrameBuffer(this->minimap_view_id, BGFX_INVALID_HANDLE);
    // Keep the existing native window on bgfx's default swapchain.
    // Secondary-window framebuffer ownership is deliberately separate.
    if (!BgfxDeviceManager::shared().targets().attachDefault(this, this->map_view_id))
    {
        qWarning() << "bgfx map could not attach the default render target";
        BgfxDeviceManager::shared().shutdown(this);
        return false;
    }
    this->globe_surface->setHeatmapBakeFirstView(views.at(1));
    this->initialized = true;
    this->startup_step = "creating shaders and GPU resources";
    // Each part reports what it rejected; name the part here as well.
    // The network's colours (entity data textures) for both views.
    const bool network_ready = this->entity_style.initialize()
        && this->gpu_2d_scene.initialize(mapIconAtlasImage());
    const bool imagery_ready = network_ready && this->imagery_gpu.initialize();
    const bool hud_ready = imagery_ready && this->hud_gpu.initialize()
        && this->overlay_gpu.initialize() && this->label_gpu.initialize()
        && this->overlay_label_gpu.initialize();
    // Without it only the lines on the ground are missing.
    if (hud_ready)
        this->terrain_lines_gpu.initialize(&MapBgfxBackend::loadProgram);
    // The globe is optional: without it (editor, or its GPU setup failed)
    // the 2D map works as before and the HUD offers no 3D.
    this->globe_ready = network_ready && imagery_ready && hud_ready
        && this->globe_offered && this->globe_surface->initialize();
    // The network on the globe: without it the terrain still works.
    this->globe_network_ready = this->globe_ready && this->globe_network.initialize();
    if (!network_ready || !imagery_ready || !hud_ready)
    {
        const bgfx::Caps *caps = bgfx::getCaps();
        qWarning() << "bgfx map shader initialization failed on"
                   << bgfx::getRendererName(selected) << "in"
                   << (!network_ready ? "network" : !imagery_ready ? "imagery" : "HUD")
                   << "- max texture size" << (caps != nullptr ? int(caps->limits.maxTextureSize) : -1)
                   << "RGBA8 caps" << Qt::hex
                   << (caps != nullptr ? int(caps->formats[bgfx::TextureFormat::RGBA8]) : -1);
        releaseGpuResources();
        BgfxDeviceManager::shared().shutdown(this);
        this->initialized = false;
        return false;
    }
    this->startup_step = "running";
    MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::BgfxDeviceStarted);
    qInfo() << "Map Monitor renderer:" << graphicsApiName();
    // bgfx's text overlay covers the HUD; diagnostics only on request.
    bgfx::setDebug(this->debug_overlay_enabled ? BGFX_DEBUG_TEXT : BGFX_DEBUG_NONE);
    synchronizeGeometry();
    // Already in Globe mode (device restart): the camera height resumes,
    // the heatmap is baked again.
    syncGlobeCameraHeight(true);
    syncGlobeHeatmap();
    return true;
}

// --- Host context (Qt Quick scene graph) ----------------------------------------

bool MapBgfxMapView::initializeHostContext(const HostContext &context)
{
    this->initialization_attempted = true;
    if (context.native_context == nullptr)
    {
        fail(QStringLiteral("bgfx map: the host has no native graphics context"));
        return false;
    }
    this->device_busy = false;
    if (!BgfxDeviceManager::shared().prepareFor(this))
    {
        qInfo() << "bgfx map: the device is in use by another visible map; waiting";
        this->device_busy = true;
        return false;
    }
    bgfx::Init settings{};
    settings.limits.maxTransientVbSize = kTransientVertexBytes;
    settings.limits.maxTransientIbSize = kTransientIndexBytes;
    settings.type = context.opengl_es ? bgfx::RendererType::OpenGLES : bgfx::RendererType::OpenGL;
    // bgfx adopts the host's current context: no window handle, no
    // swapchain, no swap (frames are flushed, the host presents).
    settings.platformData.context = context.native_context;
    const QSize pixels = physicalSize();
    settings.swapChain.width = static_cast<uint32_t>(pixels.width());
    settings.swapChain.height = static_cast<uint32_t>(pixels.height());
    settings.reset = BGFX_RESET_NONE;
    this->startup_step = "bgfx::init() in the host context";
    qInfo() << "bgfx map: bgfx::init() in the host's"
            << (context.opengl_es ? "OpenGL ES" : "OpenGL") << "context at" << pixels;
    if (!BgfxDeviceManager::shared().initialize(
            this, settings,
            [this]() { return this->host->mapViewVisible(); },
            [this]() { shutdownBackend(); }))
    {
        fail(QStringLiteral("bgfx could not initialize in the host's graphics context"));
        return false;
    }
    this->last_physical_size = pixels;
    if (!BgfxWindowDevice::acceptRenderer(this, "bgfx map") || !adoptInitializedDevice())
    {
        fail(QStringLiteral("bgfx map GPU resources could not be created in the host's graphics context"));
        return false;
    }
    this->frame_loop_running = true;
    this->presented_valid = false;
    this->frame_pacer.reset();
    this->frame_clock.invalidate();
    this->frame_rate_meter.reset();
    return true;
}

bool MapBgfxMapView::renderHostFrame(const HostContext &context)
{
    if (this->render_target != RenderTarget::HostContext || this->failed
        || !this->host->mapViewVisible())
        return false;
    if (!this->initialized && !initializeHostContext(context))
        return false;
    double elapsed_seconds = 0.0;
    if (this->frame_clock.isValid())
        elapsed_seconds = this->frame_pacer.advance(
            double(this->frame_clock.nsecsElapsed()) * 1e-9, 0.0);
    this->frame_clock.start();
    // The host cleared its framebuffer for this pass: every host frame
    // draws the whole map, never an on-demand skip.
    this->redraw_requested = true;
    const quint64 frames_before = this->frame_count;
    renderFrameAt(elapsed_seconds);
    // Animations, budgeted uploads and terrain follow continue frame by
    // frame; anything else asks again through requestRedraw().
    if (this->initialized && (this->redraw_requested || this->frame_animating
                              || this->terrain_navigation.following()))
        emit hostFrameRequested();
    return this->frame_count != frames_before;
}

void MapBgfxMapView::releaseHostContext()
{
    if (this->render_target != RenderTarget::HostContext)
        return;
    shutdownBackend();
    // A new host context initializes again on the next render pass.
    this->reinitialize_on_surface = false;
    this->initialization_attempted = false;
    this->presented_valid = false;
    this->last_physical_size = QSize();
}

void MapBgfxMapView::renderFrame()
{
    // Desktop timer tick. Measure from the start of the previous tick; with
    // the blocking vsync swap that is one refresh +- dispatch jitter, which
    // the pacer turns into exactly one refresh period.
    //
    // Never present into an unexposed window (minimized, other virtual
    // desktop, fully covered where the platform reports it). With
    // BGFX_RESET_VSYNC the swap can block until the compositor's next frame
    // callback, which a hidden Wayland surface may never receive; that would
    // freeze the GUI thread. The next exposed frame restarts with dt = 0.
#ifndef Q_OS_WASM
    if (this->native_window != nullptr && !this->native_window->isExposed())
    {
        finishGlobeBenchmark(QStringLiteral("map no longer exposed"));
        this->frame_clock.invalidate();
        this->frame_rate_meter.reset();
        this->frame_pacer.reset();
        return;
    }
#endif
    double elapsed_seconds = 0.0;
    if (this->frame_clock.isValid())
    {
        elapsed_seconds = this->frame_pacer.advance(
            double(this->frame_clock.nsecsElapsed()) * 1e-9, refreshPeriodSeconds());
    }
    this->frame_clock.start();
    renderFrameAt(elapsed_seconds);
}

void MapBgfxMapView::renderFrameAt(double elapsed_seconds)
{
    // Counted before any early return: tells a dead frame loop apart from a
    // loop that runs but skips (startupDiagnostics()).
    ++this->frame_callback_count;
    if (!this->initialized || !this->host->mapViewVisible())
    {
        this->terrain_physics.reset();
        finishGlobeBenchmark(QStringLiteral("map no longer visible"));
        return;
    }
    synchronizeGeometry();
    // Advance navigation (keyboard/wheel zoom, keyboard pan) by exactly the
    // time this frame represents, *then* sample the camera. Each presented
    // frame therefore shows one uniform camera step.
    if (this->navigation_frame && elapsed_seconds > 0.0)
        this->navigation_frame(elapsed_seconds);
    if (!this->initialized)
        return;
    // Terrain follow of the globe camera (slice 2): one filter step per frame
    // while it settles; it moves the camera, which presents the frame.
    if (this->terrain_navigation.following())
        syncGlobeCameraHeight(false);
    this->camera_state = this->map_model->cameraViewState();
    const QSize pixels = physicalSize();
    const QSizeF logical = logicalSize();
    // On-demand rendering: present only when something visible changed (the
    // camera, the size, any input of the surface, see requestRedraw()) or
    // while something animates by itself. An idle map then costs this
    // early return per display refresh instead of a full frame: in the
    // browser the map no longer keeps a CPU core busy. The navigation clock
    // above still runs every tick (keyboard pan, inertia, zoom glides move
    // the camera and so present frames).
    const bool camera_moved = !this->presented_valid
        || mapCameraUpdate(this->presented_camera, this->camera_state, 0, 0).camera_changed;
    const bool size_changed = pixels != this->presented_pixels
        || logical != this->presented_logical;
    const bool globe_shown = this->globe_ready && this->camera_state.mode == MapViewMode::Globe;
    const std::optional<MapGlobeEyePose> &walking_pose = this->map_model->globeEyePose();
    if (!globe_shown || panoramaShown() || !walking_pose || !walking_pose->ground_walk)
    {
        finishPlacingPerson(false);
        this->terrain_physics.reset();
        for (MapGlobeVehiclePlacement &vehicle : this->vehicles)
            vehicle.resetEntrances();
    }
    const bool minimap_active = globe_shown && !panoramaShown()
        && walking_pose && walking_pose->ground_walk;
    if (!minimap_active)
    {
        this->minimap_expanded = false;
        this->minimap_progress = 0.0;
        this->minimap_layout_key = 0;
        this->minimap_request_batch = 0;
        this->frame_rate_meter.reset();
    }
    // Only while walking or driving, and not before the camera has arrived there.
    const double panini_target = this->panini_wanted && minimap_active && !this->map_model->globeFlightPose() ? 1.0 : 0.0;
    if (!minimap_active)
        this->panini_share = 0.0;
    else if (this->panini_share != panini_target)
    {
        const double step = std::clamp(elapsed_seconds, 0.0, 0.1) / 0.5;
        this->panini_share += std::clamp(panini_target - this->panini_share, -step, step);
        requestRedraw();
    }
    const double minimap_target = this->minimap_expanded ? 1.0 : 0.0;
    if (minimap_active && this->minimap_progress != minimap_target)
    {
        const double step = std::clamp(elapsed_seconds, 0.0, 0.1) / 0.32;
        this->minimap_progress += std::clamp(minimap_target - this->minimap_progress, -step, step);
        requestRedraw();
    }
    updateGlobeBenchmark(globe_shown);
#if defined(Q_OS_LINUX) && !defined(Q_OS_WASM)
    // The diagnostic animates to prove both swapchains present continuously.
    // In production all views will be demand-driven independently.
    if (this->multi_view_probe_attached && this->multi_view_probe_window != nullptr
        && this->multi_view_probe_window->isExposed())
    {
        const QSize target_pixels(
            std::max(1, qRound(this->multi_view_probe_window->width()
                               * this->multi_view_probe_window->devicePixelRatio())),
            std::max(1, qRound(this->multi_view_probe_window->height()
                               * this->multi_view_probe_window->devicePixelRatio())));
        if (target_pixels != this->multi_view_probe_pixels)
        {
            const bool resized = BgfxDeviceManager::shared().targets().resizeWindow(
                this->multi_view_probe_window,
                captureNativeSurface(this->multi_view_probe_window));
            if (resized)
            {
                this->multi_view_probe_pixels = target_pixels;
                this->multi_view_probe_resize_warning = false;
            }
            else if (!this->multi_view_probe_resize_warning)
            {
                this->multi_view_probe_resize_warning = true;
                qWarning() << "bgfx multi-view probe: resize failed; retaining prior target";
            }
        }
    }
#endif
#if defined(Q_OS_LINUX) && !defined(Q_OS_WASM)
    for (ThreeViewProbe &probe : this->three_view_probes)
    {
        if (!probe.attached || probe.window == nullptr || !probe.window->isExposed())
            continue;
        const QSize desired(std::max(1, qRound(probe.window->width() * probe.window->devicePixelRatio())),
                            std::max(1, qRound(probe.window->height() * probe.window->devicePixelRatio())));
        if (desired != probe.pixels && BgfxDeviceManager::shared().targets().resizeWindow(
                probe.window, captureNativeSurface(probe.window)))
            probe.pixels = desired;
    }
#endif
    const bool animating = !this->ready_reported || this->debug_overlay_enabled
        || this->globe_benchmark.active()
        || (this->host->mapViewHudEnabled() && this->hud.animating()) || this->imagery_uploads_pending
        || (globe_shown && this->globe_pending)
        || (this->distribution_network_visible && this->label_settings.anyEnabled()
            && this->labels_dirty)
        // Overlay text still waiting for glyphs (creation budget per frame).
        || this->overlay_glyphs_deferred
        // A frame left out because nothing moves would look like a slow one.
        || (this->frame_rate_shown && minimap_active);
    this->frame_animating = animating;
#if defined(Q_OS_LINUX) && !defined(Q_OS_WASM)
    const bool probe_animating = (this->multi_view_probe_attached
        && this->multi_view_probe_window != nullptr
        && this->multi_view_probe_window->isExposed())
        || (this->three_view_probes[0].attached && this->three_view_probes[0].window != nullptr
            && this->three_view_probes[0].window->isExposed())
        || (this->three_view_probes[1].attached && this->three_view_probes[1].window != nullptr
            && this->three_view_probes[1].window->isExposed());
#else
    const bool probe_animating = false;
#endif
    if (!this->redraw_requested && !camera_moved && !size_changed && !animating
        && !probe_animating)
        return;
    // Cleared before rendering: whatever asks for a frame from now on
    // (also during this one) gets the next.
    this->redraw_requested = false;
    // Also while the globe is not shown: what has begun comes to an end.
    advanceFigureLoads();
    // Set again by this frame's overlay if its text still lacks glyphs; a
    // frame without an overlay (layer hidden, builder removed) never keeps
    // the map animating for it.
    this->overlay_glyphs_deferred = false;
    // AOWIS_MAP_RENDER_DIAGNOSTICS: counts this frame and its CPU time.
    const MapRenderDiagnostics::Scope frame_timing(MapRenderDiagnostics::Counter::Frame);
    // Reset this client's entire range. The globe can reorder its offscreen
    // bakes below; no stale shadow order survives entering 2D/panorama.
    std::array<bgfx::ViewId,kMapBgfxViewCount> natural_order{};
    for (std::size_t i=0;i<natural_order.size();++i)
        natural_order[i] = bgfx::ViewId(this->map_view_id+i);
    bgfx::setViewOrder(this->map_view_id,kMapBgfxViewCount,natural_order.data());
    bgfx::setViewRect(this->map_view_id, 0, 0,
                      static_cast<uint16_t>(std::min(65535, pixels.width())),
                      static_cast<uint16_t>(std::min(65535, pixels.height())));
    bgfx::setViewClear(this->map_view_id, BGFX_CLEAR_COLOR | BGFX_CLEAR_DEPTH,
                       globe_shown ? MapBgfxGlobeSurface::SpaceColorRgba : 0x16324affu, 1.0f, 0);
    // The repository keeps one request batch: entering a mode requests its
    // own visible tiles again.
    if (this->camera_state.mode != this->presented_view_mode)
    {
        this->presented_view_mode = this->camera_state.mode;
        this->imagery_layout_key = 0;
        this->globe_surface->requestAgain();
    }
    bgfx::setViewMode(this->map_view_id, bgfx::ViewMode::Sequential);
    bgfx::setViewTransform(this->map_view_id, nullptr, nullptr);
    bgfx::touch(this->map_view_id);
    this->network_frame_stats = MapBgfx2dGpu::FrameStats();
    // Cache/terrain selection overlays belong to the active input mode, not
    // to the distribution network layer. In Map Management the latter is
    // hidden, while green/brown selection rectangles must remain visible.
    const MapBgfxLayerVisibility layers = mapBgfxLayerVisibility(
        this->distribution_network_visible, bool(this->overlay_builder),
        bool(this->globe_overlay_builder));
    if (this->camera_state.mode == MapViewMode::TwoD) {
        // Imagery first (opaque), network on top; the view is Sequential.
        renderImagery(logical, camera_moved);
        if (layers.distribution_network)
        {
            // Icon placement comes from the shared QRhi atlas layout. Atlas v
            // runs downwards (uv_rect.top() < bottom()); see appendIcon().
            const MapBgfx2dMesh::IconLookup icon_lookup = [](quint8 entity_code)
            {
                const MapIconAtlasEntry entry = mapIconAtlasEntry(static_cast<InfrastructureEntity>(entity_code));
                MapBgfx2dIconSprite sprite;
                sprite.valid = entry.valid;
                sprite.u0 = float(entry.uv_rect.left());
                sprite.v0 = float(entry.uv_rect.top());
                sprite.u1 = float(entry.uv_rect.right());
                sprite.v1 = float(entry.uv_rect.bottom());
                sprite.half_width_ratio = float(entry.width_ratio * 0.5);
                sprite.half_height_ratio = float(entry.height_ratio * 0.5);
                return sprite;
            };
            bool mesh_ready = false;
            {
                const MapRenderDiagnostics::Scope timing(MapRenderDiagnostics::Counter::Bgfx2dMeshSync);
                mesh_ready = this->gpu_2d_scene.synchronize(this->prepared_2d_scenes.active(), icon_lookup);
            }
            if (!mesh_ready) {
                fail(QStringLiteral("bgfx network vertex-buffer upload failed"));
                return;
            }
            const MapBgfx2d::Camera view = MapBgfx2d::cameraFor(
                this->camera_state.center_lon_deg, this->camera_state.center_lat_deg,
                this->camera_state.continuous_2d_zoom,
                logical.width(), logical.height());
            // Colours: entity data textures, uploaded only when values,
            // visibility, selection or diagnostics changed (never per frame, and
            // never a vertex buffer).
            {
                const MapRenderDiagnostics::Scope timing(MapRenderDiagnostics::Counter::Bgfx2dStyleSync);
                this->entity_style.setIconDefaultFill(this->symbology.icon_default_fill_color);
                synchronizeEntityStyle();
                synchronizeHighlights();
            }
            // Sizes are uniforms from the continuous camera: metre-based widths
            // scale smoothly with the zoom.
            const MapBgfx2dSymbology::Sizes sizes = MapBgfx2dSymbology::sizes(
                this->symbology, this->camera_state.center_lat_deg,
                this->camera_state.continuous_2d_zoom);
            MapBgfx2dGpu::Style style;
            style.link_width_px = sizes.link_width_px;
            style.attachment_width_px = sizes.attachment_width_px;
            style.node_half_px = sizes.node_half_px;
            style.icon_size_px = sizes.icon_size_px;
            style.flow_length_px = this->symbology.show_flow_direction ? sizes.flow_length_px : 0.0;
            style.flow_half_stroke_px = sizes.flow_half_stroke_px;
            style.heatmap_radius_px = sizes.heatmap_radius_px;
            style.heatmap_opacity = sizes.heatmap_opacity;
            style.heatmap_solid_fraction = sizes.heatmap_solid_fraction;
            // Editor full-network move: the network is drawn shifted (camera
            // offset), the imagery underneath is not.
            MapBgfx2d::Camera network_view = view;
            if (!this->network_screen_translation.isNull() && view.world_pixels > 0.0)
            {
                network_view.center.x -= this->network_screen_translation.x() / view.world_pixels;
                network_view.center.y -= this->network_screen_translation.y() / view.world_pixels;
            }
            {
                const MapRenderDiagnostics::Scope timing(MapRenderDiagnostics::Counter::Bgfx2dNetworkDraw);
                this->network_frame_stats = this->gpu_2d_scene.draw(
                    this->map_view_id, network_view, style, this->entity_style);
            }
            if (layers.editor_overlay_2d)
                renderOverlay(logical, view);
            // Labels above the network and the editor's icons, below the HUD.
            renderLabels(logical, network_view, sizes);
        }
        else if (layers.editor_overlay_2d)
        {
            // No network mesh or labels in Map Management, but the editor
            // canvas still draws its green/brown cache-selection overlay.
            const MapBgfx2d::Camera view = MapBgfx2d::cameraFor(
                this->camera_state.center_lon_deg, this->camera_state.center_lat_deg,
                this->camera_state.continuous_2d_zoom,
                logical.width(), logical.height());
            renderOverlay(logical, view);
        }
    }
    else
    {
        // 2D imagery uploads are not pending while the 2D map is not drawn.
        this->imagery_uploads_pending = false;
        if (globe_shown && panoramaShown())
        {
            // Look-around panorama test mode: no map work this frame.
            renderPanorama(logical);
        }
        else if (globe_shown)
        {
            const std::optional<MapPaniniProjection> panini = beginPanini(logical, pixels);
            renderGlobe(logical, camera_moved);
            // Project the selected map/terrain tile lattice independently of
            // the distribution-network visibility, also on the 3D globe.
            if (layers.editor_overlay_3d)
                renderGlobeOverlay(logical * this->scene_widening);
            if (panini)
                this->panini_gpu.draw(this->map_view_id, *panini);
            this->scene_view_id = this->map_view_id;
        }
    }
    // The HUD is submitted last into the Sequential map view: always on top.
    if (this->host->mapViewHudEnabled() && !panoramaShown())
        renderHud(logical, MapBgfx2d::cameraFor(
            this->camera_state.center_lon_deg, this->camera_state.center_lat_deg,
            this->camera_state.continuous_2d_zoom, logical.width(), logical.height()));
    if (minimap_active && !this->hud.walkingMenuOpen())
        renderMinimap(logical, pixels);
    if (this->debug_overlay_enabled && !this->globe_benchmark.active())
        renderDebugOverlay();
    if (this->globe_benchmark_capture)
    {
        // Default swapchain, default bgfx callback writes <path>.tga.
        const QByteArray path = QFile::encodeName(this->globe_benchmark_screenshot);
        bgfx::requestScreenShot(BGFX_INVALID_HANDLE, path.constData());
    }
    bool submitted = false;
    {
        const MapRenderDiagnostics::Scope present_timing(MapRenderDiagnostics::Counter::BgfxPresent);
#if defined(Q_OS_LINUX) && !defined(Q_OS_WASM)
        if (this->three_view_probes[0].attached || this->three_view_probes[1].attached)
        {
            // All currently exposed maps submit their independent camera/view
            // into separate native swapchains in ONE global bgfx frame.
            std::vector<BgfxFrameCoordinator::RenderWork> work;
            work.push_back({this, {}});
            for (int index = 0; index < int(this->three_view_probes.size()); ++index)
            {
                ThreeViewProbe &probe = this->three_view_probes[std::size_t(index)];
                if (probe.attached && probe.window != nullptr && probe.window->isExposed())
                    work.push_back({probe.window, [this, index]() { drawThreeViewProbe(index); }});
            }
            submitted = BgfxDeviceManager::shared().frames().renderAndPresent(work);
        }
        else if (this->multi_view_probe_attached && this->multi_view_probe_window != nullptr)
        {
            // One and only one bgfx::frame() for both independently targeted views.
            // The map has already queued its draws; the probe submits a second
            // clear into the other window's framebuffer before the global frame.
            submitted = BgfxDeviceManager::shared().frames().renderAndPresent({
                {this, {}},
                {this->multi_view_probe_window, [this]() { drawMultiViewProbe(); }}
            });
        }
        else
#endif
        {
            // Host context: execute without a swap; the host presents.
            submitted = this->render_target == RenderTarget::HostContext
                ? BgfxDeviceManager::shared().frames().flush(this)
                : BgfxDeviceManager::shared().frames().present(this);
        }
    }
    if (!submitted)
    {
        fail(QStringLiteral("bgfx frame coordinator rejected the active map view"));
        return;
    }
    ++this->frame_count;
    if (this->frame_rate_shown && minimap_active)
        this->frame_rate_meter.presented(double(this->hud_clock.nsecsElapsed()) * 1e-9);
    MapRenderDiagnostics::reportIfDue();
    this->presented_valid = true;
    this->presented_camera = this->camera_state;
    this->presented_pixels = pixels;
    this->presented_logical = logical;
    if (this->globe_benchmark_capture)
        advanceGlobeBenchmark();
    if (!this->ready_reported) {
        this->ready_reported = true;
        qInfo() << "bgfx map: first frame presented";
        emit signalRendererReady();
#if defined(Q_OS_LINUX) && !defined(Q_OS_WASM)
        if (this->native_window == nullptr)
            return;
        if (qEnvironmentVariableIntValue("AOWIS_BGFX_THREE_VIEW_PROBE") != 0)
            QTimer::singleShot(0, this, [this]() { startThreeViewProbe(); });
        else if (qEnvironmentVariableIntValue("AOWIS_BGFX_TWO_VIEW_PROBE") != 0)
            QTimer::singleShot(0, this, [this]() { startMultiViewProbe(); });
#endif
    }
}


// Developer-only native-window sweep. Keep the captured pose in place, rather
// than reconstructing it via camera setters (which clamp/re-anchor the rig).
// Navigation remains usable: any camera/scene change invalidates the sweep.
bool MapBgfxMapView::globeBenchmarkInputScope(QObject *receiver) const
{
#if defined(Q_OS_WASM) || defined(Q_OS_ANDROID) || defined(Q_OS_IOS)
    Q_UNUSED(receiver)
    return false;
#else
    if (!this->initialized || !this->globe_ready || !this->host->mapViewVisible()
        || this->map_model->viewMode() != MapViewMode::Globe
        || this->native_window == nullptr
        || qEnvironmentVariableIntValue("AOWIS_GLOBE_BENCHMARK") != 1
        || QGuiApplication::applicationState() != Qt::ApplicationActive)
        return false;
    QWindow *focus = QGuiApplication::focusWindow();
    if (focus == nullptr)
        return false;
    QWindow *(*const topLevel)(QWindow *) = [](QWindow *window) {
        while (window->parent() != nullptr)
            window = window->parent();
        return window;
    };
    if (topLevel(focus) != topLevel(this->native_window))
        return false;
    if (receiver == this->native_window)
        return true;
    // Don't take the letter B from a text field, including a Qt Quick
    // input item. Query through Qt Gui, not a dependency on Qt Widgets.
    if (QObject *object = QGuiApplication::focusObject())
    {
        QInputMethodQueryEvent query(Qt::ImEnabled);
        QCoreApplication::sendEvent(object, &query);
        if (query.value(Qt::ImEnabled).toBool())
            return false;
    }
    return true;
#endif
}

bool MapBgfxMapView::isGlobeBenchmarkKey(const QKeyEvent *event) const
{
#if defined(Q_OS_WASM) || defined(Q_OS_ANDROID) || defined(Q_OS_IOS)
    Q_UNUSED(event)
    return false;
#else
    // No modifier: Ctrl and other modifiers can themselves activate camera
    // navigation before the shortcut's letter reaches this handler.
    return event && event->key() == Qt::Key_B && event->modifiers() == Qt::NoModifier
        && this->initialized && this->render_target == RenderTarget::NativeWindow
        && qEnvironmentVariableIntValue("AOWIS_GLOBE_BENCHMARK") == 1;
#endif
}

bool MapBgfxMapView::handleGlobeBenchmarkKey(QKeyEvent *event)
{
#if defined(Q_OS_WASM) || defined(Q_OS_ANDROID) || defined(Q_OS_IOS)
    Q_UNUSED(event)
    return false;
#else
    if (!isGlobeBenchmarkKey(event))
        return false;
    if (event->isAutoRepeat())
        return true;
    qInfo() << "Globe benchmark: B pressed;"
            << (this->globe_benchmark.active() ? "cancel" : "start");
    if (this->globe_benchmark.active())
    {
        finishGlobeBenchmark(QStringLiteral("cancelled by user"));
        return true;
    }
    if (!MapRenderDiagnostics::enabled() || !this->initialized || !this->globe_ready
        || this->render_target != RenderTarget::NativeWindow || panoramaShown()
        || this->map_model->viewMode() != MapViewMode::Globe
        || !mapTilesVisible() || terrainWireframeVisible()
        || !this->globe_surface->preparation().terrainLevels().enabled()
        || BgfxDeviceManager::shared().secondaryClientCount() != 0
        || qEnvironmentVariableIntValue("AOWIS_BGFX_TWO_VIEW_PROBE") != 0
        || qEnvironmentVariableIntValue("AOWIS_BGFX_THREE_VIEW_PROBE") != 0)
    {
        qWarning() << "Globe benchmark: requires diagnostics, a ready native 3D map"
                      " with DEM and imagery, wireframe off, no other bgfx clients or probes";
        this->globe_benchmark_notice_title = tr("Terrain benchmark not started");
        this->globe_benchmark_notice_detail = tr("Requires native 3D, diagnostics, DEM and imagery; see log");
        requestRedraw();
        return true;
    }
    const QString dir = QDir::home().filePath(QStringLiteral("aowis-horizon-benchmark-%1")
        .arg(QDateTime::currentDateTimeUtc().toString(QStringLiteral("yyyyMMdd-HHmmss-zzz"))));
    if (QDir(dir).exists() || !QDir().mkpath(dir))
    {
        qWarning() << "Globe benchmark: cannot create unique directory" << dir;
        this->globe_benchmark_notice_title = tr("Terrain benchmark not started");
        this->globe_benchmark_notice_detail = tr("Could not create report directory; see log");
        requestRedraw();
        return true;
    }
    if (this->navigation_cancel)
        this->navigation_cancel();
    this->hud.closePopup();
    this->globe_benchmark_dir = dir;
    this->globe_benchmark_notice_title.clear();
    this->globe_benchmark_notice_detail.clear();
    this->globe_benchmark_camera = this->map_model->cameraViewState();
    this->globe_benchmark_scene = globeBenchmarkScene();
    this->globe_benchmark_clock.start();
    const QByteArray mode = qgetenv("AOWIS_GLOBE_BENCHMARK_MODE");
    using Mode = MapGlobeBenchmarkSequence::Mode;
    this->globe_benchmark.start(0, mode == "combined" ? Mode::Combined
        : mode == "sse" ? Mode::TerrainError : Mode::Floor);
    this->globe_benchmark_capture = false;
    this->globe_benchmark_start = QJsonObject{};
    this->globe_benchmark_surface_revision = this->globe_surface->surfaceRevision();
    this->globe_benchmark_uploads = MapRenderDiagnostics::value(MapRenderDiagnostics::Counter::TileGlobeUpload);
    this->globe_benchmark_case_start = MapRenderDiagnostics::snapshot();
    this->globe_surface->setBenchmarkForeshortening(this->globe_benchmark.floor());
    this->globe_surface->setBenchmarkTerrainError(this->globe_benchmark.errorThreshold());
    if (this->globe_benchmark.combinedMode())
        this->globe_surface->setBenchmarkAdaptiveCap(this->globe_benchmark.adaptiveCap());
    // Continuous frames are driven separately below, without drawing debug text.
    bgfx::setDebug(BGFX_DEBUG_PROFILER);
    qInfo().noquote() << "Globe benchmark: output" << dir
        << "-- do not move camera or change settings; B cancels";
    qInfo() << "Globe benchmark: warming floor" << this->globe_benchmark.floor()
            << "terrain error threshold px" << this->globe_benchmark.errorThreshold();
    requestRedraw();
    return true;
#endif
}

QJsonObject MapBgfxMapView::globeBenchmarkScene() const
{
    const MapCameraViewState camera = this->map_model->cameraViewState();
    const MapGlobeTerrainLevels &levels = this->globe_surface->preparation().terrainLevels();
    const QSize pixels = physicalSize();
    const QSizeF logical = logicalSize();
    QJsonObject scene{
        {"longitude_deg", camera.center_lon_deg}, {"latitude_deg", camera.center_lat_deg},
        {"yaw_deg", camera.globe_yaw_deg}, {"pitch_deg", camera.globe_pitch_deg},
        {"distance_m", camera.globe_distance_m}, {"vertical_offset_m", camera.globe_vertical_offset_m},
        {"collision_lift_m", camera.globe_collision_lift_m},
        {"fov_deg", this->map_model->globeFieldOfViewDeg()},
        {"vertical_exaggeration", this->map_model->view3dVerticalExaggeration()},
        {"network_ground_offset_m", this->map_model->view3dNetworkGroundOffsetM()},
        {"pixel_width", pixels.width()}, {"pixel_height", pixels.height()},
        {"logical_width", logical.width()}, {"logical_height", logical.height()},
        {"imagery_provider", this->map_model->providerId()},
        {"imagery_source_z14", this->map_model->tileSourcePath(14)},
        {"terrain_dataset", levels.dataset}, {"terrain_min_zoom", levels.minimum_zoom},
        {"terrain_max_zoom", levels.maximum_zoom}, {"terrain_reduction", levels.detail_reduction},
        {"terrain_native_min_zoom", levels.native_minimum_zoom},
        {"adaptive_terrain_tolerance_m", mapGlobeAdaptiveTerrainToleranceM()},
        {"adaptive_terrain_policy", QStringLiteral("screen-space-cap")},
        {"hillshade", terrainHillshadeVisible()}, {"map_visible", mapTilesVisible()},
        {"wireframe", terrainWireframeVisible()},
        {"network_visible", this->distribution_network_visible},
        {"background_opacity", double(this->background_opacity)},
        {"swap_chain_flags", double(this->last_swap_chain_flags)},
        {"renderer", graphicsApiName()}
    };
    if (const std::optional<MapGlobeEyePose> &pose = this->map_model->globeViewPose(); pose)
    {
        scene.insert("eye_ecef", QJsonArray{pose->eye.x, pose->eye.y, pose->eye.z});
        scene.insert("eye_orientation", QJsonArray{double(pose->orientation.scalar()),
            double(pose->orientation.x()), double(pose->orientation.y()), double(pose->orientation.z())});
        scene.insert("eye_magnification", pose->magnification);
    }
    return scene;
}

void MapBgfxMapView::updateGlobeBenchmark(bool globe_shown)
{
    if (!this->globe_benchmark.active())
        return;
    if (!globe_shown || panoramaShown()
        || BgfxDeviceManager::shared().secondaryClientCount() != 0
        || mapCameraUpdate(this->globe_benchmark_camera, this->camera_state, 0, 0).camera_changed
        || globeBenchmarkScene() != this->globe_benchmark_scene)
    {
        finishGlobeBenchmark(QStringLiteral("camera, viewport or scene changed"));
        return;
    }
    using Counter = MapRenderDiagnostics::Counter;
    const quint64 revision = this->globe_surface->surfaceRevision();
    const quint64 uploads = MapRenderDiagnostics::value(Counter::TileGlobeUpload);
    // The last frame's mesh work, local outstanding requests and no recent
    // geometry/imagery changes. Failed or permanently absent data may still
    // be quiet: own-DEM counts remain in the report for qualification.
    const bool quiet = !this->globe_pending && this->imagery_quad_count > 0
        && (!this->tile_repository || !this->tile_repository->hasPendingTileRequests())
        && (!this->terrain_repository || !this->terrain_repository->hasPendingTileRequests())
        && std::all_of(std::begin(this->hud_download_activity), std::end(this->hud_download_activity),
                       [](int n) { return n == 0; })
        && revision == this->globe_benchmark_surface_revision
        && uploads == this->globe_benchmark_uploads;
    this->globe_benchmark_surface_revision = revision;
    this->globe_benchmark_uploads = uploads;
    // Stats refer to a completed bgfx frame, possibly delayed by the backend.
    // Ignore unavailable timers and repeated timestamps; never treat wall
    // time as GPU time. Warmup separates successive variants' query results.
    if (quiet && this->globe_benchmark.measuring())
    {
        const bgfx::Stats *stats = bgfx::getStats();
        if (stats && stats->gpuTimerFreq > 0 && stats->gpuTimeEnd > stats->gpuTimeBegin
            && (stats->gpuTimeBegin != this->globe_benchmark_gpu_begin
                || stats->gpuTimeEnd != this->globe_benchmark_gpu_end))
        {
            this->globe_benchmark_gpu_begin = stats->gpuTimeBegin;
            this->globe_benchmark_gpu_end = stats->gpuTimeEnd;
            this->globe_benchmark_gpu_ms += 1000.0 * double(stats->gpuTimeEnd - stats->gpuTimeBegin)
                / double(stats->gpuTimerFreq);
            ++this->globe_benchmark_gpu_samples;
        }
    }
    const bool was_measuring = this->globe_benchmark.measuring();
    const MapGlobeBenchmarkSequence::Action action = this->globe_benchmark.update(this->globe_benchmark_clock.elapsed(), quiet);
    using Action = MapGlobeBenchmarkSequence::Action;
    if (action == Action::Timeout)
    {
        finishGlobeBenchmark(QStringLiteral("timed out waiting for stable data"));
        return;
    }
    if (was_measuring && !quiet)
        qInfo() << "Globe benchmark: data changed; restarting quiet window";
    if (action == Action::BeginMeasurement)
    {
        this->globe_benchmark_start = MapRenderDiagnostics::snapshot();
        this->globe_benchmark_gpu_samples = 0;
        this->globe_benchmark_gpu_ms = 0.0;
        const bgfx::Stats *stats = bgfx::getStats();
        this->globe_benchmark_gpu_begin = stats ? stats->gpuTimeBegin : -1;
        this->globe_benchmark_gpu_end = stats ? stats->gpuTimeEnd : -1;
        qInfo() << "Globe benchmark: measuring floor" << this->globe_benchmark.floor()
                << "terrain error threshold px" << this->globe_benchmark.errorThreshold();
    }
    if (action != Action::FinishMeasurement)
        return;
    static const char *names[] = {"0125", "0250", "0500", "1000"};
    static const char *error_names[] = {"sse-off", "sse-8", "sse-4", "sse-2"};
    const bool error_mode = this->globe_benchmark.errorMode();
    const bool combined_mode = this->globe_benchmark.combinedMode();
    const char *case_name = combined_mode ? this->globe_benchmark.combinedName()
        : (error_mode ? error_names : names)[this->globe_benchmark.index()];
    const QString stem = QDir(this->globe_benchmark_dir).filePath(QString::fromLatin1(case_name));
    const QJsonObject result{
        {"kind", combined_mode ? "aowis_globe_combined_case"
            : error_mode ? "aowis_globe_terrain_error_case" : "aowis_globe_horizon_case"},
        {"case", QString::fromLatin1(case_name)},
        {"adaptive_cap_m", combined_mode ? this->globe_benchmark.adaptiveCap()
                                        : mapGlobeAdaptiveTerrainToleranceM()},
        {"case_start", this->globe_benchmark_case_start},
        {"floor", this->globe_benchmark.floor()},
        {"error_threshold_px", this->globe_benchmark.errorThreshold()},
        {"terrain_error_policy", QStringLiteral("priority-v2-independent-imagery")},
        {"scene", this->globe_benchmark_scene}, {"start", this->globe_benchmark_start},
        {"end", MapRenderDiagnostics::snapshot()},
        {"gpu_samples", double(this->globe_benchmark_gpu_samples)},
        {"gpu_total_ms", this->globe_benchmark_gpu_ms},
        {"screenshot", stem + QStringLiteral(".tga")}
    };
    QSaveFile file(stem + QStringLiteral(".json"));
    const QByteArray data = QJsonDocument(result).toJson(QJsonDocument::Indented);
    if (!file.open(QIODevice::WriteOnly) || file.write(data) != data.size() || !file.commit())
    {
        finishGlobeBenchmark(QStringLiteral("could not save case report"));
        return;
    }
    this->globe_benchmark_screenshot = stem;
    this->globe_benchmark_capture = true;
}

void MapBgfxMapView::advanceGlobeBenchmark()
{
    this->globe_benchmark_capture = false;
    qInfo() << "Globe benchmark: case saved; screenshot requested at"
            << this->globe_benchmark_screenshot + QStringLiteral(".tga");
    if (!this->globe_benchmark.advance(this->globe_benchmark_clock.elapsed()))
    {
        finishGlobeBenchmark(QStringLiteral("complete"));
        return;
    }
    this->globe_benchmark_case_start = MapRenderDiagnostics::snapshot();
    this->globe_surface->setBenchmarkForeshortening(this->globe_benchmark.floor());
    this->globe_surface->setBenchmarkTerrainError(this->globe_benchmark.errorThreshold());
    if (this->globe_benchmark.combinedMode())
        this->globe_surface->setBenchmarkAdaptiveCap(this->globe_benchmark.adaptiveCap());
    qInfo() << "Globe benchmark: warming floor" << this->globe_benchmark.floor()
            << "terrain error threshold px" << this->globe_benchmark.errorThreshold();
    requestRedraw();
}

void MapBgfxMapView::finishGlobeBenchmark(const QString &reason)
{
    if (this->globe_benchmark_dir.isEmpty())
        return;
    const bool complete = reason == QStringLiteral("complete");
    this->globe_benchmark_notice_title = complete
        ? tr("Terrain benchmark complete · 4 / 4") : tr("Terrain benchmark stopped");
    this->globe_benchmark_notice_detail = complete
        ? tr("Reports saved · B: run again") : tr("%1 · B: run again").arg(reason);
    this->globe_benchmark.stop();
    this->globe_benchmark_capture = false;
    this->globe_surface->setBenchmarkForeshortening(std::nullopt);
    this->globe_surface->setBenchmarkTerrainError(std::nullopt);
    this->globe_surface->setBenchmarkAdaptiveCap(std::nullopt);
    if (this->initialized)
        bgfx::setDebug(this->debug_overlay_enabled ? BGFX_DEBUG_TEXT : BGFX_DEBUG_NONE);
    qInfo().noquote() << "Globe benchmark:" << reason << "-- reports:" << this->globe_benchmark_dir;
    this->globe_benchmark_dir.clear();
    requestRedraw();
    // Restore ordinary terrain following after the fixed-pose sweep.
    QTimer::singleShot(0, this, [this]() {
        if (this->initialized && !this->failed && !this->globe_benchmark.active())
            syncGlobeCameraHeight(true);
    });
}

// AOWIS_BGFX_DEBUG=1: bgfx's text overlay with renderer statistics (it would
// cover the HUD, so it is off by default).
void MapBgfxMapView::renderDebugOverlay()
{
    bgfx::dbgTextClear();
    bgfx::dbgTextPrintf(2, 2, 0x0f, "AOWIS bgfx map");
    bgfx::dbgTextPrintf(2, 4, 0x0e, "2D network, imagery, heatmap, picking, HUD active");
    bgfx::dbgTextPrintf(2, 6, 0x0f, "Camera lon %.5f lat %.5f",
                        this->camera_state.center_lon_deg, this->camera_state.center_lat_deg);
    if (this->camera_state.mode == MapViewMode::TwoD)
        bgfx::dbgTextPrintf(2, 8, 0x0f, "Continuous zoom %.4f", this->camera_state.continuous_2d_zoom);
    else
        bgfx::dbgTextPrintf(2, 8, 0x0f, "Globe distance %.2f m", this->camera_state.globe_distance_m);
    // Nodes include demand points (snapshot nodes of entity DemandPoint).
    bgfx::dbgTextPrintf(2, 10, 0x0f, "Links %lld (%lld segments) Nodes %lld Attachments %lld",
                        static_cast<long long>(this->prepared_2d_scenes.active().linkPolylines().size()),
                        static_cast<long long>(this->prepared_2d_scenes.active().linkSegmentCount()),
                        static_cast<long long>(this->prepared_2d_scenes.active().networkNodes().size()),
                        static_cast<long long>(this->prepared_2d_scenes.active().attachments().size()));
    bgfx::dbgTextPrintf(2, 11, 0x0f,
                        "Preparations %llu GPU uploads %llu (%llu bytes) Frames %llu",
                        static_cast<unsigned long long>(this->prepared_2d_scenes.active().preparationCount()),
                        static_cast<unsigned long long>(this->gpu_2d_scene.uploadCount()),
                        static_cast<unsigned long long>(this->gpu_2d_scene.uploadedBytes()),
                        static_cast<unsigned long long>(this->frame_count));
    bgfx::dbgTextPrintf(2, 14, 0x0f, "Entity data uploads %llu (%llu bytes), flow chevrons %lld",
                        static_cast<unsigned long long>(this->entity_style.textureUploadCount()),
                        static_cast<unsigned long long>(this->entity_style.textureUploadBytes()),
                        static_cast<long long>(this->gpu_2d_scene.chevronCount()));
    bgfx::dbgTextPrintf(2, 13, 0x0f, "Network chunks %d/%d drawn, %d draw calls",
                        this->network_frame_stats.chunks_drawn,
                        this->network_frame_stats.chunks_total,
                        this->network_frame_stats.draw_calls);
    bgfx::dbgTextPrintf(2, 12, 0x0f,
                        "Imagery z%d quads %d draw calls %d tiles %d uploads %llu",
                        this->imagery_zoom, this->imagery_quad_count,
                        this->imagery_gpu.drawCallCount(), this->imagery_gpu.textureCount(),
                        static_cast<unsigned long long>(this->imagery_gpu.uploadCount()));
    const MapGlobeChaseDiagnostics &chase = this->terrain_physics.chaseDiagnostics();
    if (chase.mode != MapGlobeChaseMode::Inactive)
    {
        bgfx::dbgTextPrintf(2, 16, 0x0e, "SHERP camera: %s | physics coverage %s",
            mapGlobeChaseModeName(chase.mode), chase.coverage_ready ? "ready" : "incomplete");
        if (chase.minimum_distance_m > 0.0)
        {
            bgfx::dbgTextPrintf(2, 17, 0x0f, "Distance m: requested %.2f limit %.2f actual %.2f min %.2f",
                chase.requested_distance_m,chase.radial_limit_m,chase.published_distance_m,chase.minimum_distance_m);
            if (chase.mode == MapGlobeChaseMode::SeatFallback)
                bgfx::dbgTextPrintf(2, 18, 0x0f, "Orbit deg: requested %.1f, no exterior orbit",
                    chase.requested_orbit_deg);
            else
                bgfx::dbgTextPrintf(2, 18, 0x0f, "Orbit deg: requested %.1f actual %.1f emergency yaw %.1f",
                    chase.requested_orbit_deg,chase.published_orbit_deg,chase.emergency_yaw_deg);
            bgfx::dbgTextPrintf(2, 19, 0x0f, "Transition: %s%s",
                mapGlobeChaseTransitionName(chase.transition),
                chase.sweep_unknown_terrain ? " (unknown terrain)" : "");
            bgfx::dbgTextPrintf(2, 20, 0x0f, "Casts: radial %u sweep %u hits %u | samples %u unknown %u",
                chase.radial_casts,chase.sweep_casts,chase.physics_hits,chase.terrain_samples,chase.unknown_samples);
        }
    }
}

QString MapBgfxMapView::startupDiagnostics() const
{
    QString stage;
    if (this->failed)
        stage = QStringLiteral("failed");
    else if (!this->initialization_attempted)
        stage = this->host->mapViewVisible() ? QStringLiteral("not initialized yet (waiting for the event loop)")
                            : QStringLiteral("not initialized: map surface not visible");
    else if (!this->initialized)
        stage = QStringLiteral("initialization did not complete (stuck in: %1)")
                    .arg(QString::fromLatin1(this->startup_step));
    else if (!this->frame_loop_running)
        stage = QStringLiteral("initialized, frame loop not running");
    else if (this->frame_count == 0)
        stage = QStringLiteral("initialized, no frame presented yet");
    else
        stage = QStringLiteral("presenting frames");
    const QSize pixels = physicalSize();
    return QStringLiteral("%1; visible %2, size %3x%4 px, frame callbacks %5, frames %6")
        .arg(stage)
        .arg(this->host->mapViewVisible() ? QStringLiteral("yes") : QStringLiteral("no"))
        .arg(pixels.width())
        .arg(pixels.height())
        .arg(this->frame_callback_count)
        .arg(this->frame_count)
#ifdef Q_OS_WASM
        // A JavaScript exception thrown inside bgfx/Emscripten code unwinds
        // the Qt callback silently; the page recorded it.
        + []()
        {
            QByteArray buffer(512, '\0');
            const int length = aowisLastBrowserError(buffer.data(), int(buffer.size()));
            const QString error = QString::fromUtf8(buffer.constData(), std::max(0, length));
            return error.isEmpty() ? QString()
                                   : QStringLiteral("\nlast browser error: %1").arg(error);
        }()
#endif
        ;
}

void MapBgfxMapView::fail(const QString &reason)
{
    this->failed = true;
    finishGlobeBenchmark(QStringLiteral("renderer failure"));
    stopFrameLoop();
#if defined(Q_OS_LINUX) && !defined(Q_OS_WASM)
    stopThreeViewProbe();
    stopMultiViewProbe();
#endif
    if (this->initialized) {
        if (!BgfxDeviceManager::shared().retireClients(this))
        {
            qWarning() << "bgfx map: renderer failure cannot retire secondary GPU clients";
            emit signalRendererFailed(reason);
            return;
        }
        releaseGpuResources();
        BgfxDeviceManager::shared().shutdown(this);
        MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::BgfxDeviceStopped);
        this->initialized = false;
    }
    qWarning().noquote() << reason;
    emit signalRendererFailed(reason);
}

void MapBgfxMapView::setTileRepository(MapTileRepository *tile_repository)
{
    requestRedraw();
    if (this->tile_repository == tile_repository)
        return;
    if (this->tile_repository != nullptr)
        QObject::disconnect(this->tile_repository, nullptr, this, nullptr);
    this->tile_repository = tile_repository;
    this->imagery_layout_key = 0;
    this->imagery_requests_dirty = true;
    this->globe_surface->setTileRepository(tile_repository);
    if (this->tile_repository == nullptr)
        return;
    // A failed tile becoming retryable needs a fresh request; an arriving
    // tile needs nothing (the next frame finds it in the repository cache).
    connect(this->tile_repository, &MapTileRepository::signalTileRetryReady, this,
            [this](const QString &)
    {
        this->imagery_requests_dirty = true;
        this->globe_surface->requestAgain();
        requestRedraw();
    });
    // On-demand rendering: an arriving tile is drawn by the next frame.
    connect(this->tile_repository, &MapTileRepository::signalTileAvailable, this,
            [this](const QString &) { requestRedraw(); });
    connect(this->tile_repository, &MapTileRepository::signalTilesDeleted, this, [this]()
    {
        if (this->initialized)
            this->imagery_gpu.clearTextures();
        this->imagery_requests_dirty = true;
        this->globe_surface->requestAgain();
        requestRedraw();
    });
}

void MapBgfxMapView::setBackgroundOpacity(int opacity)
{
    requestRedraw();
    this->background_opacity = qBound(0, opacity, 100);
}

void MapBgfxMapView::renderMinimap(const QSizeF &logical, const QSize &pixels)
{
    if (logical.width() < 80.0 || logical.height() < 100.0)
        return;
    // A separate view on the existing swapchain, after the main globe and HUD.
    // No additional native window, device or bgfx::frame() is needed.
    const double t = this->minimap_progress;
    const double eased = t * t * (3.0 - 2.0 * t);
    const double small = std::min({240.0, logical.width() * 0.32, logical.height() * 0.36});
    const double large = std::min(logical.width() * 0.78, logical.height() * 0.78);
    const double side = small + (large - small) * eased;
    // Keep the bottom-left corner anchored throughout the size animation.
    const double x = 16.0;
    const double y = logical.height() - side - 16.0;
    const double sx = pixels.width() / logical.width();
    const double sy = pixels.height() / logical.height();
    const bgfx::ViewId view = this->minimap_view_id;
    bgfx::setViewRect(view, uint16_t(qRound(x * sx)), uint16_t(qRound(y * sy)),
        uint16_t(std::max(1, qRound(side * sx))), uint16_t(std::max(1, qRound(side * sy))));
    bgfx::setViewMode(view, bgfx::ViewMode::Sequential);
    bgfx::setViewTransform(view, nullptr, nullptr);
    // Draw an opaque background as geometry rather than clearing the shared
    // framebuffer (some backends clear outside the viewport).
    bgfx::setViewClear(view, BGFX_CLEAR_NONE);
    MapBgfxHudCanvas background;
    background.setWhiteTexel(this->hud_text_cache.whiteU(), this->hud_text_cache.whiteV());
    background.fillRect({0, 0, side, side}, 0xff16324a);
    this->hud_gpu.draw(view, background, QSizeF(side, side));

    double lon = this->camera_state.center_lon_deg;
    double lat = this->camera_state.center_lat_deg;
    QVector3D forward = this->map_model->globeEyePose()->orientation.rotatedVector(QVector3D(0, 0, -1));
    // In chase mode the eye is behind the vehicle: use its physical centre
    // and heading, not the orbit camera's position or viewing direction.
    for (const MapGlobeVehiclePlacement &vehicle : this->vehicles)
    {
        if (vehicle.id != this->terrain_physics.occupiedVehicleId())
            continue;
        if (vehicle.physical_state)
        {
            const aowis::physics::BodyState &state = *vehicle.physical_state;
            const GeoWgs84Ellipsoid::EcefPositionD center{state.center.x, state.center.y, state.center.z};
            GeoWgs84Ellipsoid::ecefToGeodetic(center, &lon, &lat);
            forward = QVector3D(-state.axisZ.x, -state.axisZ.y, -state.axisZ.z);
        }
        break;
    }
    // Constant ground scale while expanding: the large map reveals more area.
    const double zoom = std::clamp(std::log2(156543.033928 *
        std::max(0.01, std::cos(lat * MapBgfx2d::DegreesToRadians)) / 0.8),
        double(MapModel::MinZoom), double(MapModel::MaxZoom));
    const MapBgfx2d::Camera camera = MapBgfx2d::cameraFor(lon, lat, zoom, side, side);
    MapBgfx2dImagery::Camera imagery;
    imagery.center_x = camera.center.x;
    imagery.center_y = camera.center.y;
    imagery.zoom = zoom;
    imagery.viewport_width = side;
    imagery.viewport_height = side;
    const MapBgfx2dImagery::Availability resident = [this](const MapBgfx2dImagery::TileId &tile)
    { return this->imagery_gpu.hasTexture(tile); };
    MapBgfx2dImagery::Layout layout = MapBgfx2dImagery::buildLayout(imagery, MapModel::MinZoom,
        this->map_model->imageryMaximumZoom(), resident);
    this->imagery_gpu.markUsed(layout);
    if (this->tile_repository && !this->map_model->tileSourcePath(layout.imagery_zoom).isEmpty())
    {
        const QString source = this->map_model->tileCachePrefix(layout.imagery_zoom);
        if (!this->minimap_request_batch || this->minimap_layout_key != layout.layout_key
            || this->minimap_source != source)
        {
            this->minimap_layout_key = layout.layout_key;
            this->minimap_source = source;
            this->minimap_request_batch = this->tile_repository->beginTileRequestBatch(
                &this->minimap_view_id, QStringLiteral("minimap|%1|%2").arg(source).arg(layout.layout_key));
        }
        int uploads = 0;
        for (const MapBgfx2dImagery::Request &request : layout.requests)
        {
            const QString key = this->map_model->tileCacheKey(request.tile.x, request.tile.y, request.tile.zoom);
            const QImage *image = this->tile_repository->tile(key);
            if (image)
            {
                if (uploads < 3 && this->imagery_gpu.uploadTexture(request.tile, *image))
                    ++uploads;
                else if (uploads >= 3)
                    requestRedraw();
            }
            else
                this->tile_repository->requestTile(this->map_model->tileEndpoint(
                    request.tile.x, request.tile.y, request.tile.zoom), key,
                    request.tile.x, request.tile.y, request.priority, this->minimap_request_batch);
        }
        if (uploads)
            layout = MapBgfx2dImagery::buildLayout(imagery, MapModel::MinZoom,
                this->map_model->imageryMaximumZoom(), resident);
    }
    this->imagery_gpu.markUsed(layout);
    // The imagery shader mixes tiles towards the background by this factor.
    // Zero preserves the selected provider imagery at full visibility.
    this->imagery_gpu.draw(view, layout, side, side, QColor(22, 50, 74), 0.0);

    MapBgfxHudCanvas overlay;
    overlay.setWhiteTexel(this->hud_text_cache.whiteU(), this->hud_text_cache.whiteV());
    overlay.strokeRoundedRect({1, 1, side - 2, side - 2}, 0, 2, 0xffb5c7ce);
    // North-up compass tick and centred player/vehicle heading arrow.
    overlay.line(side * 0.5, 3, side * 0.5, 13, 3, 0xffffffff);
    const GeoWgs84Ellipsoid::LocalFrame frame = GeoWgs84Ellipsoid::localFrameAtGeodetic(lon, lat, 0.0);
    const double heading = std::atan2(QVector3D::dotProduct(forward, frame.east),
                                      QVector3D::dotProduct(forward, frame.north));
    const double cx = side * 0.5, cy = side * 0.5;
    const double dx = std::sin(heading), dy = -std::cos(heading);
    for (double width : {5.0, 2.5})
    {
        const quint32 color = width > 3.0 ? 0xff10202a : 0xff73e8ff;
        overlay.line(cx + dx * 11, cy + dy * 11, cx - dx * 7 - dy * 7, cy - dy * 7 + dx * 7, width, color);
        overlay.line(cx + dx * 11, cy + dy * 11, cx - dx * 7 + dy * 7, cy - dy * 7 - dx * 7, width, color);
    }
    // 50 metre scale bar at the fixed 0.8 m/logical pixel nominal scale.
    const double scale = 50.0 * camera.world_pixels / (40075016.686 *
        std::max(0.01, std::cos(lat * MapBgfx2d::DegreesToRadians)));
    if (scale < side - 20)
    {
        overlay.line(10, side - 10, 10 + scale, side - 10, 3, 0xff10202a);
        overlay.line(10, side - 10, 10 + scale, side - 10, 1, 0xffffffff);
    }
    this->hud_gpu.draw(view, overlay, QSizeF(side, side));
}

void MapBgfxMapView::renderImagery(const QSizeF &logical, bool camera_moving)
{
    const MapRenderDiagnostics::Scope timing(MapRenderDiagnostics::Counter::Bgfx2dImagery);
    this->imagery_quad_count = 0;
    this->imagery_uploads_pending = false;
    const MapBgfx2d::WorldPoint center = MapBgfx2d::worldFromWgs84(
        this->camera_state.center_lon_deg, this->camera_state.center_lat_deg);
    MapBgfx2dImagery::Camera camera;
    camera.center_x = center.x;
    camera.center_y = center.y;
    camera.zoom = this->camera_state.continuous_2d_zoom;
    camera.viewport_width = logical.width();
    camera.viewport_height = logical.height();

    // Only GPU-resident textures count as available for drawing; repository
    // tiles are uploaded below within a per-frame budget, nearest first.
    const MapBgfx2dImagery::Availability resident =
        [this](const MapBgfx2dImagery::TileId &tile) { return this->imagery_gpu.hasTexture(tile); };
    MapBgfx2dImagery::Layout layout = MapBgfx2dImagery::buildLayout(
        camera, MapModel::MinZoom, this->map_model->imageryMaximumZoom(), resident);
    this->imagery_zoom = layout.imagery_zoom;

    if (this->tile_repository != nullptr &&
        !this->map_model->tileSourcePath(layout.imagery_zoom).isEmpty() &&
        !layout.requests.empty())
    {
        if (layout.layout_key != this->imagery_layout_key)
        {
            // New target tile set: a new batch lets the repository drop
            // queued requests that are no longer visible.
            this->imagery_layout_key = layout.layout_key;
            this->imagery_request_batch = this->tile_repository->beginTileRequestBatch(
                this, QStringLiteral("bgfx|%1|%2")
                    .arg(this->map_model->tileCachePrefix(layout.imagery_zoom))
                    .arg(layout.layout_key));
            this->imagery_requests_dirty = true;
        }
        // Uploads take atlas cells from the least recently used tiles: the
        // ones this frame draws are taken as used first.
        this->imagery_gpu.markUsed(layout);
        int uploads = 0;
        const int upload_budget = imageryUploadBudget(false, camera_moving);
        for (const MapBgfx2dImagery::Request &request : layout.requests)
        {
            const QString key = this->map_model->tileCacheKey(
                request.tile.x, request.tile.y, request.tile.zoom);
            const QImage *image = this->tile_repository->tile(key);
            if (image != nullptr)
            {
                // Bounded so a burst of arriving tiles never stalls a frame.
                if (uploads < upload_budget
                    && this->imagery_gpu.uploadTexture(request.tile, *image))
                {
                    ++uploads;
                    MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::Tile2dUpload);
                }
                else if (uploads >= upload_budget)
                {
                    // Over this frame's budget: upload it in the next one.
                    this->imagery_uploads_pending = true;
                }
                continue;
            }
            if (this->imagery_requests_dirty)
            {
                this->tile_repository->requestTile(
                    this->map_model->tileEndpoint(
                        request.tile.x, request.tile.y, request.tile.zoom),
                    key, request.tile.x, request.tile.y, request.priority,
                    this->imagery_request_batch);
            }
        }
        this->imagery_requests_dirty = false;
        if (uploads > 0)
            layout = MapBgfx2dImagery::buildLayout(
                camera, MapModel::MinZoom, this->map_model->imageryMaximumZoom(), resident);
    }

    this->imagery_quad_count = int(layout.quads.size());
    this->imagery_gpu.draw(this->map_view_id, layout, logical.width(), logical.height(),
                           this->host->mapViewPalette().color(QPalette::Window),
                           double(this->background_opacity) / 100.0);
    this->imagery_gpu.endFrame();
}

void MapBgfxMapView::setDistributionNetworkVisible(bool visible)
{
    if (this->distribution_network_visible == visible)
        return;
    this->distribution_network_visible = visible;
    // Do not clear or recreate retained geometry, prepared scene variants,
    // or GPU buffers. Only schedule another presentation frame.
    requestRedraw();
}

void MapBgfxMapView::setSymbology(const MapNetworkRenderSymbology &symbology)
{
    requestRedraw();
    this->symbology = symbology;
    // Values, ranges, palettes: data textures and uniforms, no geometry.
    this->entity_style.setSymbology(this->symbology);
    // New values (time step, metric) and symbol sizes.
    this->labels_dirty = true;
    this->globe_network.setSymbology(globeSymbology());
    syncGlobeHeatmap();
}

void MapBgfxMapView::setVisualControlSettings(const NetworkSymbologySettings &settings)
{
    requestRedraw();
    // Cheap path for slider/toggle and palette changes: sizes, the heatmap
    // radius, opacity and solid centre, the junction and flow-arrow toggles
    // are uniforms, the palettes the palette texture. Values arrive through
    // setSymbology().
    const NetworkSymbologySettings bounded = settings.bounded();
    this->symbology.node_palette = bounded.node_palette;
    this->symbology.node_palette_flipped = bounded.node_palette_flipped;
    this->symbology.link_palette = bounded.link_palette;
    this->symbology.link_palette_flipped = bounded.link_palette_flipped;
    this->symbology.heatmap_palette = bounded.heatmap_palette;
    this->symbology.heatmap_palette_flipped = bounded.heatmap_palette_flipped;
    this->symbology.node_size_unit = bounded.node_size_unit;
    this->symbology.node_size_px = bounded.node_size_px;
    this->symbology.node_size_m = bounded.node_size_m;
    this->symbology.link_thickness_unit = bounded.link_thickness_unit;
    this->symbology.link_thickness_px = bounded.link_thickness_px;
    this->symbology.link_thickness_m = bounded.link_thickness_m;
    this->symbology.show_junctions = bounded.show_junctions;
    this->symbology.icon_size_unit = bounded.icon_size_unit;
    this->symbology.icon_size_px = bounded.icon_size_px;
    this->symbology.icon_size_m = bounded.icon_size_m;
    this->symbology.show_flow_direction = bounded.show_flow_direction;
    this->symbology.flow_direction_size_px = bounded.flow_direction_size_px;
    this->symbology.heatmap_opacity = bounded.heatmap_opacity;
    this->symbology.heatmap_radius_unit = bounded.heatmap_radius_unit;
    this->symbology.heatmap_radius_m = bounded.heatmap_radius_m;
    this->symbology.heatmap_radius_px = bounded.heatmap_radius_px;
    this->symbology.heatmap_solid_center_percent = bounded.heatmap_solid_center_percent;
    this->entity_style.setSymbology(this->symbology);
    // Junction visibility and icon sizes move the labels' symbol boxes.
    this->labels_dirty = true;
    this->globe_network.setSymbology(globeSymbology());
    // Radius and solid centre.
    syncGlobeHeatmap();
}

void MapBgfxMapView::syncGlobeHeatmap()
{
    QVector<MapGlobeHeatmapMarker> markers;
    if (this->globe_ready && this->map_model->viewMode() == MapViewMode::Globe
        && this->symbology.visual_heatmap != VisualHeatmap::None && this->retained_scene.hasSnapshot())
    {
        const NetworkRenderSnapshot &snapshot = this->retained_scene.snapshot();
        const double heat_minimum = this->symbology.ranges.heatmap_minimum;
        const double heat_maximum = this->symbology.ranges.heatmap_maximum;
        markers.reserve(snapshot.nodes.size());
        for (const NetworkRenderNode &node : snapshot.nodes)
        {
            if (this->hidden_entity_uuids.contains(node.uuid) || !std::isfinite(node.coordinate_wgs84.longitude_deg)
                || !std::isfinite(node.coordinate_wgs84.latitude_deg))
                continue;
            MapGlobeHeatmapMarker marker;
            marker.render_id = node.render_id;
            marker.longitude_deg = node.coordinate_wgs84.longitude_deg;
            marker.latitude_deg = node.coordinate_wgs84.latitude_deg;
            const double value = mapNetworkSymbologyValue(this->symbology.heatmap_values, node.render_id);
            marker.active = std::isfinite(value) && std::isfinite(heat_minimum) && std::isfinite(heat_maximum);
            if (marker.active)
            {
                const double fraction = heat_minimum == heat_maximum
                    ? 0.5 : std::clamp((value - heat_minimum) / (heat_maximum - heat_minimum), 0.0, 1.0);
                marker.color = networkSymbologyInterpolatedRampColor(
                    fraction, this->symbology.heatmap_palette, this->symbology.heatmap_palette_flipped);
            }
            markers.append(marker);
        }
        // Stable marker indices across time steps (the scene's stamp layout
        // cache) whatever order the snapshot has.
        std::sort(markers.begin(), markers.end(),
                  [](const MapGlobeHeatmapMarker &first, const MapGlobeHeatmapMarker &second)
        {
            if (first.render_id != second.render_id)
                return first.render_id < second.render_id;
            if (first.longitude_deg != second.longitude_deg)
                return first.longitude_deg < second.longitude_deg;
            return first.latitude_deg < second.latitude_deg;
        });
    }
    double radius_m = 0.0;
    if (!markers.isEmpty())
    {
        if (this->symbology.heatmap_radius_unit != HeatmapRadiusUnit::Pixels)
        {
            // Terrain tiles are real-world sized: metres as they are.
            radius_m = std::max(0.0, double(this->symbology.heatmap_radius_m));
        }
        else
        {
            // Stable on screen at the orbit distance, as the node sizes.
            const double pixel_radius = std::max(1, this->symbology.heatmap_radius_px);
            const double viewport_height = std::max(1, globeViewportSize().height());
            const double reference_depth = std::max(1.0, this->map_model->viewGlobeDistanceM());
            radius_m = 2.0 * pixel_radius * reference_depth
                * std::tan(qDegreesToRadians(MapModel::GlobeFieldOfViewDeg / 2.0)) / viewport_height;
        }
    }
    const double solid_fraction =
        std::clamp(double(this->symbology.heatmap_solid_center_percent) / 100.0, 0.0, 0.9);
    this->globe_surface->setHeatmapOverlay(markers, radius_m, solid_fraction);
    requestRedraw();
}

MapNetworkRenderSymbology MapBgfxMapView::globeSymbology() const
{
    // As the former QRhi monitor: a neutral icon fill
    // on dark windows, a soft pink on light ones (visibility on imagery).
    MapNetworkRenderSymbology themed = this->symbology;
    if (this->globe_flat_entity_icons_enabled)
        themed.show_icons = false;
    // An explicit per-mode icon fill (e.g. Monitor's white demand-point
    // stars) must survive 2D/3D switching. Only the unconfigured/default
    // colour is replaced by the globe's window-theme colour.
    if (themed.icon_default_fill_color != MapNetworkRenderSymbology().icon_default_fill_color)
        return themed;
    const QColor window_color = this->host->mapViewPalette().color(QPalette::Window);
    themed.icon_default_fill_color = networkSymbologyIconDefaultFillColor(window_color);
    const double luminance = 0.2126 * window_color.red() + 0.7152 * window_color.green()
        + 0.0722 * window_color.blue();
    if (luminance >= 128.0)
        themed.icon_default_fill_color = qRgb(244, 174, 194);
    return themed;
}

void MapBgfxMapView::synchronizeEntityStyle()
{
    if (this->entity_classes_dirty && this->retained_scene.hasSnapshot())
    {
        this->entity_style.setEntities(this->retained_scene.snapshot());
        this->entity_classes_dirty = false;
    }
    if (this->entity_state_dirty)
    {
        // uuid states -> entity keys (render ids are only unique per class).
        QSet<quint64> hidden_keys;
        for (const QUuid &uuid : this->hidden_entity_uuids)
        {
            const QHash<QUuid, quint64>::const_iterator found = this->entity_key_by_uuid.constFind(uuid);
            if (found != this->entity_key_by_uuid.cend())
                hidden_keys.insert(found.value());
        }
        quint64 selected_key = 0;
        const QHash<QUuid, quint64>::const_iterator selected =
            this->entity_key_by_uuid.constFind(this->selected_entity_uuid);
        if (!this->selected_entity_uuid.isNull() && selected != this->entity_key_by_uuid.cend()
            && selected.value() == MapBgfx2dScene::entityKey(this->selected_entity_type, quint32(selected.value())))
            selected_key = selected.value();
        QHash<quint64, bool> diagnostics;
        for (QHash<QUuid, InfrastructureEntity>::const_iterator error = this->simulation_error_entities.cbegin();
             error != this->simulation_error_entities.cend(); ++error)
        {
            const QHash<QUuid, quint64>::const_iterator found = this->entity_key_by_uuid.constFind(error.key());
            if (found == this->entity_key_by_uuid.cend()
                || found.value() != MapBgfx2dScene::entityKey(error.value(), quint32(found.value())))
                continue;
            diagnostics.insert(found.value(), this->simulation_stale_entity_uuids.contains(error.key()));
        }
        this->entity_style.setHiddenEntities(hidden_keys);
        this->entity_style.setSelectedEntity(selected_key);
        this->entity_style.setDiagnosticEntities(diagnostics);
        this->entity_state_dirty = false;
    }
    this->entity_style.synchronize();
}

void MapBgfxMapView::setGlobeFlatEntityIconsEnabled(bool enabled)
{
    if (this->globe_flat_entity_icons_enabled == enabled)
        return;
    this->globe_flat_entity_icons_enabled = enabled;
    this->globe_network.setSymbology(globeSymbology());
    requestRedraw();
}

void MapBgfxMapView::setGlobe3dIconsEnabled(bool enabled)
{
    requestRedraw();
    this->globe_network.setUse3dIconModels(enabled);
}

void MapBgfxMapView::setUndergroundMode(MapUndergroundMode mode)
{
    requestRedraw();
    if (this->underground_mode == mode)
        return;
    this->underground_mode = mode;
    this->globe_network.setUndergroundMode(mode);
    if (mode == MapUndergroundMode::XRay)
    {
        this->globe_underground_refresh_requested = true;
        scheduleGlobeUndergroundRefresh();
    }
    else
    {
        this->globe_underground_refresh_requested = false;
        ++this->globe_underground_refresh_generation;
    }
}

void MapBgfxMapView::scheduleGlobeUndergroundRefresh()
{
    if (!this->globe_underground_refresh_requested || !this->globe_network_ready
        || this->underground_mode != MapUndergroundMode::XRay
        || this->map_model->viewMode() != MapViewMode::Globe)
        return;
    const quint64 generation = ++this->globe_underground_refresh_generation;
    QTimer::singleShot(500, this, [this, generation]()
    {
        if (generation != this->globe_underground_refresh_generation
            || !this->globe_underground_refresh_requested || !this->globe_network_ready
            || this->underground_mode != MapUndergroundMode::XRay
            || this->map_model->viewMode() != MapViewMode::Globe)
            return;
        // Terrain meshes still being built: the classification would only
        // be replaced again; wait for the next quiet period.
        if (this->globe_surface->hasPendingTerrainMeshes())
        {
            scheduleGlobeUndergroundRefresh();
            return;
        }
        this->globe_underground_refresh_requested = false;
        if (this->globe_network.refreshUndergroundXRay())
            requestRedraw();
    });
}

// --- Host services ------------------------------------------------------------

void MapBgfxMapView::setNativeSurfaceCapture(NativeSurfaceCapture capture)
{
    this->native_surface_capture = std::move(capture);
}

#ifndef Q_OS_WASM
BgfxNativeSurface MapBgfxMapView::captureNativeSurface(QWindow *window) const
{
    if (!this->native_surface_capture || window == nullptr)
        return BgfxNativeSurface();
    return this->native_surface_capture(window);
}
#endif

void MapBgfxMapView::setTerrainDetailReductionSource(std::function<int()> source)
{
    // The surface preparation and the navigation share one setting.
    this->globe_surface->setTerrainDetailReductionSource(source);
    this->terrain_navigation.setTerrainDetailReductionSource(std::move(source));
    requestRedraw();
}

void MapBgfxMapView::setGlobeModelImages(const QImage &tank_albedo, const QImage &reservoir_albedo)
{
    this->globe_network.setModelImages(tank_albedo, reservoir_albedo);
    requestRedraw();
}

void MapBgfxMapView::setHudImages(const QImage &crosshair, const QImage &fullscreen,
                                  const QImage &fullscreen_exit, const QImage &zoom_in,
                                  const QImage &zoom_out)
{
    this->hud.setImages(crosshair, fullscreen, fullscreen_exit, zoom_in, zoom_out);
    requestRedraw();
}

void MapBgfxMapView::setHudNavigationKeys(const MapBgfxHud::NavigationKeys &keys)
{
    this->hud.setNavigationKeys(keys);
    requestRedraw();
}

void MapBgfxMapView::setHudWalkingKeys(const MapBgfxHud::WalkingKeys &keys)
{
    this->hud.setWalkingKeys(keys);
    requestRedraw();
}

void MapBgfxMapView::setHudInteractionImage(const QImage &image)
{
    this->hud.setInteractionImage(image);
    requestRedraw();
}

void MapBgfxMapView::setHudScaleProvider(MapBgfxHud::ScaleProvider provider)
{
    this->hud.setScaleProvider(std::move(provider));
    requestRedraw();
}

void MapBgfxMapView::setGlobeHudStateProvider(GlobeHudStateProvider provider)
{
    this->globe_hud_state_provider = std::move(provider);
    requestRedraw();
}


bool MapBgfxMapView::addSherpVehicle(double longitude_deg, double latitude_deg, double height_m, double heading_deg)
{
    if (!std::isfinite(longitude_deg) || !std::isfinite(latitude_deg) || !std::isfinite(height_m)
        || !std::isfinite(heading_deg) || longitude_deg < -180.0 || longitude_deg > 180.0
        || latitude_deg < -90.0 || latitude_deg > 90.0
        || this->vehicles.size() >= MaximumVehicles)
        return false;
    this->vehicles.append(MapGlobeVehiclePlacement{this->next_vehicle_id++, longitude_deg,
        latitude_deg, height_m, std::fmod(heading_deg, 360.0)});
    requestRedraw();
    return true;
}

bool MapBgfxMapView::spawnSherpAhead(double distance_m)
{
    return spawnVehicleAhead(MapGlobeVehicleKind::Sherp, distance_m);
}

void MapBgfxMapView::BuggyModel::clear()
{
    this->gpu.clear();
    this->bounds.reset();
    this->upload_attempted = false;
    this->ready = false;
}

bool MapBgfxMapView::spawnVehicleAhead(MapGlobeVehicleKind kind, double distance_m)
{
    if (!this->map_model || this->map_model->viewMode() != MapViewMode::Globe
        || !std::isfinite(distance_m) || distance_m <= 0.0
        || this->vehicles.size() >= MaximumVehicles)
        return false;

    const std::optional<MapGlobeEyePose> &pose = this->map_model->globeEyePose();
    if (!pose || !pose->ground_walk)
        return false;

    const std::optional<MapGlobeVehicleSpawn> spawn = mapGlobeVehicleSpawnAhead(*pose, distance_m + pose->behind_player_m);
    if (!spawn)
        return false;

    CoordinateWGS84 coordinate;
    coordinate.longitude_deg = spawn->longitude_deg;
    coordinate.latitude_deg = spawn->latitude_deg;

    double height_m = 0.0;
    if (!walkingGroundHeightAtCoordinate(coordinate, &height_m, true))
        return false;

    if (kind == MapGlobeVehicleKind::Sherp)
        return addSherpVehicle(coordinate.longitude_deg, coordinate.latitude_deg,
                               height_m, spawn->heading_deg);
    const BuggyModel *const buggy_model = kind == MapGlobeVehicleKind::Buggy ? &this->buggy
        : kind == MapGlobeVehicleKind::DesertBuggy ? &this->desert_buggy : nullptr;
    if ((!buggy_model && kind != MapGlobeVehicleKind::Motorbike)
        || !QFile::exists(buggy_model ? buggy_model->asset_path : QStringLiteral(":/vehicles/motorbike.glb"))
        || (buggy_model ? (buggy_model->upload_attempted && !buggy_model->ready)
                  : (this->motorbike_upload_attempted && !this->motorbike_ready))
        || !std::isfinite(height_m))
        return false;

    MapGlobeVehiclePlacement placement{this->next_vehicle_id++,coordinate.longitude_deg,
        coordinate.latitude_deg,height_m,spawn->heading_deg};
    placement.kind = kind;
    this->vehicles.append(placement);
    requestRedraw();
    return true;
}

bool MapBgfxMapView::setSherpDriveInput(std::uint64_t id, aowis::physics::VehicleDriverInput input)
{
    if (!this->initialized || !this->globe_ready || !this->vehicle_ready
        || !this->globe_network_ready || !this->globe_surface
        || !this->host->mapViewVisible() || panoramaShown()
        || this->map_model->viewMode() != MapViewMode::Globe
        || !this->map_model->globeEyePose() || !this->map_model->globeEyePose()->ground_walk
        || this->globe_surface->preparation().windowDirty())
    {
        parkSherpVehicles();
        return false;
    }
    return this->terrain_physics.setVehicleDriveInput(id, input);
}

void MapBgfxMapView::parkSherpVehicles()
{
    this->terrain_physics.parkVehicles();
}

void MapBgfxMapView::updateInteraction(const MapGlobeWalking &walking)
{
    const std::span<const MapGlobeVehiclePlacement> placements(this->vehicles.constData(),std::size_t(this->vehicles.size()));
    const std::function<bool()> near = [&]() {
        for (const BuggyModel *const model : {&this->buggy, &this->desert_buggy})
            if (model->ready && model->bounds
                && this->terrain_physics.vehicleInReach(walking,*model->bounds,placements,model->kind))
                return true;
        if (this->motorbike_ready && this->motorbike_bounds
            && this->terrain_physics.vehicleInReach(walking,*this->motorbike_bounds,placements,MapGlobeVehicleKind::Motorbike))
            return true;
        const std::optional<MapGlobeVehicleEntranceRig> &rig = this->vehicle_gpu.entranceRig();
        return this->vehicle_ready && this->vehicle_bounds
            && this->terrain_physics.vehicleInReach(walking,*this->vehicle_bounds,placements,MapGlobeVehicleKind::Sherp,
                                                    rig.has_value(),rig && rig->rearAvailable);
    };
    const bool now = !this->vehicles.isEmpty() && near();
    // Somebody who is looked at comes before the vehicle he stands at.
    const int person = this->placing ? 0 : this->terrain_physics.companionInReach(walking);
    const bool lying = now && this->terrain_physics.lyingMotorbikeInReach(walking, placements);
    if (now == this->vehicle_in_reach && lying == this->lying_vehicle_in_reach && person == this->person_in_reach)
        return;
    this->vehicle_in_reach = now;
    this->lying_vehicle_in_reach = lying;
    this->person_in_reach = person;
    this->hud.setInteraction(person != 0 ? MapBgfxHud::Interaction::Person
                                 : lying ? MapBgfxHud::Interaction::LyingVehicle : now ? MapBgfxHud::Interaction::Vehicle : MapBgfxHud::Interaction::None);
    requestRedraw();
}

void MapBgfxMapView::showInteractionFailed()
{
    this->hud.setVehicleInteractionFailed(true);
    requestRedraw();
    QTimer::singleShot(4000, this, [this]()
    {
        this->hud.setVehicleInteractionFailed(false);
        requestRedraw();
    });
}

bool MapBgfxMapView::vehicleInteractionPossible()
{
    if (this->terrain_physics.boardingVehicleId() != 0)
        return true;
    if (!this->terrain_physics.drivingVehicle())
        return this->vehicle_in_reach;
    for (const MapGlobeVehiclePlacement &vehicle : this->vehicles)
        if (vehicle.id == this->terrain_physics.occupiedVehicleId() && vehicle.physical_state
            && MapGlobeBoarding::slow(*vehicle.physical_state))
            return true;
    // Neither brakes nor lets go of the keys, as a real attempt would.
    showInteractionFailed();
    return false;
}

bool MapBgfxMapView::toggleVehicleDriving(MapGlobeWalking &walking)
{
    const bool ready = this->initialized && this->globe_ready
        && this->globe_network_ready && this->globe_surface
        && this->host->mapViewVisible() && !panoramaShown()
        && this->map_model->viewMode() == MapViewMode::Globe
        && this->map_model->globeEyePose() && this->map_model->globeEyePose()->ground_walk;
    this->vehicle_camera_toggle_pending = false;
    const std::uint64_t boardingBefore = this->terrain_physics.boardingVehicleId();
    const std::optional<MapGlobeBoarding::Sample> previousBoarding = this->terrain_physics.boardingSample();
    bool changed = false;
    const std::span<const MapGlobeVehiclePlacement> placements(this->vehicles.constData(),std::size_t(this->vehicles.size()));
    const bool bikeOccupied = this->terrain_physics.occupiedMotorbike();
    const bool buggyOccupied = this->terrain_physics.occupiedBuggy();
    for (const BuggyModel *const model : {&this->buggy, &this->desert_buggy})
        if (!changed && ready && model->ready && model->bounds
            && (!this->terrain_physics.drivingVehicle() || this->terrain_physics.occupiedKind() == model->kind))
            changed = this->terrain_physics.toggleSideEntryDriving(this->globe_surface->preparation(),
                walking,*model->bounds,placements,model->kind);
    if (!changed && !buggyOccupied && ready && this->motorbike_ready && this->motorbike_bounds
        && (bikeOccupied || !this->terrain_physics.drivingVehicle()))
        changed = this->terrain_physics.toggleMotorbikeDriving(this->globe_surface->preparation(),
            walking,*this->motorbike_bounds,placements);
    if (!changed && !bikeOccupied && !buggyOccupied && ready && this->vehicle_ready && this->vehicle_bounds)
        changed = this->terrain_physics.toggleDriving(this->globe_surface->preparation(), walking,
            *this->vehicle_bounds,this->vehicle_gpu.entranceRig().has_value(),placements,
            this->vehicle_gpu.entranceRig() && this->vehicle_gpu.entranceRig()->rearAvailable);
    if (!changed)
        parkSherpVehicles();
    else
    {
        const std::optional<MapGlobeBoarding::Sample> boarding = this->terrain_physics.boardingSample();
        const double now = double(this->hud_clock.elapsed())/1000.0;
        for (MapGlobeVehiclePlacement &vehicle : this->vehicles)
        {
            if (boarding && vehicle.id == this->terrain_physics.boardingVehicleId())
                vehicle.entranceMotion(boarding->rear).synchronizeBoarding(boarding->door_seconds,now);
            else if (boardingBefore != 0 && vehicle.id == boardingBefore)
                vehicle.entranceMotion(previousBoarding && previousBoarding->rear).setOpen(false,now);
            else if (!boarding && boardingBefore == 0)
                vehicle.resetEntrances();
        }
    }
    if (changed)
        this->hud.setVehicleInteractionFailed(false);
    else
        showInteractionFailed();
    requestRedraw();
    return changed;
}

bool MapBgfxMapView::toggleSherpEntrancePreview(const MapGlobeWalking &walking)
{
    const std::function<bool()> fail = [this]() {
        this->hud.setVehicleEntrancePreviewFailed(true);
        requestRedraw();
        return false;
    };
    if (!this->initialized || !this->globe_ready || !this->vehicle_ready || !this->vehicle_bounds
        || !this->vehicle_gpu.entranceRig() || !this->host->mapViewVisible() || panoramaShown()
        || this->map_model->viewMode() != MapViewMode::Globe
        || !this->map_model->globeEyePose() || !this->map_model->globeEyePose()->ground_walk
        || walking.drivingVehicle() || walking.boardingVehicle()
        || this->terrain_physics.drivingVehicle() || this->terrain_physics.boardingVehicleId()!=0)
        return fail();
    const std::optional<aowis::physics::Vector> extent = mapGlobeVehicleHalfExtent(*this->vehicle_bounds);
    if (!extent) return fail();
    const GeoWgs84Ellipsoid::EcefPositionD feet = walking.feetPosition();
    const aowis::physics::Vector player{feet.x,feet.y,feet.z};
    MapGlobeVehiclePlacement *selected = nullptr;
    double nearest = 2.0;
    for (MapGlobeVehiclePlacement &vehicle : this->vehicles)
    {
        if (vehicle.kind != MapGlobeVehicleKind::Sherp || !vehicle.physical_state || !mapGlobeVehicleAccessStopped(*vehicle.physical_state))
            continue;
        const aowis::physics::BodyState &state = *vehicle.physical_state;
        // ECEF up at this metre-scale location is well approximated by
        // the normalized Earth-centre vector for this coarse tilt guard.
        const double radius = std::hypot(state.center.x,state.center.y,state.center.z);
        const double upright = (state.axisY.x*state.center.x + state.axisY.y*state.center.y
            + state.axisY.z*state.center.z)/radius;
        if (!std::isfinite(upright) || upright < 0.6)
            continue;
        const double distance = mapGlobeVehicleAccessDistance(player,state,*extent);
        if (distance < nearest || (distance == nearest && selected && vehicle.id < selected->id))
        {
            nearest = distance;
            selected = &vehicle;
        }
    }
    if (selected == nullptr) return fail();
    parkSherpVehicles();
    selected->entrance.setOpen(!selected->entrance.targetOpen(),double(this->hud_clock.elapsed())/1000.0);
    this->hud.setVehicleEntrancePreviewFailed(false);
    requestRedraw();
    return true;
}

void MapBgfxMapView::removeAllPlaced()
{
    finishPlacingPerson(false);
    clearVehicles();
    this->terrain_physics.dismissCompanions();
    this->hud.setAnythingPlaced(false);
}

void MapBgfxMapView::clearVehicles()
{
    this->vehicles.clear();
    this->terrain_physics.clearVehicleColliders();
    requestRedraw();
}
