#include "map/bgfx/bgfx_window_device.h"

#include "map/bgfx/map_bgfx_backend.h"

#include <QDebug>

namespace BgfxWindowDevice
{
QVector<bgfx::RendererType::Enum> rendererAttempts()
{
    QVector<bgfx::RendererType::Enum> attempts;
#ifdef Q_OS_WASM
    // WebGL 2 is the only renderer compiled for the browser build.
    attempts.append(bgfx::RendererType::OpenGLES);
#else
    const bgfx::RendererType::Enum requested = MapBgfxBackend::requestedRenderer();
    if (requested != bgfx::RendererType::Count)
        attempts.append(requested);
    attempts.append(bgfx::RendererType::Count);
    const QVector<bgfx::RendererType::Enum> usable = MapBgfxBackend::usableRenderers();
    for (const bgfx::RendererType::Enum renderer : usable)
    {
        if (!attempts.contains(renderer))
            attempts.append(renderer);
    }
#endif
    return attempts;
}

bool acceptRenderer(const void *owner, const char *name)
{
    const bgfx::RendererType::Enum selected = bgfx::getRendererType();
    if (MapBgfxBackend::shadersAvailable(selected))
        return true;
    qWarning().noquote().nospace() << name << ": bgfx selected "
        << bgfx::getRendererName(selected) << " but this build has no shaders for it";
    BgfxDeviceManager::shared().shutdown(owner);
    return false;
}

bool start(const Request &request)
{
    bgfx::Init settings = request.settings;
    const QVector<bgfx::RendererType::Enum> attempts = rendererAttempts();
    for (const bgfx::RendererType::Enum attempt : attempts)
    {
        const char *const renderer = attempt == bgfx::RendererType::Count
            ? "automatic selection" : bgfx::getRendererName(attempt);
        settings.type = attempt;
        if (request.attempting)
            request.attempting();
        qInfo().noquote().nospace() << request.name << ": bgfx::init() for " << renderer;
        if (!BgfxDeviceManager::shared().initialize(request.owner, settings,
                                                    request.visibility, request.retire))
        {
            qWarning().noquote().nospace() << request.name << ": bgfx init failed for "
                                              << renderer;
            continue;
        }
        if (!acceptRenderer(request.owner, request.name))
            continue;
        if (!request.adopt || request.adopt())
            return true;
    }
    return false;
}
}
