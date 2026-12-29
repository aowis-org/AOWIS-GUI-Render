// BgfxCanvasView's host contract without a GPU: a hidden host never creates a
// window or a device, a shown one is asked to embed the window, input reaches
// the host, and without native handles (offscreen platform) the view gives up
// once, asks for the fallback and leaves the shared device free.
#include "map/bgfx/bgfx_canvas_view.h"
#include "map/bgfx/bgfx_device_manager.h"
#include "map/bgfx/bgfx_window_device.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QEvent>
#include <QGuiApplication>
#include <QKeyEvent>
#include <QWindow>

#include <cstdio>

namespace
{
int g_checks = 0;
int g_failures = 0;

void expectTrue(bool condition, const char *message)
{
    ++g_checks;
    if (condition)
        return;
    std::fprintf(stderr, "FAIL: %s\n", message);
    ++g_failures;
}

class FakeHost final : public BgfxCanvasViewHost
{
public:
    bool canvasVisible() const override { return this->visible; }
    QSizeF canvasLogicalSize() const override { return QSizeF(320, 200); }
    int canvasAntialiasingSamples() const override { return 4; }
    void canvasShowWindow(bool show) override
    {
        show ? ++this->shown : ++this->hidden;
        if (this->view != nullptr && this->view->window() != nullptr)
        {
            this->view->window()->resize(320, 200);
            this->view->window()->setVisible(show);
        }
    }
    bool buildCanvas(const Frame &) override
    {
        ++this->builds;
        return false;
    }
    void canvasInputEvent(QEvent *event) override { this->last_input = event->type(); }

    BgfxCanvasView *view = nullptr;
    bool visible = false;
    int shown = 0;
    int hidden = 0;
    int builds = 0;
    QEvent::Type last_input = QEvent::None;
};

void processEventsUntilUnavailable(const BgfxCanvasView &view)
{
    QElapsedTimer timer;
    timer.start();
    while (!view.unavailable() && timer.elapsed() < 5000)
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
}

void testHiddenHostStartsNothing()
{
    FakeHost host;
    BgfxCanvasView view(&host, QStringLiteral("test canvas"));
    host.view = &view;
    view.show();
    view.requestRedraw();
    QCoreApplication::processEvents();
    expectTrue(view.window() == nullptr, "a hidden host gets no native window");
    expectTrue(host.shown == 0 && host.builds == 0, "a hidden host is not asked for anything");
    expectTrue(!view.active() && !view.unavailable(), "a hidden canvas is idle, not broken");
    expectTrue(!BgfxDeviceManager::shared().hasOwner(), "a hidden canvas starts no device");
    view.hide();
    expectTrue(host.hidden == 0, "no window, nothing to hide");
}

void testInputReachesTheHost()
{
    FakeHost host;
    host.visible = true;
    BgfxCanvasView view(&host, QStringLiteral("test canvas"));
    host.view = &view;
    view.show();
    expectTrue(host.shown == 1 && view.window() != nullptr, "the host embeds the view's window");
    QKeyEvent key(QEvent::KeyPress, Qt::Key_Left, Qt::NoModifier);
    QCoreApplication::sendEvent(view.window(), &key);
    expectTrue(host.last_input == QEvent::KeyPress, "window input reaches the host");
    view.hide();
    expectTrue(host.hidden == 1, "hiding hides the native window");
}

void testNoNativeHandlesMeansFallback()
{
    FakeHost host;
    host.visible = true;
    BgfxCanvasView view(&host, QStringLiteral("test canvas"));
    host.view = &view;
    view.show();
    processEventsUntilUnavailable(view);
    expectTrue(view.unavailable(), "no native handles: the GPU path is given up");
    expectTrue(!view.active() && host.builds == 0, "nothing is drawn without a device");
    expectTrue(host.hidden >= 1, "the host is told to draw its fallback");
    expectTrue(!BgfxDeviceManager::shared().hasOwner(), "a failed start leaves the device free");
    const int shown = host.shown;
    view.show();
    expectTrue(host.shown == shown, "a broken GPU path is not retried");
}

void testRendererAttempts()
{
    qputenv("AOWIS_BGFX_RENDERER", "vulkan");
    const QVector<bgfx::RendererType::Enum> forced = BgfxWindowDevice::rendererAttempts();
    expectTrue(forced.size() >= 2 && forced.at(0) == bgfx::RendererType::Vulkan
                   && forced.at(1) == bgfx::RendererType::Count,
               "the diagnostic override comes before bgfx's own choice");
    qunsetenv("AOWIS_BGFX_RENDERER");
    const QVector<bgfx::RendererType::Enum> automatic = BgfxWindowDevice::rendererAttempts();
    expectTrue(!automatic.isEmpty() && automatic.at(0) == bgfx::RendererType::Count,
               "without an override bgfx chooses first");
    for (int index = 0; index < automatic.size(); ++index)
        expectTrue(automatic.lastIndexOf(automatic.at(index)) == index,
                   "no renderer is tried twice");
}
}

int main(int argc, char **argv)
{
    QGuiApplication application(argc, argv);
    testHiddenHostStartsNothing();
    testInputReachesTheHost();
    testNoNativeHandlesMeansFallback();
    testRendererAttempts();
    std::printf("bgfx_canvas_view: %d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
