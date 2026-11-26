#include "map/core/map_benchmark_key_filter.h"
#include "map/render/map_globe_benchmark_sequence.h"
#include <QCoreApplication>
#include <cstdlib>
#include <cstdio>

static void check(bool condition, const char *message)
{
    if (!condition) { std::fprintf(stderr, "%s\n", message); std::exit(1); }
}

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    QObject map, host, outside;
    bool in_scope = true;
    MapGlobeBenchmarkSequence sequence;
    int toggles = 0;
    MapBenchmarkKeyFilter filter(
        [&](QObject *receiver) { return in_scope && (receiver == &map || receiver == &host); },
        [&](QKeyEvent *) {
            ++toggles;
            if (sequence.active()) sequence.stop(); else sequence.start(0, true);
            return true;
        });
    app.installEventFilter(&filter);
    auto send = [&](QObject &receiver, QEvent::Type type, int key = Qt::Key_B,
                    Qt::KeyboardModifiers mods = Qt::NoModifier, bool repeat = false) {
        QKeyEvent event(type, key, mods, QString(), repeat);
        event.ignore();
        QCoreApplication::sendEvent(&receiver, &event);
        return event.isAccepted();
    };
    check(send(map, QEvent::ShortcutOverride) && toggles == 0, "reserve shortcut before press");
    check(send(map, QEvent::KeyPress) && sequence.active() && toggles == 1, "start");
    check(send(host, QEvent::KeyPress, Qt::Key_B, Qt::NoModifier, true) && toggles == 1, "repeat ignored");
    check(send(host, QEvent::KeyRelease) && toggles == 1, "release ignored");
    check(send(host, QEvent::ShortcutOverride) && toggles == 1, "reserve after focus transfer");
    check(send(host, QEvent::KeyPress) && !sequence.active() && toggles == 2, "cancel from host");
    check(send(host, QEvent::KeyPress) && sequence.active() && toggles == 3, "restart after cancel");
    sequence.stop(); // natural completion also leaves the sequence inactive
    check(send(map, QEvent::KeyPress) && sequence.active() && toggles == 4, "restart after completion");
    send(outside, QEvent::KeyPress);
    send(host, QEvent::KeyPress, Qt::Key_B, Qt::ControlModifier);
    send(host, QEvent::KeyPress, Qt::Key_C);
    in_scope = false;
    send(host, QEvent::KeyPress);
    check(toggles == 4, "unrelated windows, modifiers, keys and text scope do not toggle");
    return 0;
}
