#ifndef MAP_INPUT_FOCUS_WINDOW_H
#define MAP_INPUT_FOCUS_WINDOW_H

#include <QGuiApplication>
#include <QWindow>

// True while this program is active and the keyboard belongs to the given
// window, one embedded in it or the one it is embedded in. A dialog, a popup
// or another program is somewhere else.
inline bool mapInputFocusWithin(const QWindow *window)
{
    if (window == nullptr || QGuiApplication::applicationState() != Qt::ApplicationActive)
        return false;
    const QWindow *focus = QGuiApplication::focusWindow();
    if (focus == nullptr)
        return false;
    while (focus->parent() != nullptr)
        focus = focus->parent();
    while (window->parent() != nullptr)
        window = window->parent();
    return focus == window;
}

#endif // MAP_INPUT_FOCUS_WINDOW_H
