#ifndef MAP_BENCHMARK_KEY_FILTER_H
#define MAP_BENCHMARK_KEY_FILTER_H

#include <QEvent>
#include <QKeyEvent>
#include <QObject>
#include <functional>
#include <utility>

// Separate application filter: never forward unrelated native-window events
// a second time through the map's existing object filter.
class MapBenchmarkKeyFilter final : public QObject
{
public:
    using Scope = std::function<bool(QObject *)>;
    using Toggle = std::function<bool(QKeyEvent *)>;

    MapBenchmarkKeyFilter(Scope scope, Toggle toggle, QObject *parent = nullptr)
        : QObject(parent), scope_(std::move(scope)), toggle_(std::move(toggle)) {}

protected:
    bool eventFilter(QObject *receiver, QEvent *event) override
    {
        const QEvent::Type type = event->type();
        if (type != QEvent::ShortcutOverride && type != QEvent::KeyPress
            && type != QEvent::KeyRelease)
            return false;
        QKeyEvent *key = static_cast<QKeyEvent *>(event);
        if (key->key() != Qt::Key_B || key->modifiers() != Qt::NoModifier
            || !scope_(receiver))
            return false;
        // Reserve B before Qt's shortcut map consumes it. Only a fresh
        // press toggles; releases and autorepeat must never toggle.
        if (type == QEvent::KeyPress && !key->isAutoRepeat() && !toggle_(key))
            return false;
        key->accept();
        return true;
    }

private:
    Scope scope_;
    Toggle toggle_;
};

#endif
