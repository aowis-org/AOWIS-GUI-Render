#ifndef MAP_CAPS_LOCK_H
#define MAP_CAPS_LOCK_H

#include <QKeyEvent>

#include <optional>

// Whether Caps Lock is on, as far as a key event tells. Qt has no question for
// it, but passes on the state of the platform with every key, however the
// keyboard layout switches it.
enum class MapCapsLockPlatform { Xkb, Windows, Mac, Other };

constexpr MapCapsLockPlatform mapCapsLockPlatform()
{
#if defined(Q_OS_WIN)
    return MapCapsLockPlatform::Windows;
#elif defined(Q_OS_MACOS)
    return MapCapsLockPlatform::Mac;
#elif defined(Q_OS_LINUX) && !defined(Q_OS_ANDROID)
    return MapCapsLockPlatform::Xkb;
#else
    return MapCapsLockPlatform::Other;
#endif
}

// No value: the event says nothing. known: the state so far.
inline std::optional<bool> mapCapsLock(const QKeyEvent &event, bool known,
                                       MapCapsLockPlatform platform = mapCapsLockPlatform())
{
    const bool key = event.key() == Qt::Key_CapsLock;
    const bool press = event.type() == QEvent::KeyPress;
    const quint32 state = event.nativeModifiers();
    switch (platform)
    {
        case MapCapsLockPlatform::Xkb:
        {
            // The state from before the key. Switching on happens at once,
            // switching off when the key is released.
            const bool before = (state & 0x2u) != 0;
            if (key && (event.isAutoRepeat() || !press))
                return std::nullopt;
            return key ? !before : before;
        }
        case MapCapsLockPlatform::Windows:
            return (state & 0x100u) != 0;
        case MapCapsLockPlatform::Mac:
            return (state & 0x10000u) != 0;
        case MapCapsLockPlatform::Other:
            break;
    }
    return key && press && !event.isAutoRepeat() ? std::optional<bool>(!known) : std::nullopt;
}

#endif // MAP_CAPS_LOCK_H
