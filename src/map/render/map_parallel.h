#ifndef MAP_PARALLEL_H
#define MAP_PARALLEL_H

#include <QThread>
#include <QThreadPool>
#include <QtGlobal>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <functional>

// Does work(0) to work(count - 1) on several processors, in any order, and
// returns when all are done. For preparations in a thread of their own: it
// leaves processors to the map and gives way to it. work() must not throw.
inline void mapForEachInParallel(std::size_t count, const std::function<void(std::size_t)> &work)
{
    std::atomic<std::size_t> next{0};
    const std::function<void()> take = [&next, count, &work]()
    {
        for (std::size_t i = next++; i < count; i = next++)
            work(i);
    };
#ifndef Q_OS_WASM
    QThreadPool helpers;
    helpers.setThreadPriority(QThread::LowPriority);
    helpers.setMaxThreadCount(4);
    const std::size_t wanted = std::size_t(std::clamp(QThread::idealThreadCount() - 2, 1, 4));
    for (std::size_t i = 1; i < std::min(count, wanted); ++i)
        helpers.start(take);
#endif
    take();
#ifndef Q_OS_WASM
    helpers.waitForDone();
#endif
}

#endif // MAP_PARALLEL_H
