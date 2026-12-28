// Raster heatmap tiles of the globe: made on worker threads, a coarser or older
// image in the meantime, no texture lost or used after its destruction.

#include "map/render/map_globe_raster_tiles.h"

#include <QColor>
#include <QCoreApplication>
#include <QMutex>
#include <QMutexLocker>
#include <QSemaphore>
#include <QSet>
#include <QThread>

#include <cstdio>

namespace
{
int failures = 0;

void check(bool condition, const char *message)
{
    if (condition)
        return;
    std::fprintf(stderr, "FAIL: %s\n", message);
    ++failures;
}

// Textures by number, with the colour of their first pixel.
struct FakeGpu
{
    QHash<quint16, QRgb> alive;
    quint16 next = 1;
    int uploads = 0;
    bool wrong_destroy = false;

    MapGlobeRasterTiles::Texture upload(const QImage &image)
    {
        check(QThread::currentThread() == QCoreApplication::instance()->thread(),
              "textures are created on the drawing thread");
        check(image.format() == QImage::Format_RGBA8888_Premultiplied, "texture format");
        ++this->uploads;
        this->alive.insert(this->next, image.pixel(0, 0));
        return this->next++;
    }
    void destroy(MapGlobeRasterTiles::Texture texture)
    {
        if (this->alive.remove(texture) != 1)
            this->wrong_destroy = true;
    }
};

QImage filled(QRgb color)
{
    QImage image(256, 256, QImage::Format_ARGB32);
    image.fill(color);
    return image;
}

using Address = MapGlobeRasterTiles::Address;
using Shown = MapGlobeRasterTiles::Shown;

// Frames until the picture is complete; all shown textures must exist.
bool complete(MapGlobeRasterTiles *tiles, const FakeGpu &gpu, const QVector<Address> &visible,
              QVector<Shown> *shown, double opacity = 1.0)
{
    for (int frame = 0; frame < 5000; ++frame)
    {
        const int before = gpu.uploads;
        const bool pending = tiles->update(visible, opacity, shown);
        check(gpu.uploads - before <= MapGlobeRasterTiles::UploadsPerFrame, "uploads per frame are limited");
        for (const Shown &tile : std::as_const(*shown))
            check(tile.texture == MapGlobeRasterTiles::NoTexture || gpu.alive.contains(tile.texture),
                  "only living textures are shown");
        if (!pending)
            return true;
        QThread::msleep(1);
    }
    return false;
}

QVector<Address> block(int zoom, int x, int y, int size)
{
    QVector<Address> tiles;
    for (int row = 0; row < size; ++row)
        for (int column = 0; column < size; ++column)
            tiles.append({zoom, x + column, y + row});
    return tiles;
}
}

int main(int argc, char **argv)
{
    QCoreApplication application(argc, argv);
    FakeGpu gpu;
    MapGlobeRasterTiles tiles([&gpu](const QImage &image) { return gpu.upload(image); },
                              [&gpu](MapGlobeRasterTiles::Texture texture) { gpu.destroy(texture); });
    QVector<Shown> shown;
    check(!tiles.active() && !tiles.update(block(4, 0, 0, 2), 1.0, &shown) && shown.size() == 4
              && shown.first().texture == MapGlobeRasterTiles::NoTexture, "nothing without a provider");

    // --- Every tile gets its own image, made on other threads -------------------
    QMutex mutex;
    QSet<Qt::HANDLE> threads;
    QVector<int> zooms;
    const auto colour = [](int zoom, int x, int y) { return qRgb(zoom, x, y); };
    tiles.setProvider([&](int zoom, int x, int y)
    {
        {
            const QMutexLocker lock(&mutex);
            threads.insert(QThread::currentThreadId());
            zooms.append(zoom);
        }
        // Column 5 is dry.
        return x == 5 ? QImage() : filled(colour(zoom, x, y));
    }, 1);
    const QVector<Address> visible = block(6, 2, 8, 8);
    check(tiles.update(visible, 0.5, &shown), "the first frame does not wait for the images");
    check(complete(&tiles, gpu, visible, &shown, 0.5), "all images arrive");
    bool own = shown.size() == visible.size();
    for (qsizetype i = 0; own && i < visible.size(); ++i)
        own = visible[i].x == 5 ? shown[i].texture == MapGlobeRasterTiles::NoTexture
                                : gpu.alive.value(shown[i].texture) == colour(6, visible[i].x, visible[i].y)
                                      && shown[i].rect[2] == 1.0f && shown[i].opacity == 0.5;
    check(own, "each tile shows its own image, dry ones none");
#ifndef __EMSCRIPTEN__
    check(!threads.contains(QThread::currentThreadId()), "no image is made on the drawing thread");
#endif
    check(zooms.size() == 64 + 16 && zooms.count(5) == 16, "each image is made once, coarser ones in advance");

    // --- Zooming out and in ----------------------------------------------------
    const int uploads = gpu.uploads;
    tiles.update(block(5, 1, 4, 4), 1.0, &shown);
    bool ready = true;
    for (const Shown &tile : std::as_const(shown))
        ready = ready && tile.rect[2] == 1.0f;
    check(ready && gpu.uploads == uploads, "zooming out finds its images ready");
    complete(&tiles, gpu, block(5, 1, 4, 4), &shown);

    QSemaphore gate;
    tiles.setProvider([&](int zoom, int x, int y)
    {
        gate.acquire();
        return filled(colour(zoom, x, y));
    }, 1);
    // Two steps below tile 6/7/9: column 3 and row 1 of its sixteen parts.
    tiles.update({{8, 4 * 7 + 3, 4 * 9 + 1}}, 1.0, &shown);
    check(gpu.alive.value(shown.first().texture) == colour(6, 7, 9) && shown.first().rect[0] == 0.75f
              && shown.first().rect[1] == 0.25f && shown.first().rect[2] == 0.25f && shown.first().rect[3] == 0.25f,
          "a missing image is replaced by its part of the coarser one");
    gate.release(1000);
    check(complete(&tiles, gpu, {{8, 31, 37}}, &shown) && shown.first().rect[2] == 1.0f
              && gpu.alive.value(shown.first().texture) == colour(8, 31, 37), "until it is there");

    // --- New content -------------------------------------------------------------
    complete(&tiles, gpu, visible, &shown, 0.5);
    QSemaphore second;
    tiles.setProvider([&second](int, int, int)
    {
        second.acquire();
        return filled(qRgb(200, 0, 0));
    }, 2);
    tiles.update(visible, 1.0, &shown);
    check(gpu.alive.value(shown.first().texture) == colour(6, 2, 8) && shown.first().opacity == 0.5,
          "the former image stays, as opaque as before, until the new one is there");
    second.release(1000);
    // A slider in motion: a new revision with every frame.
    int newer = 0;
    for (quint64 revision = 3; revision < 60; ++revision)
    {
        tiles.setProvider([revision](int, int, int) { return filled(qRgb(200, int(revision), 0)); }, revision);
        tiles.update(visible, 1.0, &shown);
        QThread::msleep(2);
    }
    for (const Shown &tile : std::as_const(shown))
        newer += qRed(gpu.alive.value(tile.texture)) == 200 ? 1 : 0;
    check(newer == shown.size(), "all tiles follow while the content keeps changing");
    check(complete(&tiles, gpu, visible, &shown), "and the last revision arrives");
    bool last = true;
    for (const Shown &tile : std::as_const(shown))
        last = last && gpu.alive.value(tile.texture) == qRgb(200, 59, 0) && tile.opacity == 1.0;
    check(last, "everywhere");

    // --- Limited memory ------------------------------------------------------------
    for (int step = 0; step < 12; ++step)
        complete(&tiles, gpu, block(9, 20 + step * 8, 100, 8), &shown);
    check(gpu.alive.size() <= 256 + 16, "images out of sight are discarded");
    check(complete(&tiles, gpu, block(9, 300, 100, 18), &shown), "more tiles in sight than are retained");

    // --- The end -----------------------------------------------------------------------
    QSemaphore third;
    tiles.setProvider([&third](int, int, int)
    {
        third.acquire();
        return filled(qRgb(1, 2, 3));
    }, 100);
    tiles.update(visible, 1.0, &shown);
    tiles.setProvider({}, 101);
    check(gpu.alive.isEmpty() && !tiles.active(), "without a provider all textures go");
    third.release(1000);
    tiles.setProvider([](int, int, int) { return filled(qRgb(9, 9, 9)); }, 102);
    check(complete(&tiles, gpu, visible, &shown) && gpu.alive.value(shown.first().texture) == qRgb(9, 9, 9)
              && !gpu.alive.values().contains(qRgb(1, 2, 3)), "late images of removed content are ignored");
    tiles.clear();
    check(gpu.alive.isEmpty() && !gpu.wrong_destroy, "each texture is destroyed once");

    if (failures == 0)
        std::puts("PASS: globe raster tiles");
    return failures == 0 ? 0 : 1;
}
