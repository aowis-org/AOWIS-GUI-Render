#include "map/render/map_globe_raster_tiles.h"

#include <QMutex>
#include <QMutexLocker>
#include <QThread>

#include <algorithm>
#include <cmath>
#include <utility>

namespace
{
// Beyond the tiles in sight and the next coarser ones.
constexpr qsizetype RetainedTiles = 256;
#ifdef __EMSCRIPTEN__
constexpr int ImagesPerFrame = 4;
#endif
}

struct MapGlobeRasterTiles::Results
{
    struct Image
    {
        quint64 key = 0;
        quint64 revision = 0;
        quint64 generation = 0;
        QImage image;
    };
    QMutex mutex;
    QVector<Image> images;
};

MapGlobeRasterTiles::MapGlobeRasterTiles(std::function<Texture(const QImage &)> upload,
                                         std::function<void(Texture)> destroy)
    : upload(std::move(upload)),
      destroy(std::move(destroy)),
      results(std::make_shared<Results>())
{
    // One core stays free for drawing, others for tiles and terrain.
    const int threads = std::clamp(QThread::idealThreadCount() - 1, 1, 4);
    this->workers.setMaxThreadCount(threads);
    this->workers.setExpiryTimeout(30000);
    // Enough to keep the threads busy until the next frame. Few, so that the
    // tiles then in sight do not wait for those that no longer are.
    this->maximum_started = threads * 4;
}

MapGlobeRasterTiles::~MapGlobeRasterTiles()
{
    this->workers.clear();
    this->workers.waitForDone();
}

void MapGlobeRasterTiles::setProvider(Provider provider, quint64 revision)
{
    this->revision = revision;
    if (provider)
        this->provider = std::make_shared<const Provider>(std::move(provider));
    else
    {
        this->provider.reset();
        clear();
    }
}

void MapGlobeRasterTiles::clear()
{
    for (const Cell &cell : std::as_const(this->cells))
        if (cell.texture != NoTexture)
            this->destroy(cell.texture);
    this->cells.clear();
    this->started.clear();
    ++this->generation;
}

quint64 MapGlobeRasterTiles::key(const Address &tile)
{
    return (quint64(quint32(tile.zoom)) << 58) | (quint64(quint32(tile.x) & 0x1fffffffu) << 29)
        | quint64(quint32(tile.y) & 0x1fffffffu);
}

QImage MapGlobeRasterTiles::make(const Provider &provider, const Address &tile)
{
    const QImage image = provider(tile.zoom, tile.x, tile.y);
    if (image.size() != QSize(TileSize, TileSize))
        return QImage();
    return image.convertToFormat(QImage::Format_RGBA8888_Premultiplied);
}

void MapGlobeRasterTiles::start(const Address &tile)
{
    const quint64 tile_key = key(tile);
#ifdef __EMSCRIPTEN__
    store(tile_key, this->revision, make(*this->provider, tile));
#else
    this->started.insert(tile_key, this->revision);
    this->workers.start([results = this->results, provider = this->provider, tile, tile_key,
                         revision = this->revision, generation = this->generation]
    {
        Results::Image result{tile_key, revision, generation, make(*provider, tile)};
        const QMutexLocker lock(&results->mutex);
        results->images.append(std::move(result));
    });
#endif
}

void MapGlobeRasterTiles::store(quint64 tile_key, quint64 tile_revision, const QImage &image)
{
    // Tiles without content are kept as well, so that they are not made again.
    Cell &cell = this->cells[tile_key];
    if (cell.texture != NoTexture)
        this->destroy(cell.texture);
    cell.texture = image.isNull() ? NoTexture : this->upload(image);
    cell.revision = tile_revision;
    cell.last_used = this->frame;
}

void MapGlobeRasterTiles::receive()
{
    QVector<Results::Image> images;
    {
        const QMutexLocker lock(&this->results->mutex);
        QVector<Results::Image> &waiting = this->results->images;
        const qsizetype count = std::min<qsizetype>(waiting.size(), UploadsPerFrame);
        images = waiting.first(count);
        waiting.remove(0, count);
    }
    for (const Results::Image &result : std::as_const(images))
    {
        if (result.generation != this->generation)
            continue;
        this->started.remove(result.key);
        // Even if there is a newer revision by now: while a slider is moved,
        // there always is.
        store(result.key, result.revision, result.image);
    }
}

MapGlobeRasterTiles::Shown MapGlobeRasterTiles::find(const Address &tile, double opacity)
{
    Shown shown;
    for (int up = 0; up <= tile.zoom; ++up)
    {
        const QHash<quint64, Cell>::iterator cell =
            this->cells.find(key({tile.zoom - up, tile.x >> up, tile.y >> up}));
        if (cell == this->cells.end())
            continue;
        cell->last_used = this->frame;
        const float size = float(std::ldexp(1.0, -up));
        shown.texture = cell->texture;
        shown.rect[0] = float(tile.x - ((tile.x >> up) << up)) * size;
        shown.rect[1] = float(tile.y - ((tile.y >> up) << up)) * size;
        shown.rect[2] = size;
        shown.rect[3] = size;
        shown.opacity = cell->revision == this->revision ? opacity : this->former_opacity;
        break;
    }
    return shown;
}

bool MapGlobeRasterTiles::update(const QVector<Address> &tiles, double opacity,
                                 QVector<Shown> *shown)
{
    shown->clear();
    if (!this->provider || opacity <= 0.0)
    {
        shown->resize(tiles.size());
        return false;
    }
    ++this->frame;
    if (this->drawn_revision != this->revision)
    {
        this->drawn_revision = this->revision;
        this->former_opacity = this->drawn_opacity;
    }
    this->drawn_opacity = opacity;
    receive();

    // Missing ones first, then those that show the oldest content, and last
    // the next coarser ones.
    struct Wanted
    {
        int rank = 0;
        quint64 revision = 0;
        Address tile;
    };
    QVector<Wanted> wanted;
    const std::function<void(const Address &, bool)> want = [&](const Address &tile, bool in_sight)
    {
        const quint64 tile_key = key(tile);
        const QHash<quint64, Cell>::iterator cell = this->cells.find(tile_key);
        const bool known = cell != this->cells.end();
        if (known)
        {
            if (cell->last_used == this->frame && !in_sight)
                return;
            cell->last_used = this->frame;
            if (cell->revision == this->revision)
                return;
        }
        if (!this->started.contains(tile_key))
            wanted.append({!in_sight ? 2 : known ? 1 : 0, known ? cell->revision : 0, tile});
    };
    for (const Address &tile : tiles)
        want(tile, true);
    QHash<quint64, Address> coarser;
    for (const Address &tile : tiles)
        if (tile.zoom > 0)
        {
            const Address parent{tile.zoom - 1, tile.x >> 1, tile.y >> 1};
            coarser.insert(key(parent), parent);
        }
    for (const Address &tile : std::as_const(coarser))
        want(tile, false);
    std::stable_sort(wanted.begin(), wanted.end(), [](const Wanted &a, const Wanted &b)
    {
        return a.rank != b.rank ? a.rank < b.rank : a.revision < b.revision;
    });

    qsizetype room = this->maximum_started - this->started.size();
#ifdef __EMSCRIPTEN__
    room = ImagesPerFrame;
#endif
    const qsizetype starting = std::clamp<qsizetype>(room, 0, wanted.size());
    for (qsizetype i = 0; i < starting; ++i)
        if (!this->started.contains(key(wanted.at(i).tile)))
            start(wanted.at(i).tile);

    shown->reserve(tiles.size());
    for (const Address &tile : tiles)
        shown->append(find(tile, opacity));
    discardUnused();
    return starting < wanted.size() || !this->started.isEmpty();
}

void MapGlobeRasterTiles::discardUnused()
{
    if (this->cells.size() <= RetainedTiles)
        return;
    QVector<std::pair<quint64, quint64>> unused;
    for (QHash<quint64, Cell>::const_iterator cell = this->cells.cbegin();
         cell != this->cells.cend(); ++cell)
        if (cell->last_used != this->frame)
            unused.append({cell->last_used, cell.key()});
    std::sort(unused.begin(), unused.end());
    const qsizetype surplus = std::min(unused.size(), this->cells.size() - RetainedTiles);
    for (qsizetype i = 0; i < surplus; ++i)
    {
        const Cell cell = this->cells.take(unused.at(i).second);
        if (cell.texture != NoTexture)
            this->destroy(cell.texture);
    }
}
