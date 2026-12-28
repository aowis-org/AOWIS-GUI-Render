#ifndef MAP_GLOBE_RASTER_TILES_H
#define MAP_GLOBE_RASTER_TILES_H

#include <QHash>
#include <QImage>
#include <QThreadPool>
#include <QVector>
#include <QtGlobal>

#include <functional>
#include <memory>

// The images of a raster heatmap on the globe, one per map tile: which of them
// exist, which are being made, and what a tile shows in the meantime.
//
// The images are made on a few worker threads, because one of them takes
// several milliseconds and a movement of the camera needs dozens. Until its
// own image is there, a tile shows the matching part of a coarser one, or the
// image of the previous revision. The next coarser images are made in advance
// for zooming out. In WebAssembly a few images per frame are made at once
// instead.
//
// Knows no GPU: the owner uploads and destroys the textures.
class MapGlobeRasterTiles
{
public:
    // North-up, 256 x 256 pixels, premultiplied; a null image for no data.
    // Called on worker threads, several at a time, and even after the next
    // provider has been set. So it must own all it reads, and that must not
    // change any more.
    using Provider = std::function<QImage(int zoom, int x, int y)>;
    using Texture = quint16;
    static constexpr Texture NoTexture = 0xffffu;
    static constexpr int TileSize = 256;
    static constexpr int UploadsPerFrame = 16;

    // upload gets Format_RGBA8888_Premultiplied and may return NoTexture.
    MapGlobeRasterTiles(std::function<Texture(const QImage &)> upload,
                        std::function<void(Texture)> destroy);
    ~MapGlobeRasterTiles();
    MapGlobeRasterTiles(const MapGlobeRasterTiles &) = delete;
    MapGlobeRasterTiles &operator=(const MapGlobeRasterTiles &) = delete;

    // The revision identifies the content. An empty provider: no heatmap.
    void setProvider(Provider provider, quint64 revision);
    bool active() const { return this->provider != nullptr; }
    // Destroys all textures; the provider stays. To be called before the GPU
    // device goes, since the destructor of this class leaves them alone.
    void clear();

    struct Address
    {
        int zoom = 0;
        int x = 0;
        int y = 0;
    };
    struct Shown
    {
        Texture texture = NoTexture;
        // The tile's part of the texture: offset, then size.
        float rect[4] = {0.0f, 0.0f, 1.0f, 1.0f};
        double opacity = 0.0;
    };
    // Once per frame. shown gets one entry per tile, valid until the next
    // call. Returns whether more frames are needed to complete the picture.
    bool update(const QVector<Address> &tiles, double opacity, QVector<Shown> *shown);

private:
    struct Cell
    {
        // NoTexture: nothing to show there.
        Texture texture = NoTexture;
        quint64 revision = 0;
        quint64 last_used = 0;
    };
    struct Results;

    static quint64 key(const Address &tile);
    static QImage make(const Provider &provider, const Address &tile);
    void start(const Address &tile);
    void store(quint64 tile_key, quint64 tile_revision, const QImage &image);
    void receive();
    Shown find(const Address &tile, double opacity);
    void discardUnused();

    std::function<Texture(const QImage &)> upload;
    std::function<void(Texture)> destroy;
    std::shared_ptr<const Provider> provider;
    quint64 revision = 0;
    // What the images of earlier revisions were made for.
    quint64 drawn_revision = 0;
    double drawn_opacity = 0.0;
    double former_opacity = 0.0;

    QHash<quint64, Cell> cells;
    quint64 frame = 0;

    // Being made; images from before the last clear() are ignored.
    QHash<quint64, quint64> started;
    quint64 generation = 0;
    int maximum_started = 1;
    std::shared_ptr<Results> results;
    QThreadPool workers;
};

#endif // MAP_GLOBE_RASTER_TILES_H
