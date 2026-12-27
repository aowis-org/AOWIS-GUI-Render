// Map data repositories (AOWIS::RenderMapData) with a host-supplied fake
// transport: the terrain repository asks for the dataset catalog first and
// decodes a DEM tile, the tile repository honours the transport's request
// limits and decodes an imagery tile to RGBA8888, and neither requests
// anything without a transport. Checks do not depend on assert(), so they
// also run in Release (NDEBUG) builds.

#include "map/data/map_server_transport.h"
#include "map/data/map_terrain_repository.h"
#include "map/data/map_tile_repository.h"
#include "services/interface_server_map.h"

#include <QBuffer>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QGuiApplication>
#include <QImage>
#include <QStringList>
#include <QTimer>
#include <QJsonDocument>
#include <QJsonObject>
#include <QUrl>
#include <QUrlQuery>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>

namespace
{
int g_failures = 0;
int g_checks = 0;

void expectTrue(bool condition, const char *message)
{
    ++g_checks;
    if (condition)
        return;
    std::fprintf(stderr, "FAIL: %s\n", message);
    ++g_failures;
}

// Runs the event loop until done() or the timeout.
bool waitFor(const std::function<bool()> &done, int timeout_ms = 5000)
{
    QElapsedTimer timer;
    timer.start();
    while (!done() && timer.elapsed() < timeout_ms)
    {
        QEventLoop loop;
        QTimer::singleShot(5, &loop, &QEventLoop::quit);
        loop.exec();
    }
    return done();
}

// Records requests; answers only when the test tells it to.
class FakeTransport : public InterfaceServerMap
{
public:
    explicit FakeTransport(QObject *parent)
        : InterfaceServerMap(parent)
    {
    }

    QStringList tile_keys;
    QStringList tile_endpoints;
    QStringList terrain_keys;
    QStringList terrain_endpoints;
    int catalog_requests = 0;
    QStringList native_ids;
    QStringList native_endpoints;
    quint64 source_deletion_id = 0;

    void requestTile(const QString &endpoint, const QString &key, int, int) override
    {
        this->tile_endpoints.append(endpoint);
        this->tile_keys.append(key);
    }

    void requestTerrainTile(const QString &endpoint, const QString &key) override
    {
        this->terrain_endpoints.append(endpoint);
        this->terrain_keys.append(key);
    }

    void requestNativeDemGrid(const QString &endpoint, const QString &id) override
    {
        native_endpoints.append(endpoint);
        native_ids.append(id);
    }
    void deleteTerrainCache(quint64 id, MapTerrainCacheDeletionScope, const QString &,
                            int, int, int, int, int) override
    {
        source_deletion_id=id;
    }
    void answerNative(const QString &id,const QByteArray &data)
    {
        emit signalNativeDemGridDataReceived(id,data);
    }
    void failNative(const QString &id) { emit signalNativeDemGridFailed(id,QStringLiteral("unavailable")); }
    void answerSourceDeletion() { emit signalTerrainCacheDeleted(source_deletion_id,1); }

    void requestTerrainDatasets() override
    {
        ++this->catalog_requests;
    }

    void deleteTiles(quint64, const QString &, int, int, int, int, int) override
    {
    }

    void requestMapTileUpstreamActivity() override
    {
    }

    void requestTerrainUpstreamActivity() override
    {
    }

    void cancelMapTileUpstreamDownloads() override
    {
    }

    void cancelTerrainUpstreamDownloads() override
    {
    }

    void answerCatalog(const QByteArray &json)
    {
        emit signalTerrainDatasetsReceived(json);
    }

    void answerTerrainTile(const QString &key, const QByteArray &data)
    {
        emit signalTerrainTileDataReceived(key, data);
    }

    void answerTile(const QString &key, const QByteArray &data)
    {
        emit signalTileDataReceived(key, data);
    }
};

void putUInt16(QByteArray &data, int offset, std::uint16_t value)
{
    data[offset] = char(value & 0xffu);
    data[offset + 1] = char((value >> 8u) & 0xffu);
}

void putUInt32(QByteArray &data, int offset, std::uint32_t value)
{
    for (int byte = 0; byte < 4; ++byte)
        data[offset + byte] = char((value >> (8u * unsigned(byte))) & 0xffu);
}

void putFloat32(QByteArray &data, int offset, float value)
{
    std::uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    putUInt32(data, offset, bits);
}

std::uint32_t crc32(const QByteArray &data)
{
    std::uint32_t crc = 0xffffffffu;
    for (qsizetype index = 0; index < data.size(); ++index)
    {
        crc ^= std::uint32_t(std::uint8_t(data.at(index)));
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc & 1u) != 0u ? (crc >> 1u) ^ 0xedb88320u : crc >> 1u;
    }
    return ~crc;
}

// A flat v2 DEM tile (all samples 250 m) of copernicus-glo30 at z/x/y.
QByteArray demTile(int zoom, std::uint32_t x, std::uint32_t y)
{
    const QByteArray dataset("copernicus-glo30");
    const int header_bytes = 64 + int(dataset.size());
    const int payload_bytes = MapTerrainTileMetadataBytes + MapTerrainTileSampleCount * 2;
    QByteArray payload(payload_bytes, char(0));
    for (int index = 0; index < MapTerrainTileSampleCount; ++index)
        putUInt16(payload, MapTerrainTileMetadataBytes + index * 2, 700); // -100 m + 700 * 0.5 m

    QByteArray data(header_bytes, char(0));
    std::memcpy(data.data(), "AOWTRN\0\0", 8);
    putUInt16(data, 8, MapTerrainTileFormatVersion);
    putUInt16(data, 10, std::uint16_t(header_bytes));
    data[16] = char(1);
    data[17] = char(1);
    data[18] = char(3);
    putUInt16(data, 20, MapTerrainTileGridSize);
    putUInt16(data, 22, MapTerrainTileGridSize);
    data[24] = char(zoom);
    putUInt32(data, 28, x);
    putUInt32(data, 32, y);
    putFloat32(data, 36, -100.0f);
    putFloat32(data, 40, 0.5f);
    putFloat32(data, 44, 30.0f);
    putUInt16(data, 48, std::uint16_t(dataset.size()));
    putUInt32(data, 52, std::uint32_t(MapTerrainTileSampleCount));
    putUInt32(data, 56, std::uint32_t(payload_bytes));
    putUInt32(data, 60, crc32(payload));
    std::memcpy(data.data() + 64, dataset.constData(), size_t(dataset.size()));
    data += payload;
    return data;
}

QByteArray pngTile()
{
    QImage image(256, 256, QImage::Format_ARGB32);
    image.fill(QColor(10, 120, 200));
    QByteArray bytes;
    QBuffer buffer(&bytes);
    buffer.open(QIODevice::WriteOnly);
    image.save(&buffer, "PNG");
    return bytes;
}

void testTerrainRepository()
{
    FakeTransport *fake = nullptr;
    MapServerTransport transport;
    transport.create = [&fake](QObject *parent) -> InterfaceServerMap *
    {
        fake = new FakeTransport(parent);
        return fake;
    };
    MapTerrainRepository repository(transport);
    expectTrue(fake != nullptr && fake->catalog_requests == 1,
               "the terrain repository creates its transport and asks for the catalog first");
    if (fake == nullptr)
        return;
    expectTrue(repository.activeDataset() == nullptr, "no dataset before the catalog answer");

    fake->answerCatalog(QByteArrayLiteral(
        "{\"default_dataset\":\"copernicus-glo30\",\"datasets\":[{\"dataset\":\"copernicus-glo30\","
        "\"provider\":\"copernicus\",\"nominal_resolution_m\":30,\"vertical_datum\":\"egm2008\","
        "\"surface_model\":\"dsm\",\"minimum_zoom\":8,\"maximum_zoom\":14,\"tile_grid_size\":65}]}"));
    expectTrue(repository.activeDataset() != nullptr && repository.activeDataset()->maximum_zoom == 14,
               "the catalog answer selects the default dataset");

    QString available_key;
    QObject::connect(&repository, &MapTerrainRepository::signalTerrainTileAvailable,
                     [&available_key](const QString &key) { available_key = key; });
    repository.requestTile(QStringLiteral("copernicus-glo30"), 12, 2140u, 1390u);
    expectTrue(fake->terrain_endpoints.size() == 1
                   && fake->terrain_endpoints.first()
                          == QStringLiteral("/terrain/v2/copernicus-glo30/12/2140/1390.aowterrain"),
               "a DEM request goes to the transport with the service endpoint");
    if (fake->terrain_keys.isEmpty())
        return;
    const QString key = fake->terrain_keys.first();
    fake->answerTerrainTile(key, demTile(12, 2140u, 1390u));
    expectTrue(waitFor([&available_key, &key]() { return available_key == key; }),
               "the answered tile is decoded and announced");
    const MapTerrainTile *tile = repository.tile(key);
    expectTrue(tile != nullptr && tile->elevations_m.size() == MapTerrainTileSampleCount
                   && tile->elevations_m.at(0) == 250.0f,
               "the decoded tile is cached");
}

void testTileRepository()
{
    FakeTransport *fake = nullptr;
    MapServerTransport transport;
    transport.create = [&fake](QObject *parent) -> InterfaceServerMap *
    {
        fake = new FakeTransport(parent);
        return fake;
    };
    transport.tile_requests_in_flight = 3;
    MapTileRepository repository(transport);
    if (fake == nullptr)
    {
        expectTrue(false, "the tile repository creates its transport");
        return;
    }

    const quint64 batch = repository.beginTileRequestBatch(&repository, QStringLiteral("test"));
    for (int x = 0; x < 10; ++x)
    {
        repository.requestTile(QStringLiteral("/src/5/%1/7.png").arg(x),
                               QStringLiteral("src/5/%1/7").arg(x), x, 7, x, batch);
    }
    waitFor([&fake]() { return fake->tile_keys.size() >= 3; }, 1000);
    // Give the dispatcher a few more turns: it must stay at the limit.
    waitFor([]() { return false; }, 50);
    expectTrue(fake->tile_keys.size() == 3, "the transport's in-flight limit holds");

    QString available_key;
    QObject::connect(&repository, &MapTileRepository::signalTileAvailable,
                     [&available_key](const QString &key) { available_key = key; });
    const QString key = fake->tile_keys.first();
    fake->answerTile(key, pngTile());
    expectTrue(waitFor([&available_key, &key]() { return available_key == key; }),
               "the answered imagery tile is decoded and announced");
    const QImage *image = repository.tile(key);
    expectTrue(image != nullptr && image->format() == QImage::Format_RGBA8888
                   && image->pixelColor(10, 10) == QColor(10, 120, 200),
               "the cached tile is RGBA8888 with the sent pixels");
    waitFor([&fake]() { return fake->tile_keys.size() >= 4; }, 1000);
    expectTrue(fake->tile_keys.size() == 4, "a finished request frees one in-flight slot");
}

// Create a response using the original Copernicus sample lattice, not the
// renderer's desired bounds. This independently mirrors the HTTP wire format.
QByteArray nativeWindow(MapNativeDemWindowAddress address)
{
    const auto b=mapNativeDemWindowBounds(address);
    constexpr double step=1.0/3600;
    const auto first=[](double coordinate) {return std::floor(coordinate*3600+0.5+1e-8);};
    const auto end=[](double coordinate) {return std::ceil(coordinate*3600+0.5-1e-8);};
    const auto x=first(b.west), y=first(-b.north);
    const int cols=int(end(b.east)-x), rows=int(end(-b.south)-y);
    const QJsonObject metadata{
        {QStringLiteral("dataset"),QStringLiteral("copernicus-glo30")},
        {QStringLiteral("horizontal_crs"),QStringLiteral("EPSG:4326")},
        {QStringLiteral("vertical_datum"),QStringLiteral("egm2008")},
        {QStringLiteral("first_longitude_deg"),x*step},
        {QStringLiteral("first_latitude_deg"),-y*step},
        {QStringLiteral("step_lon_deg"),step},
        {QStringLiteral("step_lat_deg"),step},
        {QStringLiteral("columns"),cols},{QStringLiteral("rows"),rows},
        {QStringLiteral("nodata"),QStringLiteral("NaN")}};
    const QByteArray json=QJsonDocument(metadata).toJson(QJsonDocument::Compact);
    QByteArray bytes(4,char(0));
    putUInt32(bytes,0,std::uint32_t(json.size()));
    bytes+=json;
    const int offset=int(bytes.size());
    bytes.resize(offset+cols*rows*4);
    for(int i=0;i<cols*rows;++i) putFloat32(bytes,offset+i*4,-4.25f);
    return bytes;
}

void testNativeRepository()
{
    FakeTransport *fake=nullptr;
    MapServerTransport transport;
    transport.create=[&](QObject *parent) -> InterfaceServerMap * {
        return fake=new FakeTransport(parent);
    };
    MapTerrainRepository repository(transport);
    const QString dataset=QStringLiteral("copernicus-glo30");
    const auto address=*mapNativeDemWindowAt(18.004,12.004);
    const auto key=mapNativeDemWindowKey(dataset,address);
    QString available,failed;
    QObject::connect(&repository,&MapTerrainRepository::signalNativeDemGridAvailable,
                     [&](const QString &k) {available=k;});
    QObject::connect(&repository,&MapTerrainRepository::signalNativeDemGridFailed,
                     [&](const QString &k,const QString &) {failed=k;});
    repository.requestNativeDemGrid(dataset,address);
    repository.requestNativeDemGrid(dataset,address);
    expectTrue(fake->native_ids.size()==1,"native request coalesced");
    if (fake->native_ids.isEmpty()) return;
    const auto endpoint=fake->native_endpoints.first();
    const QUrl url(endpoint);
    expectTrue(url.path()==QStringLiteral("/terrain/v1/native/grid")
        && QUrlQuery(url).queryItemValue(QStringLiteral("dataset"))==dataset,
        "native REST endpoint and dataset");
    const auto first_id=fake->native_ids.first();
    fake->answerNative(first_id,nativeWindow(address));
    expectTrue(waitFor([&]{return available==key;}),"native result announced");
    auto grid=repository.nativeDemGrid(dataset,address);
    expectTrue(grid && grid->elevations_m.front()==-4.25f,"native float preserved in cache");
    repository.requestNativeDemGrid(dataset,address);
    expectTrue(fake->native_ids.size()==1,"native cache hit avoids request");

    // Wrong window must not be accepted under another cache key.
    auto other=address; ++other.x;
    repository.requestNativeDemGrid(dataset,other);
    if(fake->native_ids.size()!=2) {expectTrue(false,"second window submitted"); return;}
    fake->answerNative(fake->native_ids.last(),nativeWindow(address));
    const auto other_key=mapNativeDemWindowKey(dataset,other);
    expectTrue(waitFor([&]{return failed==other_key;}),"mismatched geometry rejected");
    repository.requestNativeDemGrid(dataset,other);
    expectTrue(fake->native_ids.size()==2,"failed window backoff");

    auto pending=other; ++pending.x;
    repository.requestNativeDemGrid(dataset,pending);
    if(fake->native_ids.size()!=3) {expectTrue(false,"third window submitted"); return;}
    const auto stale_id=fake->native_ids.last();
    repository.deleteCache(dataset,{},MapTerrainCacheDeletionRange{0,0,0,0,0});
    expectTrue(!repository.nativeDemGrid(dataset,address),"source deletion invalidates cache");
    expectTrue(grid && grid->elevations_m.front()==-4.25f,"retained worker snapshot survives");
    repository.requestNativeDemGrid(dataset,pending);
    expectTrue(fake->native_ids.size()==3,"native requests held during source deletion");
    fake->answerSourceDeletion();
    repository.requestNativeDemGrid(dataset,pending);
    if(fake->native_ids.size()!=4) {expectTrue(false,"new generation requested"); return;}
    const auto fresh_id=fake->native_ids.last();
    expectTrue(stale_id!=fresh_id,"unique native attempt identities");
    fake->answerNative(stale_id,nativeWindow(pending));
    expectTrue(!repository.nativeDemGrid(dataset,pending),"stale response ignored");
    fake->answerNative(fresh_id,nativeWindow(pending));
    expectTrue(waitFor([&]{return bool(repository.nativeDemGrid(dataset,pending));}),
        "fresh response accepted after deletion");

    // Native acquisition has its own small bounded in-flight budget.
    const auto count_before=fake->native_ids.size();
    for (int i=0;i<5;++i)
    {
        auto window=pending; window.x+=i+1;
        repository.requestNativeDemGrid(dataset,window);
    }
    expectTrue(fake->native_ids.size()==count_before+4,"four native requests maximum");
    fake->failNative(fake->native_ids.at(count_before));
    auto fifth=pending; fifth.x+=5;
    repository.requestNativeDemGrid(dataset,fifth);
    expectTrue(fake->native_ids.size()==count_before+5,"finished native request frees slot");
}

void testWithoutTransport()
{
    MapServerTransport none;
    MapTerrainRepository terrain(none);
    terrain.requestTile(QStringLiteral("copernicus-glo30"), 12, 2140u, 1390u);
    expectTrue(terrain.activeDataset() == nullptr && terrain.tile(QStringLiteral("x")) == nullptr,
               "without a transport the terrain repository stays empty");

    MapTileRepository tiles(none);
    tiles.requestTile(QStringLiteral("/src/1/0/0.png"), QStringLiteral("src/1/0/0"), 0, 0, 0,
                      tiles.beginTileRequestBatch(&tiles, QStringLiteral("test")));
    waitFor([]() { return false; }, 20);
    expectTrue(tiles.tile(QStringLiteral("src/1/0/0")) == nullptr,
               "without a transport the tile repository requests nothing");
}
}

int main(int argc, char **argv)
{
    QGuiApplication application(argc, argv);
    testTerrainRepository();
    testNativeRepository();
    testTileRepository();
    testWithoutTransport();
    if (g_failures != 0)
    {
        std::fprintf(stderr, "%d of %d map data checks failed\n", g_failures, g_checks);
        return 1;
    }
    std::printf("PASS: %d map data checks\n", g_checks);
    return 0;
}
