#include "map/data/map_native_dem_grid.h"

#include <QtEndian>
#include <bit>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace {
void require(bool condition, const char *description)
{
    if (!condition) { std::fprintf(stderr,"FAIL: %s\n",description); std::exit(1); }
}
QByteArray payload(const QByteArray &metadata)
{
    QByteArray bytes(4,'\0');
    qToLittleEndian(quint32(metadata.size()),bytes.data());
    bytes.append(metadata);
    for (float z:{-5.5f, 19.125f, std::numeric_limits<float>::quiet_NaN(), 4.f, 1.f, 0.f})
    {
        char sample[4];
        qToLittleEndian(std::bit_cast<quint32>(z),sample);
        bytes.append(sample,4);
    }
    return bytes;
}
}
int main()
{
    const QByteArray metadata=R"({"dataset":"copernicus-glo30","horizontal_crs":"EPSG:4326",
        "vertical_datum":"egm2008","first_longitude_deg":18.125,"first_latitude_deg":12.5,
        "step_lon_deg":0.00025,"step_lat_deg":0.0005,"columns":3,"rows":2,"nodata":"NaN"})";
    const QString dataset=QStringLiteral("copernicus-glo30");
    const auto bytes=payload(metadata);
    auto grid=decodeMapNativeDemGrid(bytes,dataset);
    require(bool(grid),"native response decoded");
    require(grid->geometry.columns==3 && grid->geometry.rows==2
        && grid->geometry.first_longitude_deg==18.125 && grid->geometry.step_lat_deg==0.0005,
        "sample coordinates preserved");
    require(grid->vertical_datum==MapTerrainVerticalDatum::Egm2008
        && grid->elevations_m[0]==-5.5f && grid->elevations_m[1]==19.125f
        && std::isnan(grid->elevations_m[2]),"float values and datum preserved");
    require(!decodeMapNativeDemGrid(bytes,QStringLiteral("other")),"dataset mismatch");
    require(!decodeMapNativeDemGrid(bytes.chopped(1),dataset),"truncated payload");
    require(!decodeMapNativeDemGrid(bytes+'x',dataset),"trailing payload");
    auto bad=metadata; bad.replace("\"columns\":3","\"columns\":3.5");
    require(!decodeMapNativeDemGrid(payload(bad),dataset),"fractional dimension");
    bad=metadata; bad.replace("EPSG:4326","EPSG:3857");
    require(!decodeMapNativeDemGrid(payload(bad),dataset),"wrong CRS");
    std::puts("Native DEM wire data passed.");
}
