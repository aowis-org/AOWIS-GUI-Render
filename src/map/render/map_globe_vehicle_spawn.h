#ifndef MAP_GLOBE_VEHICLE_SPAWN_H
#define MAP_GLOBE_VEHICLE_SPAWN_H

#include "map/render/map_globe_picking.h"
#include <QtMath>
#include <cmath>

struct MapGlobeVehicleSpawn
{
    double longitude_deg = 0.0;
    double latitude_deg = 0.0;
    double heading_deg = 0.0;
};

inline std::optional<MapGlobeVehicleSpawn> mapGlobeVehicleSpawnAhead(
    const MapGlobeEyePose &pose, double distance_m)
{
    if (!pose.ground_walk || !std::isfinite(distance_m) || distance_m <= 0.0)
        return std::nullopt;
    double longitude = 0.0;
    double latitude = 0.0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(pose.eye, &longitude, &latitude))
        return std::nullopt;

    const GeoWgs84Ellipsoid::LocalFrame frame =
        GeoWgs84Ellipsoid::localFrameAtGeodetic(longitude, latitude, 0.0);
    // The walking camera's right axis is horizontal even when looking up or down.
    const QVector3D right = pose.orientation.rotatedVector(QVector3D(1.0f, 0.0f, 0.0f));
    const double east = -QVector3D::dotProduct(right, frame.north);
    const double north = QVector3D::dotProduct(right, frame.east);
    const double length = std::hypot(east, north);
    if (!std::isfinite(length) || length < 1e-6)
        return std::nullopt;

    MapGlobeVehicleSpawn coordinate;
    if (!GeoWgs84Ellipsoid::offsetGeodetic(longitude, latitude,
            distance_m * east / length, distance_m * north / length,
            &coordinate.longitude_deg, &coordinate.latitude_deg))
        return std::nullopt;

    coordinate.heading_deg = qRadiansToDegrees(std::atan2(east, north));
    return coordinate;
}

#endif
