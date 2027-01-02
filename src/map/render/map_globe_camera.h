#ifndef MAP_GLOBE_CAMERA_H
#define MAP_GLOBE_CAMERA_H

#include "geo/geo_wgs84_ellipsoid.h"
#include "map/render/map_globe_picking.h"

#include <QMatrix4x4>
#include <QPointF>
#include <QSize>
#include <QVector3D>

#include <optional>
#include <vector>

class MapModel;

struct MapGlobeCameraBasis
{
    QVector3D right;
    QVector3D up;
    QVector3D eye;
};

// Backend-neutral canonical Globe camera. This class owns all camera math
// that is independent of a graphics API: orbit state, sticky ECEF render
// origin, camera basis, near/far planes and the canonical perspective/view
// matrix. A concrete GPU backend is responsible only for applying its own
// clip-space correction to viewProjectionMatrix().
class MapGlobeCamera
{
public:
    MapGlobeCamera();

    void setViewportSize(const QSize &viewport_size);
    void syncFromMapModel(const MapModel &map_model);

    // Closer things are cut off; for eye poses only, the orbit goes by its distance.
    void setNearestM(double metres) { this->nearest_m = metres; }
    static constexpr double NearestM = 0.1;

    void updateRenderOrigin();
    GeoWgs84Ellipsoid::EcefPositionD renderOriginEcef() const;

    QMatrix4x4 viewProjectionMatrix(
        MapGlobeCameraBasis *camera_basis = nullptr) const;
    // Re-evaluate the same physical camera relative to a retained geometry
    // origin. Terrain continues to use viewProjectionMatrix() with the
    // frequently rebased camera origin.
    QMatrix4x4 viewProjectionMatrixForOrigin(
        const GeoWgs84Ellipsoid::EcefPositionD &origin_ecef,
        MapGlobeCameraBasis *camera_basis = nullptr) const;
    // The depth of a picture that begins at 0.1 m and ends at the horizon is good for what
    // is near. Ten kilometres away nothing is left of it: 24 bits are 60 m there, and
    // the rounding of coordinates far from the origin can cost hundreds. Terrain is
    // therefore drawn in ranges, the farthest first, each over the whole depth and
    // cut off where the next one begins. Empty if one range does for everything.
    struct DepthRange
    {
        double near_m = 0.0; // along the view
        double far_m = 0.0;
        QMatrix4x4 view_projection; // relative to renderOriginEcef()
    };
    std::vector<DepthRange> depthRanges() const;
    bool screenRay(
        const QPointF &screen_position,
        MapGlobeScreenRay *ray) const;
    double orbitDistanceM() const;
    // Exact eye and orientation of the retained orbit rig, even when an
    // explicit eye currently overrides it. Used for seamless camera flights.
    MapGlobeEyePose orbitEyePose() const;

private:
    QMatrix4x4 matrixFrom(const GeoWgs84Ellipsoid::EcefPositionD &origin_ecef, double near_plane_m,
                          double far_plane_m, MapGlobeCameraBasis *camera_basis) const;
    void nearAndFar(double *near_plane_m, double *far_plane_m) const;
    std::optional<MapGlobeEyePose> eye_pose;
    double field_of_view_deg = 45.0;
    double nearest_m = NearestM;
    QSize viewport_size;
    double target_lon_deg = 0.0;
    double target_lat_deg = 0.0;
    double yaw_deg = 0.0;
    double pitch_deg = 55.0;
    double distance_m = 0.0;
    double vertical_offset_m = 0.0;
    double camera_collision_lift_m = 0.0;
    double vertical_exaggeration = 1.0;

    GeoWgs84Ellipsoid::EcefPositionD render_origin_ecef;
    bool render_origin_valid = false;
};

#endif // MAP_GLOBE_CAMERA_H
