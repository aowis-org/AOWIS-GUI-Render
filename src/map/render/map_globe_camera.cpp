#include "map/render/map_globe_camera.h"

#include "map/core/map_model.h"
#include "map/render/map_globe_vertical_transform.h"
#include "map/render/map_globe_walking_motion.h"
#include "map/render/map_globe_visibility_bounds.h"

#include <QtMath>

#include <cmath>

namespace
{
// A camera-origin rebase affects Globe terrain resources, not the separately
// anchored retained network geometry. The minimum keeps camera-relative
// terrain coordinates comfortably sub-centimetre, while
// updateRenderOrigin() expands it at distant zooms according to the current
// meters-per-pixel.
constexpr double GlobeRenderOriginMinimumRebaseThresholdM = 50000.0;

// Maximum tolerated float32 coordinate quantisation attributable to origin
// drift, expressed in logical screen pixels.
constexpr double GlobeRenderOriginPrecisionBudgetPx = 0.05;
constexpr double Float32FractionScale = 8388608.0; // 2^23

// Keep relief above the geometric horizon from being clipped without
// wasting depth precision on the far side of the planet.
constexpr double GlobeHorizonMarginM = 50000.0;

void globeNearFarPlanesM(
    double distance_m, const GeoWgs84Ellipsoid::EcefPositionD &eye,
    double vertical_exaggeration, double nearest_m, double *near_plane_m, double *far_plane_m)
{
    const MapGlobeVerticalTransform transform(vertical_exaggeration);
    const double visible_distance_m = MapGlobeVisibility::farVisibleDistanceM(
        {eye.x,eye.y,eye.z}, GeoWgs84Ellipsoid::EquatorialRadiusM,
        GeoWgs84Ellipsoid::PolarRadiusM,
        transform.terrainHeightM(MapGlobeVisibility::MinimumLandElevationM),
        transform.terrainHeightM(MapGlobeVisibility::MaximumLandElevationM));
    *near_plane_m = qMax(nearest_m, distance_m * 0.001);
    *far_plane_m = qMax(*near_plane_m * 10.0,
        qMax(visible_distance_m, distance_m) + GlobeHorizonMarginM);
}
}

MapGlobeCamera::MapGlobeCamera() = default;

void MapGlobeCamera::setViewportSize(const QSize &viewport_size)
{
    this->viewport_size = viewport_size;
}

void MapGlobeCamera::syncFromMapModel(const MapModel &map_model)
{
    const MapCameraViewState view = map_model.cameraViewState();
    this->eye_pose = map_model.globeViewPose();
    this->field_of_view_deg = map_model.globeFieldOfViewDeg();
    this->target_lon_deg = view.center_lon_deg;
    this->target_lat_deg = view.center_lat_deg;
    this->yaw_deg = view.globe_yaw_deg;
    this->pitch_deg = view.globe_pitch_deg;
    this->distance_m = view.globe_distance_m;
    this->vertical_offset_m = view.globe_vertical_offset_m;
    this->camera_collision_lift_m = view.globe_collision_lift_m;
    this->vertical_exaggeration = map_model.view3dVerticalExaggeration();
}

void MapGlobeCamera::updateRenderOrigin()
{
    const GeoWgs84Ellipsoid::EcefPositionD candidate =
        this->eye_pose ? this->eye_pose->eye : GeoWgs84Ellipsoid::geodeticToEcefD(
            this->target_lon_deg, this->target_lat_deg,
            this->vertical_offset_m);

    if (!this->render_origin_valid)
    {
        this->render_origin_ecef = candidate;
        this->render_origin_valid = true;
        return;
    }

    const double delta_x = candidate.x - this->render_origin_ecef.x;
    const double delta_y = candidate.y - this->render_origin_ecef.y;
    const double delta_z = candidate.z - this->render_origin_ecef.z;
    const double drift_squared_m =
        delta_x * delta_x + delta_y * delta_y + delta_z * delta_z;

    // Precision requirements are screen-relative. At close zoom the 50 km
    // floor applies; farther out, one pixel covers more metres and the origin
    // can remain fixed across proportionally larger target motion.
    const double distance_m = orbitDistanceM();
    const double viewport_height_px =
        double(qMax(1, this->viewport_size.height()));
    const double meters_per_pixel =
        2.0 * distance_m
        * std::tan(qDegreesToRadians(this->field_of_view_deg * 0.5))
        / viewport_height_px;
    const double precision_scaled_threshold_m =
        meters_per_pixel * GlobeRenderOriginPrecisionBudgetPx
        * Float32FractionScale;
    const double rebase_threshold_m = this->eye_pose
        && (this->eye_pose->ground_walk ||
            (this->eye_pose->transition_distance_m > 0.0 && distance_m <= MapGlobeWalkingMotion::NearGroundM))
        ? 1000.0
        : qMax(GlobeRenderOriginMinimumRebaseThresholdM, precision_scaled_threshold_m);
    const double threshold_squared_m =
        rebase_threshold_m * rebase_threshold_m;
    if (drift_squared_m > threshold_squared_m)
        this->render_origin_ecef = candidate;
}

GeoWgs84Ellipsoid::EcefPositionD MapGlobeCamera::renderOriginEcef() const
{
    return this->render_origin_ecef;
}

QMatrix4x4 MapGlobeCamera::viewProjectionMatrix(
    MapGlobeCameraBasis *camera_basis) const
{
    return viewProjectionMatrixForOrigin(this->render_origin_ecef, camera_basis);
}

QMatrix4x4 MapGlobeCamera::viewProjectionMatrixForOrigin(
    const GeoWgs84Ellipsoid::EcefPositionD &origin_ecef,
    MapGlobeCameraBasis *camera_basis) const
{
    double near_plane_m = 0.0;
    double far_plane_m = 0.0;
    nearAndFar(&near_plane_m, &far_plane_m);
    return matrixFrom(origin_ecef, near_plane_m, far_plane_m, camera_basis);
}

std::vector<MapGlobeCamera::DepthRange> MapGlobeCamera::depthRanges() const
{
    // How many times as far away as it begins a range may end, and up to where one is enough.
    constexpr double Share = 300.0, OneIsEnough = 1000.0;
    constexpr double Overlap = 0.995; // no gap between two of them
    double near_plane_m = 0.0;
    double far_plane_m = 0.0;
    nearAndFar(&near_plane_m, &far_plane_m);
    const double ratio = far_plane_m / near_plane_m;
    if (!(ratio > OneIsEnough) || !std::isfinite(ratio))
        return {};
    const int count = int(std::ceil(std::log(ratio) / std::log(Share)));
    const double step = std::pow(ratio, 1.0 / count);
    std::vector<DepthRange> ranges;
    for (int index = count - 1; index >= 0; --index)
    {
        DepthRange range;
        range.near_m = near_plane_m * std::pow(step, index) * (index > 0 ? Overlap : 1.0);
        range.far_m = index == count - 1 ? far_plane_m : near_plane_m * std::pow(step, index + 1);
        range.view_projection = matrixFrom(this->render_origin_ecef, range.near_m, range.far_m, nullptr);
        ranges.push_back(range);
    }
    return ranges;
}

void MapGlobeCamera::nearAndFar(double *near_plane_m, double *far_plane_m) const
{
    const double bounded_distance_m = orbitDistanceM();
    const GeoWgs84Ellipsoid::EcefPositionD eye_ecef = this->eye_pose
        ? this->eye_pose->eye
        : GeoWgs84Ellipsoid::orbitCameraEyeEcefD(this->target_lon_deg, this->target_lat_deg,
            this->yaw_deg, qBound(MapModel::MinViewGlobeFreeLookPitchDeg, this->pitch_deg, MapModel::MaxViewGlobePitchDeg),
            bounded_distance_m, this->vertical_offset_m, this->camera_collision_lift_m);
    globeNearFarPlanesM(bounded_distance_m, eye_ecef, this->vertical_exaggeration,
                       this->eye_pose ? this->nearest_m : NearestM, near_plane_m, far_plane_m);
}

QMatrix4x4 MapGlobeCamera::matrixFrom(
    const GeoWgs84Ellipsoid::EcefPositionD &origin_ecef, double near_plane_m, double far_plane_m,
    MapGlobeCameraBasis *camera_basis) const
{
    const int viewport_width = qMax(1, this->viewport_size.width());
    const int viewport_height = qMax(1, this->viewport_size.height());
    const double bounded_pitch_deg = qBound(
        MapModel::MinViewGlobeFreeLookPitchDeg, this->pitch_deg,
        MapModel::MaxViewGlobePitchDeg);
    const double bounded_distance_m = orbitDistanceM();

    QMatrix4x4 projection;
    projection.perspective(
        float(this->field_of_view_deg),
        float(viewport_width) / float(viewport_height),
        float(near_plane_m), float(far_plane_m));

    QMatrix4x4 view;
    if (this->eye_pose)
    {
        const MapGlobeEyePose &pose = *this->eye_pose;
        const QVector3D eye(float(pose.eye.x - origin_ecef.x), float(pose.eye.y - origin_ecef.y),
                            float(pose.eye.z - origin_ecef.z));
        view.rotate(pose.orientation.conjugated());
        view.translate(-eye);
        if (camera_basis != nullptr)
        {
            camera_basis->eye = eye;
            camera_basis->right = pose.orientation.rotatedVector(QVector3D(1, 0, 0));
            camera_basis->up = pose.orientation.rotatedVector(QVector3D(0, 1, 0));
        }
    }
    else
    {
        const GeoWgs84Ellipsoid::OrbitCameraBasisRelative basis =
            GeoWgs84Ellipsoid::orbitCameraBasisRelativeToOrigin(
                this->target_lon_deg, this->target_lat_deg,
                this->yaw_deg, bounded_pitch_deg, bounded_distance_m,
                this->vertical_offset_m, origin_ecef,
                this->camera_collision_lift_m);
        if (camera_basis != nullptr)
        {
            camera_basis->right = basis.right;
            camera_basis->up = basis.up;
            camera_basis->eye = basis.eye;
        }
        view.lookAt(basis.eye, basis.target, basis.up);
    }

    QMatrix4x4 result = projection;
    result *= view;
    return result;
}

bool MapGlobeCamera::screenRay(
    const QPointF &screen_position,
    MapGlobeScreenRay *ray) const
{
    MapGlobeScreenRayParameters parameters;
    parameters.eye_pose = this->eye_pose;
    parameters.target_lon_deg = this->target_lon_deg;
    parameters.target_lat_deg = this->target_lat_deg;
    parameters.yaw_deg = this->yaw_deg;
    parameters.pitch_deg = qBound(
        MapModel::MinViewGlobeFreeLookPitchDeg, this->pitch_deg,
        MapModel::MaxViewGlobePitchDeg);
    parameters.distance_m = orbitDistanceM();
    parameters.target_height_m = this->vertical_offset_m;
    parameters.collision_lift_m = this->camera_collision_lift_m;
    parameters.field_of_view_deg = this->field_of_view_deg;

    return mapGlobeBuildScreenRay(
        screen_position, this->viewport_size, parameters, ray);
}

double MapGlobeCamera::orbitDistanceM() const
{
    if (this->eye_pose && this->eye_pose->transition_distance_m > 0.0)
        return this->eye_pose->transition_distance_m;
    if (this->eye_pose && this->eye_pose->ground_walk)
        return MapGlobeWalkingMotion::ReferenceDistanceM;
    return qMax(MapModel::MinViewGlobeDistanceM, this->distance_m);
}

MapGlobeEyePose MapGlobeCamera::orbitEyePose() const
{
    const double pitch = qBound(MapModel::MinViewGlobeFreeLookPitchDeg,
        this->pitch_deg, MapModel::MaxViewGlobePitchDeg);
    const double distance = qMax(MapModel::MinViewGlobeDistanceM, this->distance_m);
    MapGlobeEyePose pose;
    pose.eye = GeoWgs84Ellipsoid::orbitCameraEyeEcefD(this->target_lon_deg,
        this->target_lat_deg, this->yaw_deg, pitch, distance,
        this->vertical_offset_m, this->camera_collision_lift_m);
    const GeoWgs84Ellipsoid::OrbitCameraBasisRelative basis = GeoWgs84Ellipsoid::orbitCameraBasisRelativeToOrigin(
        this->target_lon_deg, this->target_lat_deg, this->yaw_deg, pitch, distance,
        this->vertical_offset_m, pose.eye, this->camera_collision_lift_m);
    pose.orientation = QQuaternion::fromAxes(basis.right.normalized(), basis.up,
        -basis.forward).normalized();
    return pose;
}
