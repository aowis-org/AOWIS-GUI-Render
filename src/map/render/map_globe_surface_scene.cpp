#include "map/render/map_globe_surface_scene.h"

#include "geo/geo_web_mercator.h"
#include "map/core/map_model.h"
#include "map/data/map_terrain_tile_source.h"
#include "map/data/map_terrain_tile.h"
#include "map/render/map_globe_vertical_transform.h"
#include "map/render/map_globe_visibility_bounds.h"
#include "map/render/map_globe_walk_coverage.h"
#include "map/render/map_globe_terrain_error_lod.h"
#include "map/render/map_render_diagnostics.h"

#include <QByteArray>

#include <QHash>
#include <QString>
#include <QVector3D>
#include <QtMath>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <utility>

namespace
{
// Process-local benchmark override, read once. Normal rendering keeps the
// existing floor. No changes to the visibility tests or tile budgets.
double configuredMinimumForeshortening()
{
    static const double minimum = [] {
        const QByteArray raw = qgetenv("AOWIS_GLOBE_MIN_FORESHORTENING");
        if (raw.isEmpty())
            return MapGlobeQuadtreeMinimumForeshortening;
        bool ok = false;
        const double value = raw.toDouble(&ok);
        if (!ok || !std::isfinite(value)
            || value < MapGlobeQuadtreeMinimumForeshortening || value > 1.0)
        {
            qWarning() << "Invalid AOWIS_GLOBE_MIN_FORESHORTENING; using"
                       << MapGlobeQuadtreeMinimumForeshortening;
            return MapGlobeQuadtreeMinimumForeshortening;
        }
        qInfo() << "Globe benchmark minimum foreshortening:" << value;
        return value;
    }();
    return minimum;
}

constexpr int GlobeQuadtreeRootZoom = 0;
constexpr double GlobeQuadtreeSubdivideScreenPx = 512.0;
constexpr double GlobeQuadtreeMergeScreenPx = 256.0;
constexpr int GlobeQuadtreeMaxVisitedNodes = 20000;
// Slack around the exact view cone (quadtreeNodeInViewCone()): the leaves
// are selected again every frame, so this only prefetches tiles about to
// rotate into view. It was 0.5 while the cone ignored the aspect ratio;
// every extra leaf costs a mesh, imagery and atlas space.
constexpr double GlobeQuadtreeViewConeMarginRad = 0.1;
constexpr int GlobeQuadtreeViewConeCullMinZoom = 2;

bool terrainDatumUsable(MapTerrainVerticalDatum datum)
{
    return datum == MapTerrainVerticalDatum::Wgs84Ellipsoid
        || datum == MapTerrainVerticalDatum::Egm96
        || datum == MapTerrainVerticalDatum::Egm2008;
}

// Closed-form WGS84 geodetic -> ECEF, the same formula GeographicLib
// evaluates, without its exact-degree trigonometry (sub-millimetre apart):
// the bounding spheres need ten conversions per visited node, every frame.
QVector3D boundsEcef(double lon_deg, double lat_deg, double height_m)
{
    constexpr double SemiMajorM = GeoWgs84Ellipsoid::EquatorialRadiusM;
    constexpr double Flattening = 1.0 / GeoWgs84Ellipsoid::FlatteningInverse;
    constexpr double EccentricitySquared = Flattening * (2.0 - Flattening);
    const double lat_rad = qDegreesToRadians(lat_deg);
    const double lon_rad = qDegreesToRadians(lon_deg);
    const double sin_lat = std::sin(lat_rad);
    const double cos_lat = std::cos(lat_rad);
    const double prime_vertical_m = SemiMajorM / std::sqrt(1.0 - EccentricitySquared * sin_lat * sin_lat);
    const double horizontal_m = (prime_vertical_m + height_m) * cos_lat;
    return QVector3D(float(horizontal_m * std::cos(lon_rad)), float(horizontal_m * std::sin(lon_rad)),
                     float((prime_vertical_m * (1.0 - EccentricitySquared) + height_m) * sin_lat));
}

void quadtreeNodeBoundingSphere(
    int zoom,
    int tile_x,
    int tile_y,
    double reference_elevation_m,
    QVector3D *center,
    double *radius_m)
{
    if (center == nullptr || radius_m == nullptr)
        return;

    if (zoom <= 1)
    {
        *center = QVector3D(0.0f, 0.0f, 0.0f);
        *radius_m = GeoWgs84Ellipsoid::EquatorialRadiusM
            + qMax(0.0, reference_elevation_m);
        return;
    }

    const double lon0 = GeoWebMercator::tileXToLon(double(tile_x), zoom);
    const double lon1 = GeoWebMercator::tileXToLon(double(tile_x + 1), zoom);
    const double lat0 = GeoWebMercator::tileYToLat(double(tile_y), zoom);
    const double lat1 = GeoWebMercator::tileYToLat(double(tile_y + 1), zoom);
    const double lon_mid = 0.5 * (lon0 + lon1);
    const double lat_mid = 0.5 * (lat0 + lat1);

    const QVector3D samples[5] = {
        boundsEcef(lon0, lat0, reference_elevation_m),
        boundsEcef(lon1, lat0, reference_elevation_m),
        boundsEcef(lon0, lat1, reference_elevation_m),
        boundsEcef(lon1, lat1, reference_elevation_m),
        boundsEcef(lon_mid, lat_mid, reference_elevation_m),
    };

    constexpr int SampleCount = int(sizeof(samples) / sizeof(samples[0]));
    QVector3D centroid(0.0f, 0.0f, 0.0f);
    for (const QVector3D &sample : samples)
        centroid += sample;
    centroid /= float(SampleCount);

    double max_distance = 0.0;
    for (const QVector3D &sample : samples)
        max_distance = qMax(max_distance, double((sample - centroid).length()));

    *center = centroid;
    *radius_m = max_distance;
}

// DEM tiles looked up during one leaf selection, by position. A repository
// lookup builds a string key; the selection asks for the same tiles over and
// over (nodes beyond the DEM zoom share their terrain tile, every uncached
// node walks the same ancestors), which cost up to 16 ms per frame.
class TerrainTileLookup
{
public:
    TerrainTileLookup(const MapTerrainTileSource *terrain_repository,
                      const MapGlobeTerrainLevels &terrain_levels)
        : terrain_repository(terrain_repository),
          terrain_levels(terrain_levels)
    {
    }

    const MapGlobeTerrainLevels &levels() const
    {
        return this->terrain_levels;
    }

    const MapTerrainTile *tile(int zoom, quint32 x, quint32 y)
    {
        const quint64 key = MapGlobeSurfaceScene::positionKey(zoom, int(x), int(y));
        QHash<quint64, const MapTerrainTile *>::const_iterator found = this->tiles.constFind(key);
        if (found == this->tiles.cend())
        {
            found = this->tiles.insert(
                key, this->terrain_repository->tile(this->terrain_levels.dataset, zoom, x, y));
        }
        return found.value();
    }

private:
    const MapTerrainTileSource *terrain_repository = nullptr;
    const MapGlobeTerrainLevels &terrain_levels;
    QHash<quint64, const MapTerrainTile *> tiles;
};

// Include relief even above the minimum DEM zoom: an ancestor may contain
// descendants with mountains. Cached averaged elevations cannot bound finer
// terrain; only the native grid reused by every descendant can tighten the
// physical envelope. Missing or partial metadata must never shrink it.
MapGlobeVisibility::ElevationRange cachedTerrainElevationRange(
    int zoom, int tile_x, int tile_y, TerrainTileLookup *terrain_tiles)
{
    using namespace MapGlobeVisibility;
    const int terrain_zoom = terrain_tiles->levels().terrainZoomForImageryZoom(zoom);
    for (int candidate_zoom = terrain_zoom;
         candidate_zoom >= terrain_tiles->levels().minimum_zoom;
         --candidate_zoom)
    {
        const int shift = zoom - candidate_zoom;
        const MapTerrainTile *tile = terrain_tiles->tile(
            candidate_zoom, quint32(tile_x) >> shift, quint32(tile_y) >> shift);
        if (tile != nullptr && terrainDatumUsable(tile->vertical_datum))
            return terrainRange(candidate_zoom == terrain_tiles->levels().maximum_zoom,
                                tile->minimum_elevation_m, tile->maximum_elevation_m,
                                tile->source_statistics);
    }
    return terrainRange(false, 0.0, 0.0, std::nullopt);
}

// A visibility sphere must contain the full geographic patch, not just its
// five sampled points. For z>=2, bound its geodetic angular radius and use
// the largest WGS84 principal radius of curvature (a*a/b). The additional
// half height range covers all elevations along the surface normals. Unlike
// the visibility sphere, the LOD sphere deliberately retains the old formula.
void quadtreeNodeVisibilityBoundingSphere(
    int zoom, int tile_x, int tile_y, TerrainTileLookup *terrain_tiles,
    double vertical_exaggeration, QVector3D *center, double *radius_m)
{
    using namespace MapGlobeVisibility;
    const MapGlobeVerticalTransform transform(vertical_exaggeration);
    const ElevationRange range = terrain_tiles
        ? cachedTerrainElevationRange(zoom, tile_x, tile_y, terrain_tiles)
        : ElevationRange{};
    const double low = transform.terrainHeightM(range.minimum);
    const double high = transform.terrainHeightM(range.maximum);
    constexpr double a = GeoWgs84Ellipsoid::EquatorialRadiusM;
    constexpr double b = GeoWgs84Ellipsoid::PolarRadiusM;
    if (zoom <= 1)
    {
        *center = QVector3D{};
        *radius_m = a + std::max(0.0,high) + EcefPaddingM;
        return;
    }
    const double lon0 = GeoWebMercator::tileXToLon(double(tile_x), zoom);
    const double lon1 = GeoWebMercator::tileXToLon(double(tile_x+1), zoom);
    const double lat0 = GeoWebMercator::tileYToLat(double(tile_y), zoom);
    const double lat1 = GeoWebMercator::tileYToLat(double(tile_y+1), zoom);
    const double mid = (low+high)*0.5;
    *center = boundsEcef((lon0+lon1)*0.5, (lat0+lat1)*0.5, mid);
    *radius_m = (a*a/b + std::abs(mid)) * patchAngularRadius(
        qDegreesToRadians(lat0), qDegreesToRadians(lat1), qDegreesToRadians((lon1-lon0)*0.5))
        + (high-low)*0.5 + EcefPaddingM;
}

bool quadtreeNodeOccludedByHorizon(
    const QVector3D &node_center, double node_radius_m,
    const QVector3D &eye, bool terrain_enabled, double vertical_exaggeration)
{
    const MapGlobeVerticalTransform transform(vertical_exaggeration);
    const double depth = terrain_enabled
        ? -transform.terrainHeightM(MapGlobeVisibility::MinimumLandElevationM) : 0.0;
    return MapGlobeVisibility::sphereOccluded(
        {eye.x(),eye.y(),eye.z()}, {node_center.x(),node_center.y(),node_center.z()},
        node_radius_m, GeoWgs84Ellipsoid::EquatorialRadiusM,
        GeoWgs84Ellipsoid::PolarRadiusM, depth);
}

// view_cone_half_angle_rad: the frustum's half-angle around the view axis
// at its corners (the vertical half FOV widened by the aspect ratio). A
// sphere meets the cone when its centre direction is off the axis by at most
// that half-angle plus its own angular radius asin(r / d), also when the
// centre lies behind the eye (a large node can reach into a frustum corner
// from there).
bool quadtreeNodeInViewCone(
    const QVector3D &node_center,
    double node_radius_m,
    const GeoWgs84Ellipsoid::OrbitCameraBasis &camera_basis,
    double view_cone_half_angle_rad)
{
    const QVector3D to_node = node_center - camera_basis.eye;
    const double distance = double(to_node.length());
    if (distance <= node_radius_m)
        return true;

    const double forward_component = double(
        QVector3D::dotProduct(to_node, camera_basis.forward));
    const double angular_radius_rad = std::asin(node_radius_m / distance);
    const double view_angle_rad = std::acos(
        qBound(-1.0, forward_component / distance, 1.0));
    return view_angle_rad
        <= view_cone_half_angle_rad + angular_radius_rad + GlobeQuadtreeViewConeMarginRad;
}

double quadtreeNodeProjectedSizePx(
    const QVector3D &node_center,
    double node_radius_m,
    const GeoWgs84Ellipsoid::OrbitCameraBasis &camera_basis,
    double viewport_height_px,
    double tan_half_fov)
{
    const double center_distance_m =
        double((node_center - camera_basis.eye).length());
    if (center_distance_m <= node_radius_m + 1e-6)
        return std::numeric_limits<double>::infinity();

    const double tangent_distance_m = std::sqrt(qMax(
        1e-12,
        center_distance_m * center_distance_m - node_radius_m * node_radius_m));
    const double projected_diameter = 2.0 * node_radius_m / tangent_distance_m;
    return projected_diameter * (viewport_height_px / (2.0 * tan_half_fov));
}

// Separate hysteresis: an error-only split must not lower the imagery
// threshold next frame. The extra split cap bounds geometry workload.
struct ErrorRefinement
{
    double threshold_px;
    const QSet<quint64> &previous;
    QSet<quint64> current;
    int splits = 0;
    int unavailable = 0;
    int partial = 0;
    int deferred = 0;
    MapGlobeTerrainErrorLod::CandidateQueue candidates;
};

void enqueueTerrainErrorCandidate(int zoom, int x, int y, std::size_t leaf_index,
    const QVector3D &center, double radius_m, const QVector3D &eye,
    TerrainTileLookup *tiles, double viewport_height_px, double tan_half_fov,
    double vertical_exaggeration, ErrorRefinement &refinement)
{
    using namespace MapGlobeTerrainErrorLod;
    const int dem_zoom = tiles->levels().terrainZoomForImageryZoom(zoom);
    if (dem_zoom < 0 || dem_zoom >= tiles->levels().maximum_zoom)
        return; // no current DEM, or already at native grid resolution
    const int shift = zoom - dem_zoom;
    const MapTerrainTile *tile = tiles->tile(dem_zoom, quint32(x) >> shift, quint32(y) >> shift);
    const std::optional<double> error = tile && terrainDatumUsable(tile->vertical_datum)
        ? observedErrorM(tile->geometric_error) : std::nullopt;
    if (!error)
    {
        ++refinement.unavailable;
        return; // ordinary leaf requests this DEM; revisit after it arrives
    }
    if (partial(*tile->geometric_error))
        ++refinement.partial; // positive evidence is useful, not proof of accuracy
    const double px = projectedErrorPx(*error, double((center-eye).length()), radius_m,
        viewport_height_px, tan_half_fov, vertical_exaggeration);
    const quint64 key = MapGlobeSurfaceScene::positionKey(zoom, x, y);
    if (!needsSplit(refinement.threshold_px, px, refinement.previous.contains(key)))
        return;
    const QVector3D to_eye = eye - center;
    const double distance = double(to_eye.length());
    const double radial_length = double(center.length());
    const double facing = distance > 1e-6 && radial_length > 1e-6
        ? std::abs(double(QVector3D::dotProduct(to_eye, center)) / (distance * radial_length))
        : 1.0;
    const Aowis::TerrainWire::TerrainGeometricError &residual = *tile->geometric_error;
    const double priority = refinementPriorityPx(residual.maximum_underestimation_m,
        residual.maximum_overestimation_m, distance, radius_m, viewport_height_px,
        tan_half_fov, vertical_exaggeration, facing);
    if (std::isfinite(priority) && priority > 0.0)
        refinement.candidates.push({priority, key, leaf_index});
}

struct QuadtreeChild
{
    int x = 0;
    int y = 0;
    double distance_sq = 0.0;
    QVector3D visibility_center;
    double visibility_radius_m = 0.0;
};

bool visibleNode(int zoom, const QVector3D &center, double radius_m,
                 const GeoWgs84Ellipsoid::OrbitCameraBasis &camera,
                 bool terrain_enabled, double vertical_exaggeration, double view_cone_half_angle_rad)
{
    return !quadtreeNodeOccludedByHorizon(center, radius_m, camera.eye,
                                         terrain_enabled, vertical_exaggeration)
        && (zoom < GlobeQuadtreeViewConeCullMinZoom
            || quadtreeNodeInViewCone(center, radius_m, camera, view_cone_half_angle_rad));
}

#ifdef AOWIS_RENDER_HAS_PHYSICS
// First reserve complete nearby coverage, independently of visibility.
// If a high magnification would produce too many leaves, retry with a
// coarser projected-size threshold rather than truncating the footprint.
bool collectWalkingLeaves(
    int zoom, int x, int y, const MapGlobeWalkCoverage &coverage,
    const GeoWgs84Ellipsoid::OrbitCameraBasis &camera,
    double viewport_height_px, double tan_half_fov, double minimum_foreshortening,
    double threshold_scale, QVector<MapGlobeQuadtreeLeaf> &leaves, QSet<quint64> &splits, QSet<quint64> &protected_keys)
{
    if (!coverage.intersects(zoom, x, y))
        return true;
    const quint64 key = MapGlobeSurfaceScene::positionKey(zoom, x, y);
    QVector3D center;
    double radius = 0.0;
    quadtreeNodeBoundingSphere(zoom, x, y, 0.0, &center, &radius);
    const double projected_size = quadtreeNodeProjectedSizePx(
        center, radius, camera, viewport_height_px, tan_half_fov)
        * mapGlobeQuadtreeNodeForeshortening(center, radius, camera.eye, minimum_foreshortening);
    // A fixed threshold is independent of the visible traversal's
    // hysteresis, so a change of heading cannot change the protected grid.
    const double threshold = threshold_scale * GlobeQuadtreeSubdivideScreenPx;
    const bool split = zoom < MapModel::MaxTileZoom
        && (zoom < coverage.minimumZoom(MapModel::MaxTileZoom) || projected_size > threshold);
    if (!split)
    {
        if (std::size_t(leaves.size()) >= MapGlobeWalkCoverage::MaximumLeaves)
            return false;
        leaves.append(MapGlobeQuadtreeLeaf{zoom, x, y, zoom, true});
        protected_keys.insert(key);
        return true;
    }
    splits.insert(key);
    for (int dy = 0; dy < 2; ++dy)
        for (int dx = 0; dx < 2; ++dx)
            if (!collectWalkingLeaves(zoom + 1, 2*x + dx, 2*y + dy, coverage,
                    camera, viewport_height_px, tan_half_fov, minimum_foreshortening,
                    threshold_scale, leaves, splits, protected_keys))
                return false;
    return true;
}
#endif

// visibility_node_center / _radius_m: the node's
// quadtreeNodeVisibilityBoundingSphere(), computed by the caller (the parent
// needs it anyway to order its children).
void collectQuadtreeLeaves(
    int zoom,
    int tile_x,
    int tile_y,
    const QVector3D &visibility_node_center,
    double visibility_node_radius_m,
    const GeoWgs84Ellipsoid::OrbitCameraBasis &visibility_camera_basis,
    const GeoWgs84Ellipsoid::OrbitCameraBasis &lod_camera_basis,
    TerrainTileLookup *terrain_tiles,
    double vertical_exaggeration,
    double viewport_height_px,
    double tan_half_fov,
    double view_cone_half_angle_rad,
    double minimum_foreshortening,
    const QSet<quint64> &previously_subdivided_nodes,
    QSet<quint64> *currently_subdivided_nodes,
    QVector<MapGlobeQuadtreeLeaf> *leaves,
    int *visit_budget,
    ErrorRefinement *error_refinement,
    const QSet<quint64> &walking_leaves,
    const QSet<quint64> &walking_splits)
{
    if (leaves == nullptr || visit_budget == nullptr
        || *visit_budget <= 0
        || leaves->size() >= MapGlobeSurfaceScene::MaximumLeafCount)
    {
        return;
    }
    --(*visit_budget);
    const quint64 position_key = MapGlobeSurfaceScene::positionKey(zoom, tile_x, tile_y);
    // Already reserved by the walking pass. Never overlap it with a
    // coarser ordinary leaf or subdivide its protected topology.
    if (walking_leaves.contains(position_key))
        return;

    if (!visibleNode(zoom, visibility_node_center, visibility_node_radius_m,
                     visibility_camera_basis, terrain_tiles != nullptr,
                     vertical_exaggeration, view_cone_half_angle_rad))
        return;

    QVector3D lod_node_center;
    double lod_node_radius_m = 0.0;
    quadtreeNodeBoundingSphere(
        zoom, tile_x, tile_y, 0.0, &lod_node_center, &lod_node_radius_m);
    const double projected_size_px = quadtreeNodeProjectedSizePx(
        lod_node_center,
        lod_node_radius_m,
        lod_camera_basis,
        viewport_height_px,
        tan_half_fov)
        * mapGlobeQuadtreeNodeForeshortening(lod_node_center, lod_node_radius_m,
                                               lod_camera_basis.eye, minimum_foreshortening);
    const bool was_subdivided = previously_subdivided_nodes.contains(
        MapGlobeSurfaceScene::positionKey(zoom, tile_x, tile_y));
    const double subdivide_threshold_px = was_subdivided
        ? GlobeQuadtreeMergeScreenPx
        : GlobeQuadtreeSubdivideScreenPx;
    const bool can_subdivide = zoom < MapModel::MaxTileZoom;

    const bool imagery_split = can_subdivide
        && (walking_splits.contains(position_key) || projected_size_px > subdivide_threshold_px);
    if (!imagery_split)
    {
        if (can_subdivide && terrain_tiles && error_refinement)
            enqueueTerrainErrorCandidate(zoom, tile_x, tile_y, std::size_t(leaves->size()),
                visibility_node_center, visibility_node_radius_m, visibility_camera_basis.eye,
                terrain_tiles, viewport_height_px, tan_half_fov, vertical_exaggeration, *error_refinement);
        leaves->append(MapGlobeQuadtreeLeaf{zoom, tile_x, tile_y, zoom});
        return;
    }

    if (imagery_split && currently_subdivided_nodes != nullptr)
    {
        currently_subdivided_nodes->insert(
            MapGlobeSurfaceScene::positionKey(zoom, tile_x, tile_y));
    }

    const int child_zoom = zoom + 1;
    const int child_tile_span = 1 << child_zoom;
    const int child_x = tile_x * 2;
    const int child_y = tile_y * 2;
    QuadtreeChild children[4];
    int child_count = 0;
    for (int dx = 0; dx < 2; ++dx)
    {
        for (int dy = 0; dy < 2; ++dy)
        {
            const int cy = child_y + dy;
            if (cy < 0 || cy >= child_tile_span)
                continue;

            QVector3D child_center;
            double child_radius_m = 0.0;
            quadtreeNodeVisibilityBoundingSphere(
                child_zoom,
                child_x + dx,
                cy,
                terrain_tiles,
                vertical_exaggeration,
                &child_center,
                &child_radius_m);
            children[child_count] = QuadtreeChild{
                child_x + dx,
                cy,
                double((child_center - visibility_camera_basis.eye).lengthSquared()),
                child_center,
                child_radius_m};
            ++child_count;
        }
    }

    std::sort(
        children,
        children + child_count,
        [](const QuadtreeChild &first, const QuadtreeChild &second)
        {
            return first.distance_sq < second.distance_sq;
        });

    for (int index = 0; index < child_count; ++index)
    {
        collectQuadtreeLeaves(
            child_zoom,
            children[index].x,
            children[index].y,
            children[index].visibility_center,
            children[index].visibility_radius_m,
            visibility_camera_basis,
            lod_camera_basis,
            terrain_tiles,
            vertical_exaggeration,
            viewport_height_px,
            tan_half_fov,
            view_cone_half_angle_rad,
            minimum_foreshortening,
            previously_subdivided_nodes,
            currently_subdivided_nodes,
            leaves,
            visit_budget, error_refinement, walking_leaves, walking_splits);
    }
}
// Start from a complete ordinary selection. Each candidate owns exactly one
// leaf slot; replace it with the first visible child and append the others.
// No partial replacements, and no change to ordinary imagery hysteresis.
void refineTerrainLeaves(QVector<MapGlobeQuadtreeLeaf> &leaves, int &visit_budget,
                         TerrainTileLookup *tiles,
                         const GeoWgs84Ellipsoid::OrbitCameraBasis &camera,
                         double vertical_exaggeration, double viewport_height_px,
                         double tan_half_fov, double view_cone_half_angle_rad,
                         ErrorRefinement &refinement)
{
    using namespace MapGlobeTerrainErrorLod;
    while (!refinement.candidates.empty() && refinement.splits < MaximumExtraSplits)
    {
        // Every attempted split visits four children. Preserve the baseline
        // coverage if the ordinary traversal left insufficient capacity.
        if (visit_budget < 4 || leaves.size() >= MapGlobeSurfaceScene::MaximumLeafCount)
            break;
        const Candidate candidate = refinement.candidates.top();
        refinement.candidates.pop();
        const MapGlobeQuadtreeLeaf parent = leaves.at(qsizetype(candidate.leaf_index));
        const int z = parent.zoom + 1;
        QuadtreeChild children[4];
        int count = 0;
        visit_budget -= 4;
        for (int dx = 0; dx < 2; ++dx)
        {
            for (int dy = 0; dy < 2; ++dy)
            {
                const int x = parent.tile_x * 2 + dx;
                const int y = parent.tile_y * 2 + dy;
                QVector3D center;
                double radius_m = 0.0;
                quadtreeNodeVisibilityBoundingSphere(z, x, y, tiles,
                    vertical_exaggeration, &center, &radius_m);
                if (visibleNode(z, center, radius_m, camera, true,
                                vertical_exaggeration, view_cone_half_angle_rad))
                    children[count++] = {x, y, 0.0, center, radius_m};
            }
        }
        if (count == 0) continue; // retain parent if all children were culled
        if (!replacementFits(std::size_t(leaves.size()), std::size_t(count),
                             MapGlobeSurfaceScene::MaximumLeafCount))
        {
            ++refinement.deferred;
            continue; // another candidate may fit
        }
        ++refinement.splits;
        refinement.current.insert(candidate.key);
        for (int i = 0; i < count; ++i)
        {
            const QuadtreeChild &child = children[i];
            const MapGlobeQuadtreeLeaf leaf{z, child.x, child.y, parent.imagery_zoom};
            const std::size_t slot = i == 0 ? candidate.leaf_index : std::size_t(leaves.size());
            if (i == 0) leaves[qsizetype(slot)] = leaf;
            else leaves.append(leaf);
            if (z < MapModel::MaxTileZoom)
                enqueueTerrainErrorCandidate(z, child.x, child.y, slot,
                    child.visibility_center, child.visibility_radius_m, camera.eye, tiles,
                    viewport_height_px, tan_half_fov, vertical_exaggeration, refinement);
        }
    }
    refinement.deferred += int(refinement.candidates.size());
}

}

double MapGlobeSurfaceScene::configuredTerrainErrorThresholdPx()
{
    static const double threshold = [] {
        const QByteArray raw = qgetenv("AOWIS_GLOBE_TERRAIN_ERROR_PX");
        if (raw.isEmpty()) return 0.0;
        bool ok = false;
        const double value = raw.toDouble(&ok);
        if (!ok || !std::isfinite(value) || value < 0.0 || (value > 0.0 && value < 0.5))
        {
            qWarning() << "Invalid AOWIS_GLOBE_TERRAIN_ERROR_PX; using 0 (disabled)";
            return 0.0;
        }
        return value;
    }();
    return threshold;
}

QVector<MapGlobeQuadtreeLeaf> MapGlobeSurfaceScene::selectVisibleLeaves(
    const MapModel &map_model,
    const QSize &viewport_size,
    const MapTerrainTileSource *terrain_repository,
    const MapGlobeTerrainLevels &terrain_levels)
{
    QVector<MapGlobeQuadtreeLeaf> leaves;
    if (!viewport_size.isValid())
        return leaves;

    const MapRenderDiagnostics::Scope timing(MapRenderDiagnostics::Counter::GlobeLeafSelection);
    const double pitch_deg = qBound(
        MapModel::MinViewGlobeFreeLookPitchDeg,
        map_model.viewGlobePitchDeg(),
        MapModel::MaxViewGlobePitchDeg);
    const double distance_m = qMax(
        MapModel::MinViewGlobeDistanceM,
        map_model.viewGlobeDistanceM());

    GeoWgs84Ellipsoid::OrbitCameraBasis visibility_camera_basis =
        GeoWgs84Ellipsoid::orbitCameraBasis(
            map_model.centerLon(),
            map_model.centerLat(),
            map_model.viewGlobeYawDeg(),
            pitch_deg,
            distance_m,
            map_model.viewGlobeVerticalOffsetM(),
            map_model.viewGlobeCameraCollisionLiftM());

    GeoWgs84Ellipsoid::OrbitCameraBasis lod_camera_basis =
        GeoWgs84Ellipsoid::orbitCameraBasis(
            map_model.centerLon(),
            map_model.centerLat(),
            map_model.viewGlobeYawDeg(),
            pitch_deg,
            distance_m);
    if (map_model.globeViewPose())
    {
        const MapGlobeEyePose &pose = *map_model.globeViewPose();
        visibility_camera_basis.eye = QVector3D(float(pose.eye.x), float(pose.eye.y), float(pose.eye.z));
        visibility_camera_basis.forward = pose.orientation.rotatedVector(QVector3D(0, 0, -1));
        visibility_camera_basis.right = pose.orientation.rotatedVector(QVector3D(1, 0, 0));
        visibility_camera_basis.up = pose.orientation.rotatedVector(QVector3D(0, 1, 0));
        lod_camera_basis = visibility_camera_basis;
    }
    const double viewport_height_px = double(qMax(1, viewport_size.height()));
    const double half_fov_rad = qDegreesToRadians(
        map_model.globeFieldOfViewDeg() * 0.5);
    const double tan_half_fov = std::tan(half_fov_rad);
    // The view cone must contain the whole frustum, i.e. its corners. The
    // vertical half FOV alone culled visible terrain at the left and right
    // edges of wide viewports (21:9, a wide map pane: at 3:1 the side edges
    // are 51 degrees off axis, the corners 53).
    const double aspect = double(qMax(1, viewport_size.width())) / viewport_height_px;
    const double view_cone_half_angle_rad = std::atan(tan_half_fov * std::hypot(1.0, aspect));

    QSet<quint64> currently_subdivided_nodes;
    QSet<quint64> walking_leaves;
    QSet<quint64> walking_splits;
#ifdef AOWIS_RENDER_HAS_PHYSICS
    if (map_model.globeEyePose() && map_model.globeEyePose()->ground_walk)
    {
        double lon = 0.0, lat = 0.0;
        if (GeoWgs84Ellipsoid::ecefToGeodetic(map_model.globeEyePose()->eye, &lon, &lat)
            && std::isfinite(lon) && std::isfinite(lat)
            && std::abs(lat) <= GeoWebMercator::MaximumLatitude)
        {
            const std::optional<MapGlobeWalkCoverage> coverage = MapGlobeWalkCoverage::fromMercator(
                GeoWebMercator::lonToTileX(lon, 0), GeoWebMercator::latToTileY(lat, 0),
                GeoWebMercator::metersPerPixel(lat, 0) * GeoWebMercator::TileSize);
            if (coverage)
            {
                const double foreshortening = this->benchmark_foreshortening.value_or(configuredMinimumForeshortening());
                const double way_east_m = map_model.globeEyePose()->way_east_m, way_north_m = map_model.globeEyePose()->way_north_m;
                // The ground ahead only if it does not make that around him coarser.
                bool complete = (way_east_m != 0.0 || way_north_m != 0.0)
                    && collectWalkingLeaves(0, 0, 0, coverage->along(way_east_m, way_north_m), lod_camera_basis,
                                            viewport_height_px, tan_half_fov, foreshortening, 1.0,
                                            leaves, walking_splits, walking_leaves);
                for (double scale : {1.0, 2.0, 4.0, 8.0, 16.0, 32.0,
                                      std::numeric_limits<double>::infinity()})
                {
                    if (complete)
                        break;
                    leaves.clear();
                    walking_leaves.clear();
                    walking_splits.clear();
                    if (collectWalkingLeaves(0, 0, 0, *coverage, lod_camera_basis,
                            viewport_height_px, tan_half_fov, foreshortening, scale,
                            leaves, walking_splits, walking_leaves))
                    {
                        complete = true;
                        break;
                    }
                }
                // Never publish a partial footprint at extreme input.
                if (!complete)
                {
                    leaves.clear();
                    walking_leaves.clear();
                    walking_splits.clear();
                }
                // Terrain build budgets process earlier leaves first.
                std::sort(leaves.begin(), leaves.end(), [&](const MapGlobeQuadtreeLeaf &a,
                                                           const MapGlobeQuadtreeLeaf &b) {
                    const double da = coverage->distanceM(a.zoom, a.tile_x, a.tile_y);
                    const double db = coverage->distanceM(b.zoom, b.tile_x, b.tile_y);
                    return da != db ? da < db
                        : positionKey(a.zoom, a.tile_x, a.tile_y) < positionKey(b.zoom, b.tile_x, b.tile_y);
                });
                currently_subdivided_nodes = walking_splits;
            }
        }
    }
#endif
    int visit_budget = GlobeQuadtreeMaxVisitedNodes;
    TerrainTileLookup terrain_tile_lookup(terrain_repository, terrain_levels);
    TerrainTileLookup *terrain_tiles = terrain_repository != nullptr && terrain_levels.enabled()
        ? &terrain_tile_lookup
        : nullptr;
    QVector3D root_center;
    double root_radius_m = 0.0;
    quadtreeNodeVisibilityBoundingSphere(
        GlobeQuadtreeRootZoom, 0, 0, terrain_tiles, map_model.view3dVerticalExaggeration(),
        &root_center, &root_radius_m);
    ErrorRefinement refinement{this->benchmark_terrain_error.value_or(configuredTerrainErrorThresholdPx()),
                               this->previously_error_subdivided_nodes, {}, 0, 0, 0, 0, {}};
    const std::function<void(ErrorRefinement *)> collect = [&](ErrorRefinement *error) {
        collectQuadtreeLeaves(
            GlobeQuadtreeRootZoom,
            0,
            0,
            root_center,
            root_radius_m,
            visibility_camera_basis,
            lod_camera_basis,
            terrain_tiles,
            map_model.view3dVerticalExaggeration(),
            viewport_height_px,
            tan_half_fov,
            view_cone_half_angle_rad,
            this->benchmark_foreshortening.value_or(configuredMinimumForeshortening()),
            this->previously_subdivided_quadtree_nodes,
            &currently_subdivided_nodes,
            &leaves,
            &visit_budget, error, walking_leaves, walking_splits);
    };
    collect(refinement.threshold_px > 0.0 && terrain_tiles ? &refinement : nullptr);
    if (refinement.threshold_px > 0.0 && terrain_tiles)
        refineTerrainLeaves(leaves, visit_budget, terrain_tiles, visibility_camera_basis,
                            map_model.view3dVerticalExaggeration(), viewport_height_px,
                            tan_half_fov, view_cone_half_angle_rad, refinement);
    MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::GlobeTerrainErrorSplits, quint64(refinement.splits));
    MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::GlobeTerrainErrorUnavailable, quint64(refinement.unavailable));
    MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::GlobeTerrainErrorPartial, quint64(refinement.partial));
    MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::GlobeTerrainErrorDeferred, quint64(refinement.deferred));
    this->previously_error_subdivided_nodes = std::move(refinement.current);

    MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::GlobeVisitedNodes,
                              GlobeQuadtreeMaxVisitedNodes - visit_budget);
    if (visit_budget <= 0)
        MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::GlobeVisitBudgetReached);
    if (leaves.size() >= MaximumLeafCount)
        MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::GlobeLeafBudgetReached);

    this->previously_subdivided_quadtree_nodes =
        std::move(currently_subdivided_nodes);

    if (leaves.isEmpty())
    {
        const int fallback_zoom = qBound(
            0,
            int(std::lround(map_model.viewGlobeImageryZoomLevel(viewport_size))),
            MapModel::MaxTileZoom);
        const int fallback_tile_span = 1 << fallback_zoom;
        const int fallback_x = qBound(
            0,
            int(std::floor(GeoWebMercator::lonToTileX(
                GeoWebMercator::normalizeLongitude(map_model.centerLon()),
                fallback_zoom))),
            fallback_tile_span - 1);
        const int fallback_y = qBound(
            0,
            int(std::floor(GeoWebMercator::latToTileY(
                map_model.centerLat(), fallback_zoom))),
            fallback_tile_span - 1);
        leaves.append(MapGlobeQuadtreeLeaf{
            fallback_zoom, fallback_x, fallback_y, fallback_zoom});
    }

    if (MapRenderDiagnostics::enabled())
    {
        QSet<quint64> imagery_targets;
        imagery_targets.reserve(leaves.size());
        quint64 terrain_only_leaves = 0;
        for (const MapGlobeQuadtreeLeaf &leaf : leaves)
        {
            const int delta = leaf.zoom - leaf.imagery_zoom;
            imagery_targets.insert(positionKey(leaf.imagery_zoom,
                leaf.tile_x >> delta, leaf.tile_y >> delta));
            if (delta > 0)
                ++terrain_only_leaves;
        }
        MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::GlobeImageryTargets,
                                  quint64(imagery_targets.size()));
        MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::GlobeTerrainOnlyLeaves,
                                  terrain_only_leaves);
    }
    MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::GlobeSelectedLeaves, quint64(leaves.size()));
    return leaves;
}

void MapGlobeSurfaceScene::clearVisibilityHistory()
{
    this->previously_subdivided_quadtree_nodes.clear();
    this->previously_error_subdivided_nodes.clear();
}

quint64 MapGlobeSurfaceScene::positionKey(int zoom, int tile_x, int tile_y)
{
    return (quint64(quint32(zoom)) << 48)
        | (quint64(quint32(tile_x)) << 24)
        | quint64(quint32(tile_y));
}
