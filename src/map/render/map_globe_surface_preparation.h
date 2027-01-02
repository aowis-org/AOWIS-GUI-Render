#ifndef MAP_GLOBE_SURFACE_PREPARATION_H
#define MAP_GLOBE_SURFACE_PREPARATION_H

#include "geo/geo_wgs84_ellipsoid.h"
#include "map/render/map_globe_surface_vertex.h"
#include "map/render/map_globe_collision_mesh.h"
#include "map/render/map_globe_surface_scene.h"
#include "map/render/map_globe_terrain_levels.h"
#include "map/render/map_globe_triangle_grid.h"

#include <aowis/model/gis.h>

#include <QHash>
#include <QSet>
#include <QSize>
#include <QString>
#include <QVector>
#include <QVector3D>

#include <functional>
#include <memory>
#include <optional>
#include <unordered_map>

class MapModel;
class MapTerrainTileSource;
class MapTerrainMeshScheduler;
struct MapTerrainMeshRequest;
struct MapTerrainTile;
enum class MapTerrainVerticalDatum;

struct MapGlobeSurfaceTerrainRayRowBounds
{
    QVector3D minimum;
    QVector3D maximum;
};

// Backend-neutral retained state for one visible Globe surface tile. This is
// CPU preparation state only: there are deliberately no texture handles,
// descriptor/binding objects, array-page assignments, or backend resource
// pointers here.
struct MapGlobeSurfaceTile
{
    int surface_tile_index = -1;
    int virtual_x = 0;
    int tile_x = 0;
    int tile_y = 0;
    int zoom = 0;
    bool is_cap = false;
    bool physics_coverage = false;

    int first_vertex = 0;
    int vertex_count = 0;
    // Caps: the range in capIndices(). Window tiles use indices relative
    // to first_vertex (shared regular or retained adaptive): first_index
    // is 0 and index_count is the selected list's size.
    int first_index = 0;
    int index_count = 0;
    // Cells per side of the tile's grid; vertex_count and index_count
    // include the skirt below its edges (mapGlobeTileVertexCount()).
    int grid_cell_count = 0;
    // Unique for each retained collision geometry revision, including vertex
    // replacements and adaptive-to-regular fallback. Pool moves preserve it.
    quint64 collision_revision = 0;
    // Immutable topology for the applied mesh, relative to first_vertex.
    // A zero revision identifies the ordinary shared regular grid.
    quint64 adaptive_index_revision = 0;
    QVector<quint16> adaptive_indices;
    int adaptive_surface_index_count = 0;
    // Desired camera policy level and last completed evaluation (even when
    // no simplification was possible or GPU allocation fell back).
    double adaptive_desired_m = 0.0;
    double adaptive_evaluated_m = 0.0;
    // Native source triangles share the custom index-buffer path but are not
    // an adaptive reduction of the regular Mercator grid.
    bool native_dem = false;
    bool native_dem_rejected = false;
    int native_surface_vertex_count = 0;
    QVector<quint16> native_wire_indices; // original DEM edges, relative to first_vertex
    double native_cell_size_m = 0.0;
    int surfaceIndexCount() const;
    const QVector<quint16> &meshIndices() const;
    // Target imagery can cover several geometry patches. Address it at the
    // original imagery zoom, not the geometry zoom used by DEM and picking.
    int imagery_zoom = 0;
    QString imagery_key;

    int terrain_zoom = -1;
    QString terrain_key;
    // mapGlobeTerrainCellCount(zoom, terrain_zoom): the DEM's resolution;
    // mapGlobeSmoothTerrainCellCount() with smooth_terrain.
    int terrain_cell_count = 1;
    bool smooth_terrain = false;
    quint64 terrain_mesh_request_id = 0;
    bool terrain_mesh_applied = false;
    // MapTerrainMeshResult::missing_neighbor_mask of the applied own-DEM
    // mesh: neighbor DEM tiles whose arrival rebuilds it.
    int terrain_missing_neighbor_mask = 0;
    bool terrain_mesh_has_relief = false;
    // While the tile's own DEM is loading, its mesh is built from the
    // nearest cached coarser DEM tile (scheduleAncestorTerrainStandIns()):
    // the zoom of that tile, -1 when the mesh is flat or from the own DEM.
    int terrain_stand_in_zoom = -1;

    QVector3D terrain_ray_bounds_min;
    QVector3D terrain_ray_bounds_max;
    bool terrain_ray_bounds_valid = false;
    QVector<MapGlobeSurfaceTerrainRayRowBounds> terrain_ray_row_bounds;
};

struct MapGlobeSurfaceVertexPatch
{
    qsizetype first_vertex = 0;
    qsizetype vertex_count = 0;
};

// Owns all backend-independent preparation of the retained Globe surface:
// visible quadtree selection, ellipsoid/cap geometry, the DEM zoom of each
// tile (MapGlobeTerrainLevels), asynchronous terrain mesh
// generation/application, wireframe generation,
// and exact retained-DEM picking. Concrete GPU backends consume the prepared
// vertices/indices/tiles and attach their own resource state separately.
class MapGlobeSurfacePreparation
{
public:
    explicit MapGlobeSurfacePreparation(MapModel *map_model);
    ~MapGlobeSurfacePreparation();

    bool setTerrainRepository(MapTerrainTileSource *terrain_repository);
    MapTerrainTileSource *terrainRepository() const;
    // The user's terrain detail reduction (0..MapGlobeTerrainMaximumDetailReduction),
    // read whenever the terrain levels are refreshed; default
    // MapGlobeTerrainDefaultDetailReduction.
    void setTerrainDetailReductionSource(const std::function<int()> &source);

    // EXPERIMENTAL exception to "never finer than the source": the terrain
    // around somebody walking or driving (physics_coverage) gets cells of about
    // 4 m on a smooth curve through the DEM samples, for display and collision
    // alike. Everything else, network elevations included, stays as it is.
    void setSmoothWalkingTerrain(bool enabled) { this->smooth_walking_terrain = enabled; }
    bool smoothWalkingTerrain() const { return this->smooth_walking_terrain; }
    // What the current window was built with.
    bool windowSmooth() const { return this->window_smooth; }

    bool requestTerrainForCurrentView(const QSize &viewport_size);
    void invalidateTerrainView();
    void setBenchmarkForeshortening(std::optional<double> value)
    {
        this->surface_scene.setBenchmarkForeshortening(value);
        invalidateTerrainView();
    }
    void setBenchmarkTerrainError(std::optional<double> value)
    {
        this->surface_scene.setBenchmarkTerrainError(value);
        invalidateTerrainView();
    }
    // Per-surface benchmark override. Zero explicitly disables adaptation.
    // nullopt restores the process's launch configuration.
    void setBenchmarkAdaptiveCap(std::optional<double> value);
    // Map provider switch: the window tiles' imagery keys name the provider
    // (MapModel::tileCacheKey()); they are computed when a tile enters the
    // window, so a switch would otherwise keep looking up (and uploading)
    // the old provider's cached images until the window is rebuilt.
    void refreshImageryKeys();
    bool setRenderOriginEcef(
        const GeoWgs84Ellipsoid::EcefPositionD &origin_ecef);
    void notifyTerrainTileAvailable(const QString &key);
    void invalidateTerrain();

    bool setWireframeVisible(bool visible);
    bool wireframeVisible() const;

    bool ensureCapsBuilt();
    bool prepareVisibleWindow(const QSize &viewport_size);
    bool applyReadyTerrainMeshes(
        QVector<MapGlobeSurfaceVertexPatch> *vertex_patches);
    // The window vertex ranges written by window rebuilds since the last
    // call (new tiles in the persistent pool); full_upload: upload
    // windowVertices() whole instead (the pool was rebuilt or grew).
    void takeWindowVertexUploads(
        QVector<MapGlobeSurfaceVertexPatch> *patches, bool *full_upload);
    void requestMissingTerrainTiles();
    void scheduleReadyTerrainMeshes();
    // Close-range source geometry; normal XYZ meshes remain the fallback.
    // Called before collecting vertex uploads, so variable-sized ranges are
    // submitted using the existing retained buffer path.
    bool applyNativeTerrainMeshes(bool *more_ready);
    void invalidateNativeTerrain() { this->window_dirty = true; }
    // Native source geometry is preferred even while the retained XYZ
    // surface is temporarily being drawn.
    bool nativeTerrainPreferred(const MapGlobeSurfaceTile &tile) const;
    // Eye and forward are in the same render-relative ECEF frame as the vertices.
    bool updateAdaptiveTerrainPolicy(const QVector3D &eye, const QVector3D &forward,
                                     double viewport_height_px, double tan_half_fov);

    // GPU allocation failure: restore the same regular topology on CPU and GPU.
    void restoreRegularTopology(MapGlobeSurfaceTile *tile);
    void refreshWireframeTopology();

    bool hasPendingTerrainMeshes() const;
    void terrainMeshProgress(int *completed, int *total, bool *active) const;

    bool visibleTerrainRayIntersection(
        const GeoWgs84Ellipsoid::EcefPositionD &ray_origin_ecef,
        const QVector3D &ray_direction_ecef,
        GeoWgs84Ellipsoid::EcefPositionD *intersection_ecef,
        double *distance_m) const;
    // The drawn surface's height at a coordinate without a scan over all
    // tiles: the window tile covering it, then a vertical ray (from
    // start_height_m down the ellipsoid normal) against the two triangles of
    // its grid cell (and the neighbouring cells at an edge). Relief: height
    // set; Flat: no relief drawn there (the covering tile lies on the
    // ellipsoid, or no window tile covers the coordinate); Unknown: the
    // ray missed the cell and its neighbours (use
    // visibleTerrainRayIntersection()). Demand points are draped with this
    // after every terrain change, thousands of them per frame.
    enum class DrawnSurfaceHeight
    {
        Relief,
        Flat,
        Unknown
    };
    // A window tile and its geometry. A revision of zero: no tile.
    struct DrawnTile
    {
        quint64 position_key = 0;
        quint64 collision_revision = 0;
    };
    // tile: optionally, the one covering the coordinate. As long as it is
    // unchanged, so is the height.
    DrawnSurfaceHeight drawnSurfaceHeightAt(
        const CoordinateWGS84 &coordinate, double start_height_m, double *height_m,
        DrawnTile *covering_tile = nullptr) const;
    bool drawnTileUnchanged(const DrawnTile &tile) const;
    bool visibleTerrainSamplingAtCoordinate(
        const CoordinateWGS84 &coordinate,
        int *terrain_zoom,
        double *cell_size_m) const;

    // The terrain levels the current window was built with.
    const MapGlobeTerrainLevels &terrainLevels() const;
    const GeoWgs84Ellipsoid::EcefPositionD &renderOriginEcef() const;
    const QVector<MapGlobeSurfaceVertex> &windowVertices() const;
    // Snapshot one current window tile's drawn terrain in a fixed physics
    // frame. Does not create bodies or retain pointers into the vertex pool.
    // The dirty window (including a pending render-origin rebase) is not usable.
    std::optional<MapGlobeCollisionMesh> collisionMeshForWindowTile(
        qsizetype tile_index, const MapGlobePhysicsFrame &frame) const;
    const QVector<MapGlobeSurfaceTile> &windowTiles() const;
    QVector<MapGlobeSurfaceTile> &windowTiles();
    const QSet<quint64> &windowPositionKeys() const;
    bool windowDirty() const;

    const QVector<MapGlobeSurfaceVertex> &capVertices() const;
    const QVector<quint32> &capIndices() const;
    const QVector<MapGlobeSurfaceTile> &capTiles() const;
    QVector<MapGlobeSurfaceTile> &capTiles();

    const QVector<MapGlobeSurfaceWireframeVertex> &wireframeVertices() const;

private:
    MapGlobeSurfaceVertex makeTileVertex(
        double lon_deg, double lat_deg, float u, float v) const;
    void buildPolarCap(bool north);
    bool smoothLeaf(const MapGlobeQuadtreeLeaf &leaf) const;
    void rebuildWindow(const QVector<MapGlobeQuadtreeLeaf> &leaves);
    // A free range of vertex_count vertices in the pool (grows the pool when
    // none fits); its first vertex.
    int allocateWindowSlot(int vertex_count);
    void releaseWindowSlot(int first_vertex, int vertex_count);
    // Writes a new tile's grid and skirt into its pool range: its own DEM's
    // mesh, else a stand-in from the nearest cached coarser DEM, else (or
    // without build_mesh: over the frame's budget) flat for the mesh thread.
    void buildWindowTileVertices(MapGlobeSurfaceTile *tile, int subdivisions, bool build_mesh);
    // The finest cached, usable DEM tile above the tile's own DEM zoom and
    // finer than coarsest_excluded_zoom; nullptr when there is none.
    const MapTerrainTile *cachedAncestorTerrainTile(
        const MapGlobeSurfaceTile &tile, int coarsest_excluded_zoom) const;
    // Takes the current terrain levels (catalog and detail setting); true
    // when they changed, which invalidates every tile's terrain.
    bool refreshTerrainLevels();
    void updateTerrainRayBounds(MapGlobeSurfaceTile *tile);
    // Mesh request for a window tile built from terrain_tile (its own DEM or
    // a stand-in at its DEM address).
    MapTerrainMeshRequest terrainMeshRequest(
        const MapGlobeSurfaceTile &tile, const MapTerrainTile &terrain_tile) const;
    // Tiles whose own DEM is not cached yet get their mesh from the nearest
    // cached coarser DEM tile (again when a finer one arrives), built on the
    // mesh thread and applied like any mesh (applyReadyTerrainMeshes()), but
    // without finishing the tile: its own DEM's mesh replaces it.
    void scheduleAncestorTerrainStandIns();
    void rebuildWireframeVertices();
    // Of a tile with adaptive_indices; built when first asked for.
    const MapGlobeTriangleGrid &surfaceTriangles(const MapGlobeSurfaceTile &tile) const;

    MapModel *map_model = nullptr;
    MapTerrainTileSource *terrain_repository = nullptr;
    std::function<int()> terrain_detail_reduction_source;
    MapGlobeTerrainLevels terrain_levels;
    GeoWgs84Ellipsoid::EcefPositionD render_origin_ecef;

    // The window's vertex pool: every tile keeps its range (first_vertex)
    // while it stays in the window; window_vertices is the whole pool
    // (window_pool_end used, the rest spare capacity), ranges of dropped
    // tiles wait in window_free_slots by size for a new tile of that size.
    QVector<MapGlobeSurfaceVertex> window_vertices;
    QHash<int, QVector<int>> window_free_slots;
    qsizetype window_pool_end = 0;
    qsizetype window_free_vertex_count = 0;
    QVector<MapGlobeSurfaceVertexPatch> window_vertex_patches;
    bool window_full_upload = true;
    QVector<MapGlobeSurfaceTile> window_tiles;
    QSet<quint64> window_position_keys;
    QHash<quint64, qsizetype> window_tile_indices_by_position;
    // By adaptive_index_revision.
    mutable std::unordered_map<quint64, MapGlobeTriangleGrid> surface_triangles;
    bool window_dirty = true;
    bool smooth_walking_terrain = false;
    bool window_smooth = false;
    MapGlobeSurfaceScene surface_scene;
    std::optional<double> benchmark_adaptive_cap;
    bool adaptive_policy_was_enabled = false;

    QVector<MapGlobeSurfaceWireframeVertex> wireframe_vertices;
    bool wireframe_visible = false;

    QVector<MapGlobeSurfaceVertex> cap_vertices;
    QVector<quint32> cap_indices;
    QVector<MapGlobeSurfaceTile> cap_tiles;
    bool caps_built = false;

    std::unique_ptr<MapTerrainMeshScheduler> terrain_mesh_scheduler;
    quint64 next_terrain_mesh_request_id = 1;
    quint64 next_collision_revision = 1;
    bool reported_orthometric_datum_warning = false;
    bool reported_unusable_datum_warning = false;
    bool reported_native_transport_warning = false;
    bool reported_native_mesh_ready = false;
};

int mapGlobeSurfaceTileRequestPriority(
    int tile_x, int tile_y, int zoom,
    double center_lon_deg, double center_lat_deg);
// The terrain levels for the source's active dataset (none until its
// catalog arrived) and the user's terrain detail reduction (clamped).
MapGlobeTerrainLevels mapGlobeTerrainLevels(const MapTerrainTileSource *terrain_repository,
                                            int detail_reduction);
// detail_reduction from source, MapGlobeTerrainDefaultDetailReduction without one.
int mapGlobeTerrainDetailReduction(const std::function<int()> &source);
bool mapGlobeTerrainDatumUsable(MapTerrainVerticalDatum datum);

#endif // MAP_GLOBE_SURFACE_PREPARATION_H
