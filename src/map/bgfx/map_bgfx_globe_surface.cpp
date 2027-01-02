#include "map/bgfx/map_bgfx_globe_surface.h"
#include "map/bgfx/map_bgfx_globe_vehicle_shadow_gpu.h"
#include "map/render/map_render_diagnostics.h"
#include "map/render/map_globe_tile_topology.h"

#include "map/bgfx/map_bgfx_backend.h"
#include "map/bgfx/map_bgfx_globe_imagery.h"
#include "map/core/map_model.h"
#include "map/data/map_terrain_repository.h"
#include "map/data/map_tile_repository.h"

#include "map/bgfx/map_bgfx_hillshade_light.h"
#include <QDebug>
#include <QImage>
#include <QMatrix4x4>
#include <QSet>
#include <QtMath>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <utility>
#include <vector>

namespace
{
// The QRhi globe's colours: tiles whose imagery (and every ancestor's) is
// not loaded yet, and the polar caps beyond Web Mercator's latitude limit.
const QColor GlobeMissingTileColor(18, 58, 72);
const QColor GlobePolarCapColor(235, 240, 245);
// Hillshading light (cartographic convention) and how far it modulates the
// imagery (0: not at all, 1: full lambert / sin(altitude)).
constexpr double GlobeHillshadeStrength = 0.8;
const float kWholeTexture[4] = {0.0f, 0.0f, 1.0f, 1.0f};
// Heatmap atlas pages: 2048 x 2048, 8 x 8 cells of the scene's 256 px.
constexpr int kHeatmapPageSize = MapBgfxGlobeHeatmapGpu::PageSize;
constexpr int kHeatmapCellSize = MapGlobeHeatmapScene::TextureSize;
constexpr int kHeatmapCellsPerRow = kHeatmapPageSize / kHeatmapCellSize;
constexpr int kHeatmapCellsPerPage = kHeatmapCellsPerRow * kHeatmapCellsPerRow;
// Tiles (re)baked per frame: the stamp layout is CPU work per tile.
constexpr int kHeatmapBakesPerFrame = 24;
// The six corners of a stamp quad.
const float kStampCorners[6][2] = {
    {-1.0f, -1.0f}, {1.0f, -1.0f}, {1.0f, 1.0f}, {-1.0f, -1.0f}, {1.0f, 1.0f}, {-1.0f, 1.0f}};

quint16 createRasterTexture(const QImage &image)
{
    const bgfx::TextureHandle texture = bgfx::createTexture2D(
        quint16(image.width()), quint16(image.height()), false, 1,
        bgfx::TextureFormat::RGBA8, BGFX_SAMPLER_U_CLAMP | BGFX_SAMPLER_V_CLAMP,
        bgfx::copy(image.constBits(), quint32(image.sizeInBytes())));
    if (!bgfx::isValid(texture))
        qWarning() << "Globe raster heatmap texture allocation failed";
    return texture.idx;
}

void destroyRasterTexture(quint16 texture)
{
    bgfx::destroy(bgfx::TextureHandle{texture});
}

// Heatmap cell key of a window tile: zoom, unwrapped x, y.
quint64 heatmapTileKey(int zoom, int virtual_x, int tile_y)
{
    return (quint64(quint32(zoom)) << 58) | ((quint64(quint32(virtual_x)) & 0x1fffffffu) << 29)
        | (quint64(quint32(tile_y)) & 0x1fffffffu);
}
}

MapBgfxGlobeSurface::MapBgfxGlobeSurface(MapModel *map_model)
    : map_model(map_model),
      raster_tiles(&createRasterTexture, &destroyRasterTexture),
      surface_preparation(map_model),
      heatmap_scene(MapModel::MaxTileZoom)
{
}

MapBgfxGlobeSurface::~MapBgfxGlobeSurface() = default;

bool MapBgfxGlobeSurface::initialize()
{
    // MapGlobeSurfaceVertex: x, y, z, u, v (floats), the packed normal
    // (4 normalized bytes); wireframe: x, y, z.
    this->surface_layout.begin()
        .add(bgfx::Attrib::Position, 3, bgfx::AttribType::Float)
        .add(bgfx::Attrib::TexCoord0, 2, bgfx::AttribType::Float)
        .add(bgfx::Attrib::Normal, 4, bgfx::AttribType::Uint8, true)
        .end();
    if (this->surface_layout.getStride() != sizeof(MapGlobeSurfaceVertex))
        qWarning() << "bgfx globe surface: vertex layout does not match MapGlobeSurfaceVertex";
    this->wireframe_layout.begin()
        .add(bgfx::Attrib::Position, 3, bgfx::AttribType::Float)
        .end();
    this->terrain_gpu.initialize(
        &MapBgfxBackend::loadProgram,
        {std::uint8_t(GlobeMissingTileColor.red()), std::uint8_t(GlobeMissingTileColor.green()),
         std::uint8_t(GlobeMissingTileColor.blue()), std::uint8_t(255)},
        {std::uint8_t(GlobePolarCapColor.red()), std::uint8_t(GlobePolarCapColor.green()),
         std::uint8_t(GlobePolarCapColor.blue()), std::uint8_t(255)});
    if (!this->terrain_gpu.shadowReady())
        qWarning() << "bgfx globe vehicle shadows unavailable";
    // Both optional overlays are owned by Render. Failure retains the
    // previous plain-terrain fallback behavior.
    if (!this->heatmap_gpu.initialize(&MapBgfxBackend::loadProgram))
        qWarning() << "bgfx globe heatmap unavailable";
    if (!this->sky_gpu.initialize(&MapBgfxBackend::loadProgram))
        qWarning() << "bgfx globe sky unavailable";
    // Everything goes up again on the (new) device.
    this->window_upload_pending = true;
    this->cap_upload_pending = true;
    this->wireframe_upload_pending = true;
    this->window_imagery.clear();
    if (!ready())
    {
        qWarning() << "bgfx globe surface unavailable: programs"
                   << this->terrain_gpu.ready();
        release();
        return false;
    }
    return true;
}

bool MapBgfxGlobeSurface::ready() const
{
    return this->terrain_gpu.ready();
}

void MapBgfxGlobeSurface::destroyBuffers()
{
    this->terrain_buffers.release();
    this->tile_index_pool.release();
}

void MapBgfxGlobeSurface::releaseHeatmap()
{
    for (QVector<quint64> &owners : this->heatmap_slot_owners)
        owners.clear();
    this->heatmap_cells.clear();
    this->heatmap_gpu.release();
    this->raster_tiles.clear();
}

void MapBgfxGlobeSurface::drawSky(bgfx::ViewId view, const MapGlobeCameraBasis &basis,
                                  const GeoWgs84Ellipsoid::EcefPositionD &render_origin,
                                  const QSize &logical_viewport)
{
    // The eye in ECEF and its height: the atmosphere is a sphere about the
    // Earth's centre whose sea level is the radius under the eye.
    GeoWgs84Ellipsoid::EcefPositionD eye;
    eye.x = render_origin.x + double(basis.eye.x());
    eye.y = render_origin.y + double(basis.eye.y());
    eye.z = render_origin.z + double(basis.eye.z());
    double longitude_deg = 0.0;
    double latitude_deg = 0.0;
    double height_m = 0.0;
    if (!GeoWgs84Ellipsoid::ecefToGeodetic(eye, &longitude_deg, &latitude_deg, &height_m))
        return;
    const double eye_radius_m = std::sqrt(eye.x * eye.x + eye.y * eye.y + eye.z * eye.z);
    // View rays: forward (up x right, the lookAt basis) plus the screen's
    // half-extents along right and up (vertical FOV, aspect ratio).
    const QVector3D forward = QVector3D::crossProduct(basis.up, basis.right).normalized();
    const double tan_half_height = std::tan(qDegreesToRadians(this->map_model->globeFieldOfViewDeg() * 0.5));
    const double aspect = double(std::max(1, logical_viewport.width()))
        / double(std::max(1, logical_viewport.height()));
    const QVector3D right = basis.right.normalized() * float(tan_half_height * aspect);
    const QVector3D up = basis.up.normalized() * float(tan_half_height);
    const float forward_uniform[4] = {forward.x(), forward.y(), forward.z(), 0.0f};
    const float right_uniform[4] = {right.x(), right.y(), right.z(), 0.0f};
    const float up_uniform[4] = {up.x(), up.y(), up.z(), 0.0f};
    const float vertical_uniform[4] = {float(eye.x / eye_radius_m), float(eye.y / eye_radius_m),
                                       float(eye.z / eye_radius_m), 0.0f};
    const float params_uniform[4] = {float(height_m / 1000.0), float((eye_radius_m - height_m) / 1000.0),
                                     0.0f, 0.0f};
    MapBgfxGlobeSkyGpu::Frame frame;
    std::copy_n(forward_uniform, 4, frame.forward.begin());
    std::copy_n(right_uniform, 4, frame.right.begin());
    std::copy_n(up_uniform, 4, frame.up.begin());
    std::copy_n(vertical_uniform, 4, frame.vertical.begin());
    std::copy_n(params_uniform, 4, frame.params.begin());
    // Use the same local cartographic light as terrain and vehicle shading.
    const GeoWgs84Ellipsoid::LocalFrame local = GeoWgs84Ellipsoid::localFrameAtGeodetic(
        longitude_deg, latitude_deg, 0.0);
    const QVector3D enu = mapBgfxHillshadeLightEnu();
    const QVector3D sun = (local.east * enu.x() + local.north * enu.y() + local.up * enu.z()).normalized();
    frame.sun = {sun.x(), sun.y(), sun.z(), 1.0f};
    this->sky_gpu.draw(view, frame);
}

void MapBgfxGlobeSurface::release()
{
    this->sky_gpu.release();
    releaseHeatmap();
    destroyBuffers();
    this->terrain_gpu.release();
    this->window_imagery.clear();
}

void MapBgfxGlobeSurface::setTileRepository(MapTileRepository *tile_repository)
{
    this->tile_repository = tile_repository;
    this->window_tiles_requested = false;
}

void MapBgfxGlobeSurface::setTerrainRepository(MapTerrainRepository *terrain_repository)
{
    this->surface_preparation.setTerrainRepository(terrain_repository);
}

void MapBgfxGlobeSurface::notifyTerrainTileAvailable(const QString &key)
{
    this->surface_preparation.notifyTerrainTileAvailable(key);
}

void MapBgfxGlobeSurface::requestAgain()
{
    this->window_tiles_requested = false;
}

void MapBgfxGlobeSurface::providerChanged()
{
    this->surface_preparation.refreshImageryKeys();
    this->window_tiles_requested = false;
}

void MapBgfxGlobeSurface::requestTerrainForCurrentView(const QSize &logical_viewport)
{
    if (!this->surface_preparation.requestTerrainForCurrentView(logical_viewport))
        return;
    // The window was rebuilt: new imagery requests; its new vertex ranges go
    // up with the next frame (takeWindowVertexUploads()).
    this->wireframe_upload_pending = true;
    this->window_tiles_requested = false;
}

void MapBgfxGlobeSurface::invalidateTerrainView()
{
    this->surface_preparation.invalidateTerrainView();
}

void MapBgfxGlobeSurface::invalidateTerrain()
{
    // The finished meshes arrive as vertex patches (render()).
    this->surface_preparation.invalidateTerrain();
}

void MapBgfxGlobeSurface::setHeatmapOverlay(const QVector<MapGlobeHeatmapMarker> &markers, double radius_m,
                                            double solid_fraction)
{
    // A new revision re-bakes the cells as the tiles are drawn.
    this->heatmap_scene.setOverlay(markers, radius_m, solid_fraction);
}

void MapBgfxGlobeSurface::setWireframeVisible(bool visible)
{
    if (this->surface_preparation.setWireframeVisible(visible))
        this->wireframe_upload_pending = true;
}

void MapBgfxGlobeSurface::setMapVisible(bool visible)
{
    if (this->map_visible == visible)
        return;
    this->map_visible = visible;
    if (visible)
        this->window_tiles_requested = false;
}

void MapBgfxGlobeSurface::setHillshadeVisible(bool visible)
{
    this->hillshade_visible = visible;
}

std::pair<double, double> MapBgfxGlobeSurface::tileDepthM(const MapGlobeSurfaceTile &tile, const QVector3D &eye,
                                                          const QVector3D &forward) const
{
    const std::pair<double, double> anywhere{-std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
    QVector3D middle;
    double reach = 0.0;
    if (tile.terrain_ray_bounds_valid)
    {
        middle = 0.5f * (tile.terrain_ray_bounds_min + tile.terrain_ray_bounds_max);
        const QVector3D half = 0.5f * (tile.terrain_ray_bounds_max - tile.terrain_ray_bounds_min);
        reach = std::abs(double(half.x() * forward.x())) + std::abs(double(half.y() * forward.y()))
            + std::abs(double(half.z() * forward.z()));
    }
    else
    {
        // Still flat, without bounds: around its corners.
        const QVector<MapGlobeSurfaceVertex> &vertices = this->surface_preparation.windowVertices();
        const qsizetype cells = tile.grid_cell_count, first = tile.first_vertex, row = cells + 1;
        if (cells < 1 || first < 0 || first + row * row > vertices.size())
            return anywhere;
        std::array<QVector3D, 4> corners;
        const std::array<qsizetype, 4> places{0, cells, row * cells, row * row - 1};
        for (std::size_t i = 0; i < corners.size(); ++i)
        {
            const MapGlobeSurfaceVertex &vertex = vertices.at(first + places[i]);
            corners[i] = QVector3D(vertex.x, vertex.y, vertex.z);
            middle += 0.25f * corners[i];
        }
        for (const QVector3D &corner : corners)
            reach = std::max(reach, double((corner - middle).length()));
    }
    const double depth = double(QVector3D::dotProduct(middle - eye, forward));
    reach *= 1.1; // what hangs below the edges
    return {depth - reach, depth + reach};
}

int MapBgfxGlobeSurface::drawDepth(bgfx::ViewId view, const QMatrix4x4 &clip, double longitude,
                                   double latitude, double reach_m)
{
    if (!ready() || !this->map_visible || this->window_upload_pending
        || !bgfx::isValid(this->terrain_buffers.window()))
        return 0;
    MapBgfxGlobeTerrainGpu::Frame frame;
    std::copy_n(clip.constData(), 16, frame.view_projection.begin());
    int draws = 0;
    for (const MapGlobeSurfaceTile &tile : this->surface_preparation.windowTiles())
    {
        if (tile.index_count <= 0 || tile.vertex_count <= 0
            || !mapBgfxTileNear(tile, longitude, latitude, reach_m))
            continue;
        const bgfx::IndexBufferHandle indices = tile.adaptive_indices.isEmpty()
            ? this->tile_index_pool.get(tile.grid_cell_count)
            : this->tile_index_pool.getAdaptive(tile.adaptive_index_revision,
                {tile.adaptive_indices.constData(), std::size_t(tile.adaptive_indices.size())});
        if (this->terrain_gpu.drawTileDepth(view, this->terrain_buffers.window(),
                                            std::uint32_t(tile.first_vertex),
                                            std::uint32_t(tile.vertex_count), indices, frame))
            ++draws;
    }
    return draws;
}

bool MapBgfxGlobeSurface::hasPendingTerrainMeshes() const
{
    return this->surface_preparation.hasPendingTerrainMeshes();
}

void MapBgfxGlobeSurface::terrainMeshProgress(int *completed, int *total, bool *active) const
{
    this->surface_preparation.terrainMeshProgress(completed, total, active);
}

void MapBgfxGlobeSurface::uploadWindowGeometry()
{
    const QVector<MapGlobeSurfaceVertex> &vertices = this->surface_preparation.windowVertices();
    if (this->terrain_buffers.uploadWindow(this->surface_layout, vertices.constData(),
                                           std::size_t(vertices.size()), sizeof(MapGlobeSurfaceVertex)))
        this->window_upload_pending = false;
}

void MapBgfxGlobeSurface::uploadCapGeometry()
{
    const QVector<MapGlobeSurfaceVertex> &vertices = this->surface_preparation.capVertices();
    const QVector<quint32> &indices = this->surface_preparation.capIndices();
    if (this->terrain_buffers.uploadCaps(this->surface_layout, vertices.constData(),
                                         std::size_t(vertices.size()), sizeof(MapGlobeSurfaceVertex),
                                         indices.constData(), std::size_t(indices.size())))
        this->cap_upload_pending = false;
}

void MapBgfxGlobeSurface::uploadWireframe()
{
    const QVector<MapGlobeSurfaceWireframeVertex> &vertices = this->surface_preparation.wireframeVertices();
    if (this->terrain_buffers.uploadWireframe(this->wireframe_layout, vertices.constData(),
                                              std::size_t(vertices.size()),
                                              sizeof(MapGlobeSurfaceWireframeVertex)))
        this->wireframe_upload_pending = false;
}

void MapBgfxGlobeSurface::requestImagery()
{
    if (this->tile_repository == nullptr || this->window_tiles_requested)
        return;
    // One batch per provider: a switch starts a new one, so the new
    // provider's requests outrank the old one's. Not one per window
    // rebuild: while the camera moves the window is rebuilt nearly every
    // frame, and a new batch each time re-sorted and pruned the request
    // queue and dropped still-wanted requests (uneven tile streaming).
    const quint64 batch = this->tile_repository->beginTileRequestBatch(
        this, QStringLiteral("bgfx-globe|%1").arg(this->map_model->tileSourcePath(MapModel::MinZoom)));
    QSet<QString> requested_keys;
    for (const MapGlobeSurfaceTile &tile : this->surface_preparation.windowTiles())
    {
        const int source_zoom = this->map_model->imageryTileZoom(tile.imagery_zoom);
        if (source_zoom > tile.imagery_zoom)
            continue;
        const MapBgfx2dImagery::TileId geometry{tile.zoom, tile.tile_x, tile.tile_y};
        const MapBgfxGlobeImagery::Source source = MapBgfxGlobeImagery::ancestor(
            geometry, MapBgfxGlobeImagery::targetAncestorLevel(geometry, source_zoom));
        const int source_x = source.tile.x;
        const int source_y = source.tile.y;
        if (this->map_model->tileSourcePath(source_zoom).isEmpty())
            continue;
        const QString source_key = this->map_model->tileCacheKey(source_x, source_y, source_zoom);
        if (requested_keys.contains(source_key))
            continue;
        requested_keys.insert(source_key);
        if (this->tile_repository->tile(source_key) != nullptr)
            continue;
        const MapBgfxGlobeImagery::Source target = MapBgfxGlobeImagery::ancestor(
            geometry, MapBgfxGlobeImagery::targetAncestorLevel(geometry, tile.imagery_zoom));
        const int priority = mapGlobeSurfaceTileRequestPriority(
            target.tile.x, target.tile.y, target.tile.zoom,
            this->map_model->centerLon(), this->map_model->centerLat());
        this->tile_repository->requestTile(
            this->map_model->tileEndpoint(source_x, source_y, source_zoom),
            source_key, source_x, source_y, priority, batch, true);
    }
    this->window_tiles_requested = true;
}

void MapBgfxGlobeSurface::resolveImagery(MapBgfx2dImageryGpu *imagery, FrameResult *result,
                                         int upload_budget)
{
    const QVector<MapGlobeSurfaceTile> &tiles = this->surface_preparation.windowTiles();
    this->window_imagery.resize(tiles.size());
    // Pass 1: everything already resident is marked as used in this frame
    // first, so the uploads of pass 2 never take a cell a tile draws.
    struct Unresolved
    {
        int index = 0;
        // Levels above the tile of the resident source found in pass 1
        // (tile.zoom + 1: none); pass 2 only tries nearer ones.
        int resident_level = 0;
    };
    QVector<Unresolved> unresolved;
    for (qsizetype index = 0; index < tiles.size(); ++index)
    {
        const MapGlobeSurfaceTile &tile = tiles.at(index);
        TileImagery &state = this->window_imagery[index];
        state.texture = this->terrain_gpu.missingTexture();
        std::copy_n(kWholeTexture, 4, state.uniform);
        MapBgfx2dImagery::TileId id;
        id.zoom = tile.zoom;
        id.x = tile.tile_x;
        id.y = tile.tile_y;
        float rect[4];
        bgfx::TextureHandle texture = BGFX_INVALID_HANDLE;
        const int target_level = MapBgfxGlobeImagery::targetAncestorLevel(id, tile.imagery_zoom);
        const MapBgfxGlobeImagery::Source target = MapBgfxGlobeImagery::ancestor(id, target_level);
        if (imagery->atlasRect(target.tile, &texture, rect))
        {
            state.texture = texture;
            MapBgfxGlobeImagery::tileUniform(rect, target, state.uniform);
            continue;
        }
        // Meanwhile the nearest coarser resident ancestor (atlas lookups only).
        // Never sample finer cached imagery on an SSE-only geometry patch.
        int resident_level = target_level + 1;
        for (; resident_level <= tile.zoom; ++resident_level)
        {
            const MapBgfxGlobeImagery::Source source =
                MapBgfxGlobeImagery::ancestor(id, resident_level);
            if (imagery->atlasRect(source.tile, &texture, rect))
            {
                state.texture = texture;
                MapBgfxGlobeImagery::tileUniform(rect, source, state.uniform);
                break;
            }
        }
        unresolved.append(Unresolved{int(index), resident_level});
    }
    if (this->tile_repository == nullptr)
        return;
    // Pass 2: uploads, nearest-to-the-camera order is the window's order
    // (the requests carry priorities; the budget only spreads the GPU work).
    // The selected imagery target first; without it, the nearest coarser
    // ancestor the repository has. SSE-only children share their target.
    for (const Unresolved &entry : unresolved)
    {
        const MapGlobeSurfaceTile &tile = tiles.at(entry.index);
        TileImagery &state = this->window_imagery[entry.index];
        MapBgfx2dImagery::TileId id;
        id.zoom = tile.zoom;
        id.x = tile.tile_x;
        id.y = tile.tile_y;
        const int target_level = MapBgfxGlobeImagery::targetAncestorLevel(id, tile.imagery_zoom);
        for (int levels_up = target_level; levels_up < entry.resident_level; ++levels_up)
        {
            const MapBgfxGlobeImagery::Source source = MapBgfxGlobeImagery::ancestor(id, levels_up);
            float rect[4];
            bgfx::TextureHandle texture = BGFX_INVALID_HANDLE;
            // Uploaded meanwhile for a neighbour sharing this ancestor.
            if (imagery->atlasRect(source.tile, &texture, rect))
            {
                state.texture = texture;
                MapBgfxGlobeImagery::tileUniform(rect, source, state.uniform);
                break;
            }
            const QString key = levels_up == target_level
                ? tile.imagery_key
                : this->map_model->tileCacheKey(source.tile.x, source.tile.y, source.tile.zoom);
            const QImage *image = this->tile_repository->tile(key);
            if (image == nullptr)
                continue;
            if (result->uploads >= upload_budget)
            {
                result->pending = true;
                break;
            }
            if (imagery->uploadTexture(source.tile, *image)
                && imagery->atlasRect(source.tile, &texture, rect))
            {
                ++result->uploads;
                MapRenderDiagnostics::add(MapRenderDiagnostics::Counter::TileGlobeUpload);
                state.texture = texture;
                MapBgfxGlobeImagery::tileUniform(rect, source, state.uniform);
                // With a coarser ancestor standing in, the target image is
                // taken as soon as it arrives (signalTileAvailable redraws).
            }
            break;
        }
    }
}

MapBgfxGlobeSurface::FrameResult MapBgfxGlobeSurface::render(
    bgfx::ViewId view, const MapGlobeCamera &camera, MapBgfx2dImageryGpu *imagery,
    const FrameInputs &inputs)
{
    FrameResult result;
    if (!ready() || this->map_model == nullptr || !inputs.logical_viewport.isValid())
        return result;

    const MapRenderDiagnostics::Scope timing(MapRenderDiagnostics::Counter::GlobeSurfaceFrame);
    const bool diagnostics = MapRenderDiagnostics::enabled();
    quint64 submitted_triangles = 0;
    quint64 relief_tiles = 0;
    quint64 own_dem_tiles = 0;
    quint64 adaptive_tiles = 0;
    quint64 adaptive_triangles_saved = 0;
    quint64 native_dem_tiles = 0;
    quint64 native_fallback_tiles = 0;

    // --- Preparation (backend-neutral, shared with the QRhi globe) ---------
    // The surface follows the camera's sticky origin; a rebase rebuilds the
    // window and the caps relative to it.
    if (this->surface_preparation.setRenderOriginEcef(camera.renderOriginEcef()))
    {
        this->cap_upload_pending = true;
        this->wireframe_upload_pending = true;
        ++this->surface_revision;
    }
    if (this->surface_preparation.ensureCapsBuilt())
    {
        this->cap_upload_pending = true;
        this->wireframe_upload_pending = true;
    }
    if (this->surface_preparation.prepareVisibleWindow(inputs.logical_viewport))
    {
        this->wireframe_upload_pending = true;
        this->window_tiles_requested = false;
        ++this->surface_revision;
    }
    bool native_more_ready=false;
    if (this->surface_preparation.applyNativeTerrainMeshes(&native_more_ready))
    {
        this->wireframe_upload_pending=true;
        ++this->surface_revision;
    }
    result.pending=result.pending||native_more_ready;
    // Window rebuilds write only their new tiles' ranges of the persistent
    // vertex pool; the whole pool goes up only when it was rebuilt or grew.
    QVector<MapGlobeSurfaceVertexPatch> patches;
    bool full_upload = false;
    this->surface_preparation.takeWindowVertexUploads(&patches, &full_upload);
    if (full_upload)
        this->window_upload_pending = true;
    // Use the exact camera basis of this frame, including free-look and
    // collision lift, for the adaptive policy and the actual draw.
    MapGlobeCameraBasis camera_basis;
    QMatrix4x4 view_projection = camera.viewProjectionMatrix(&camera_basis);
    const QVector3D forward = QVector3D::crossProduct(camera_basis.up, camera_basis.right).normalized();
    const double viewport_height = inputs.physical_viewport.isValid()
        ? inputs.physical_viewport.height() : inputs.logical_viewport.height();
    const double tan_half_fov = std::tan(qDegreesToRadians(this->map_model->globeFieldOfViewDeg() * 0.5));
    // Reject stale worker topology against the current camera before apply,
    // then check the new bounds after any DEM replacement.
    if (this->surface_preparation.updateAdaptiveTerrainPolicy(camera_basis.eye, forward,
                                                            viewport_height, tan_half_fov))
    {
        this->wireframe_upload_pending = true;
        ++this->surface_revision;
    }
    // Finished terrain meshes replace their tile's vertex range in place.
    QVector<MapGlobeSurfaceVertexPatch> mesh_patches;
    if (this->surface_preparation.applyReadyTerrainMeshes(&mesh_patches))
    {
        patches += mesh_patches;
        this->surface_preparation.updateAdaptiveTerrainPolicy(camera_basis.eye, forward,
                                                              viewport_height, tan_half_fov);
        this->wireframe_upload_pending = true;
        ++this->surface_revision;
    }
    this->surface_preparation.requestMissingTerrainTiles();
    this->surface_preparation.scheduleReadyTerrainMeshes();

    if (!this->window_upload_pending && bgfx::isValid(this->terrain_buffers.window()))
    {
        const QVector<MapGlobeSurfaceVertex> &vertices = this->surface_preparation.windowVertices();
        for (const MapGlobeSurfaceVertexPatch &patch : patches)
        {
            // Render validates retained-window identity and GPU byte bounds.
            // A rejected patch requests a complete refresh on this frame.
            if (patch.first_vertex < 0 || patch.vertex_count < 0
                || !this->terrain_buffers.patchWindow(
                    vertices.constData(), std::size_t(vertices.size()),
                    std::size_t(patch.first_vertex), std::size_t(patch.vertex_count),
                    sizeof(MapGlobeSurfaceVertex)))
            {
                this->window_upload_pending = true;
                break;
            }
        }
    }
    if (this->window_upload_pending)
        uploadWindowGeometry();
    if (this->cap_upload_pending)
        uploadCapGeometry();
    // Resolve the adaptive GPU topology before drawing or publishing its
    // wireframe. If allocation fails, restore the regular CPU topology too,
    // so picking and draping never refer to a different triangle list.
    this->tile_index_pool.beginAdaptiveFrame();
    bool topology_fallback = false;
    bool native_fallback = false;
    for (MapGlobeSurfaceTile &tile : this->surface_preparation.windowTiles())
    {
        if (tile.adaptive_indices.isEmpty())
            continue;
        if (!bgfx::isValid(this->tile_index_pool.getAdaptive(tile.adaptive_index_revision,
                {tile.adaptive_indices.constData(), std::size_t(tile.adaptive_indices.size())})))
        {
            native_fallback = native_fallback || tile.native_dem;
            this->surface_preparation.restoreRegularTopology(&tile);
            topology_fallback = true;
        }
    }
    this->tile_index_pool.endAdaptiveFrame();
    if (native_fallback)
    {
        // Restoring a native tile also restores its original vertex layout,
        // unlike adaptive index fallback. Publish the new pool before drawing.
        QVector<MapGlobeSurfaceVertexPatch> fallback_patches;
        bool fallback_full=false;
        this->surface_preparation.takeWindowVertexUploads(&fallback_patches,&fallback_full);
        this->window_upload_pending=true;
        uploadWindowGeometry();
    }
    if (topology_fallback)
    {
        qWarning() << "Globe adaptive index allocation failed; using regular terrain topology";
        this->surface_preparation.refreshWireframeTopology();
        this->wireframe_upload_pending = true;
        ++this->surface_revision;
    }
    if (this->surface_preparation.wireframeVisible() && this->wireframe_upload_pending)
        uploadWireframe();
    if (this->map_visible)
    {
        requestImagery();
        resolveImagery(imagery, &result, inputs.upload_budget);
        resolveHeatmap(inputs.heatmap_opacity, &result);
        resolveRasterHeatmap(inputs.raster_heatmap_opacity, &result);
    }

    // --- Draw --------------------------------------------------------------
    // Canonical OpenGL clip space (z in [-w, w]); Direct3D, Vulkan and Metal
    // expect [0, w]: z' = (z + w) / 2.
    const bgfx::Caps *caps = bgfx::getCaps();
    std::vector<MapGlobeCamera::DepthRange> ranges = camera.depthRanges();
    if (caps != nullptr && !caps->homogeneousDepth)
    {
        const QMatrix4x4 depth_correction(1.0f, 0.0f, 0.0f, 0.0f,
                                          0.0f, 1.0f, 0.0f, 0.0f,
                                          0.0f, 0.0f, 0.5f, 0.5f,
                                          0.0f, 0.0f, 0.0f, 1.0f);
        view_projection = depth_correction * view_projection;
        for (MapGlobeCamera::DepthRange &range : ranges)
            range.view_projection = depth_correction * range.view_projection;
    }
    // QMatrix4x4 stores column-major, as bgfx's mul(matrix, vector) expects.
    const float *matrix = view_projection.constData();
    const float heatmap_style[4] = {float(std::clamp(inputs.heatmap_opacity, 0.0, 1.0)), 0.0f, 0.0f, 0.0f};
    // The heatmap bake views run before this map's main view.
    // With another target for the scene the owner orders its views itself.
    if (this->heatmap_bake_first_view == bgfx::ViewId(view + 1))
        this->heatmap_gpu.orderViews(view, this->heatmap_bake_first_view);
    const float background[4] = {
        float(inputs.background.redF()), float(inputs.background.greenF()),
        float(inputs.background.blueF()),
        float(std::clamp(inputs.background_opacity, 0.0, 1.0))};
    // Hillshading: the cartographic convention, light from the north-west
    // (azimuth 315 deg) 45 deg above each point's own horizon; the shaders
    // build the point's east/north/up frame from its position (relative to
    // the render origin) and scale the imagery by lambert / sin(45 deg), so
    // flat ground keeps its brightness and only slopes lighten or darken.
    const QVector3D direction = mapBgfxHillshadeLightEnu();
    const float light[4] = {direction.x(), direction.y(), direction.z(), 0.0f};
    const float shading[4] = {this->hillshade_visible ? float(GlobeHillshadeStrength) : 0.0f,
                              direction.z(), 0.0f, 0.0f};
    const GeoWgs84Ellipsoid::EcefPositionD &origin_ecef = camera.renderOriginEcef();
    const float origin[4] = {float(origin_ecef.x), float(origin_ecef.y), float(origin_ecef.z), 0.0f};
    MapBgfxGlobeTerrainGpu::Frame gpu_frame;
    std::copy_n(matrix, 16, gpu_frame.view_projection.begin());
    std::copy_n(background, 4, gpu_frame.background.begin());
    std::copy_n(origin, 4, gpu_frame.origin.begin());
    std::copy_n(light, 4, gpu_frame.light.begin());
    std::copy_n(shading, 4, gpu_frame.shading.begin());

    if (this->map_visible)
    {
        // The sky first (the view is sequential): the surface covers it.
        if (this->sky_gpu.ready())
            drawSky(view, camera_basis, camera.renderOriginEcef(), inputs.logical_viewport);
        const QVector<MapGlobeSurfaceTile> &tiles = this->surface_preparation.windowTiles();
        const bool window_drawn = !this->window_upload_pending && bgfx::isValid(this->terrain_buffers.window());
        std::vector<std::pair<double, double>> depths;
        for (qsizetype index = 0; !ranges.empty() && window_drawn && index < tiles.size(); ++index)
            depths.push_back(tileDepthM(tiles.at(index), camera_basis.eye, forward));
        const std::function<bgfx::IndexBufferHandle(const MapGlobeSurfaceTile &)> indices_of =
            [this](const MapGlobeSurfaceTile &tile) -> bgfx::IndexBufferHandle
        {
            if (tile.index_count <= 0 || tile.vertex_count <= 0)
                return BGFX_INVALID_HANDLE;
            return tile.adaptive_indices.isEmpty()
                ? this->tile_index_pool.get(tile.grid_cell_count)
                : this->tile_index_pool.getAdaptive(tile.adaptive_index_revision,
                    {tile.adaptive_indices.constData(), std::size_t(tile.adaptive_indices.size())});
        };
        std::vector<bool> counted(std::size_t(tiles.size()), false);
        // Of one depth range, or all.
        const std::function<void(const MapGlobeCamera::DepthRange *, const MapBgfxGlobeTerrainGpu::Frame &)> draw_tiles =
            [&](const MapGlobeCamera::DepthRange *range, const MapBgfxGlobeTerrainGpu::Frame &range_frame)
        {
            for (qsizetype index = 0; index < tiles.size(); ++index)
            {
                const MapGlobeSurfaceTile &tile = tiles.at(index);
                if (range && (depths[std::size_t(index)].second < range->near_m || depths[std::size_t(index)].first > range->far_m))
                    continue;
                const bgfx::IndexBufferHandle tile_indices = indices_of(tile);
                if (!bgfx::isValid(tile_indices))
                    continue;
                const TileImagery &state = this->window_imagery.at(index);
                MapBgfxGlobeTerrainGpu::Heatmap heatmap;
                const MapBgfxGlobeTerrainGpu::Heatmap *overlay = nullptr;
                const bgfx::TextureHandle raster_texture{state.raster_heatmap.texture};
                const float raster_style[4] = {float(state.raster_heatmap.opacity), 0.0f, 0.0f, 0.0f};
                if (bgfx::isValid(raster_texture))
                {
                    heatmap = this->heatmap_gpu.compositeRaster(raster_texture, state.raster_heatmap.rect,
                                                                raster_style);
                    if (bgfx::isValid(heatmap.program))
                        overlay = &heatmap;
                }
                else if (state.heatmap_page >= 0)
                {
                    heatmap = this->heatmap_gpu.composite(state.heatmap_page,
                                                          state.heatmap_uniform, heatmap_style);
                    if (bgfx::isValid(heatmap.program))
                        overlay = &heatmap;
                }
                const MapBgfxGlobeTerrainGpu::Shadow *shadow = nullptr;
                if (inputs.vehicle_shadows != nullptr && inputs.vehicle_shadows->affectsTile(tile))
                    shadow = &inputs.vehicle_shadows->shadow;
                if (this->terrain_gpu.drawTile(view, this->terrain_buffers.window(),
                                               std::uint32_t(tile.first_vertex),
                                               std::uint32_t(tile.vertex_count),
                                               tile_indices, state.texture,
                                               state.uniform, range_frame, overlay, shadow))
                {
                    if (counted[std::size_t(index)])
                        continue; // in more than one range
                    counted[std::size_t(index)] = true;
                    ++result.tiles_drawn;
                    if (diagnostics)
                    {
                        submitted_triangles += quint64(tile.index_count / 3);
                        if (tile.native_dem)
                            ++native_dem_tiles;
                        else if (this->surface_preparation.nativeTerrainPreferred(tile))
                            ++native_fallback_tiles;
                        if (!tile.native_dem && !tile.adaptive_indices.isEmpty())
                        {
                            ++adaptive_tiles;
                            const int regular_count = mapGlobeTileIndexCount(tile.grid_cell_count);
                            if (regular_count > tile.index_count)
                                adaptive_triangles_saved += quint64((regular_count - tile.index_count) / 3);
                        }
                        if (tile.terrain_mesh_has_relief)
                            ++relief_tiles;
                        if (tile.terrain_mesh_has_relief && tile.terrain_mesh_applied
                            && tile.terrain_stand_in_zoom < 0)
                            ++own_dem_tiles;
                    }
                }
            }
        };
        const std::function<void(const MapBgfxGlobeTerrainGpu::Frame &)> draw_caps =
            [&](const MapBgfxGlobeTerrainGpu::Frame &range_frame)
        {
            for (const MapGlobeSurfaceTile &tile : this->surface_preparation.capTiles())
            {
                if (tile.index_count <= 0)
                    continue;
                this->terrain_gpu.drawCap(view, this->terrain_buffers.caps(),
                                          this->terrain_buffers.capIndices(),
                                          std::uint32_t(tile.first_index),
                                          std::uint32_t(tile.index_count), range_frame);
            }
        };
        // The farthest range first, each as if nothing had been drawn before. What comes
        // after the terrain is drawn over the whole depth again, so that needs the
        // terrain's depth there.
        for (const MapGlobeCamera::DepthRange &range : ranges)
        {
            MapBgfxGlobeTerrainGpu::Frame range_frame = gpu_frame;
            std::copy_n(range.view_projection.constData(), 16, range_frame.view_projection.begin());
            draw_caps(range_frame);
            if (window_drawn)
                draw_tiles(&range, range_frame);
            this->terrain_gpu.resetDepth(view);
        }
        if (ranges.empty())
        {
            draw_caps(gpu_frame);
            if (window_drawn)
                draw_tiles(nullptr, gpu_frame);
        }
        else if (window_drawn)
            for (const MapGlobeSurfaceTile &tile : tiles)
            {
                const bgfx::IndexBufferHandle tile_indices = indices_of(tile);
                if (bgfx::isValid(tile_indices))
                    this->terrain_gpu.drawTileDepth(view, this->terrain_buffers.window(), std::uint32_t(tile.first_vertex),
                                                    std::uint32_t(tile.vertex_count), tile_indices, gpu_frame);
            }
    }
    // Wireframe is also supported when map imagery is hidden.
    const QVector<MapGlobeSurfaceWireframeVertex> &wireframe =
        this->surface_preparation.wireframeVertices();
    if (this->surface_preparation.wireframeVisible() && !wireframe.isEmpty())
        this->terrain_gpu.drawWireframe(view, this->terrain_buffers.wireframe(),
                                        std::uint32_t(wireframe.size()), gpu_frame);

    result.pending = result.pending || this->window_upload_pending
        || this->surface_preparation.hasPendingTerrainMeshes();
    if (diagnostics)
    {
        using Counter = MapRenderDiagnostics::Counter;
        MapRenderDiagnostics::add(Counter::GlobeSurfaceTilesDrawn, quint64(result.tiles_drawn));
        MapRenderDiagnostics::add(Counter::GlobeSurfaceTriangles, submitted_triangles);
        MapRenderDiagnostics::add(Counter::GlobeSurfaceReliefTiles, relief_tiles);
        MapRenderDiagnostics::add(Counter::GlobeSurfaceOwnDemTiles, own_dem_tiles);
        MapRenderDiagnostics::add(Counter::GlobeSurfaceAdaptiveTiles, adaptive_tiles);
        MapRenderDiagnostics::add(Counter::GlobeSurfaceAdaptiveTrianglesSaved, adaptive_triangles_saved);
        MapRenderDiagnostics::add(Counter::GlobeSurfaceNativeDemTiles, native_dem_tiles);
        MapRenderDiagnostics::add(Counter::GlobeSurfaceNativeFallbackTiles, native_fallback_tiles);
        if (result.pending)
            MapRenderDiagnostics::add(Counter::GlobeSurfacePendingFrames);
    }
    return result;
}

// --- Heatmap (slice 3b) -----------------------------------------------------

bool MapBgfxGlobeSurface::allocateHeatmapCell(HeatmapCell *cell)
{
    // A free slot in an existing page, then a new page.
    for (int page = 0; page < HeatmapPageCount; ++page)
    {
        QVector<quint64> &owners = this->heatmap_slot_owners[page];
        if (!bgfx::isValid(this->heatmap_gpu.pageTexture(page)))
        {
            if (!this->heatmap_gpu.ensurePage(page))
            {
                qWarning() << "bgfx globe heatmap: atlas page" << page << "could not be created";
                return false;
            }
            owners.fill(0, kHeatmapCellsPerPage);
        }
        const qsizetype slot = owners.indexOf(quint64(0));
        if (slot >= 0)
        {
            cell->page = page;
            cell->slot = int(slot);
            return true;
        }
    }
    // All pages full: the least recently used cell no tile drew this frame.
    quint64 victim_key = 0;
    quint64 oldest_frame = this->heatmap_frame;
    for (QHash<quint64, HeatmapCell>::const_iterator it = this->heatmap_cells.cbegin();
         it != this->heatmap_cells.cend(); ++it)
    {
        if (it.value().page >= 0 && it.value().last_used_frame < oldest_frame)
        {
            oldest_frame = it.value().last_used_frame;
            victim_key = it.key();
        }
    }
    if (oldest_frame == this->heatmap_frame)
        return false;
    HeatmapCell &victim = this->heatmap_cells[victim_key];
    cell->page = victim.page;
    cell->slot = victim.slot;
    // Evicted: drawn again only after a new bake.
    victim.page = -1;
    victim.slot = -1;
    victim.revision = 0;
    return true;
}

void MapBgfxGlobeSurface::setRasterHeatmapProvider(RasterTileProvider provider, quint64 revision)
{
    this->raster_tiles.setProvider(std::move(provider), revision);
}

void MapBgfxGlobeSurface::resolveRasterHeatmap(double opacity, FrameResult *result)
{
    for (TileImagery &state : this->window_imagery)
        state.raster_heatmap = {};
    if (!this->raster_tiles.active() || !this->heatmap_gpu.ready())
        return;
    QVector<MapGlobeRasterTiles::Address> addresses;
    QVector<qsizetype> indices;
    const QVector<MapGlobeSurfaceTile> &tiles = this->surface_preparation.windowTiles();
    for (qsizetype index = 0; index < tiles.size(); ++index)
    {
        const MapGlobeSurfaceTile &tile = tiles.at(index);
        if (tile.is_cap)
            continue;
        addresses.append({tile.zoom, tile.tile_x, tile.tile_y});
        indices.append(index);
    }
    QVector<MapGlobeRasterTiles::Shown> shown;
    if (this->raster_tiles.update(addresses, std::clamp(opacity, 0.0, 1.0), &shown))
        result->pending = true;
    for (qsizetype i = 0; i < indices.size(); ++i)
        this->window_imagery[indices.at(i)].raster_heatmap = shown.at(i);
}

void MapBgfxGlobeSurface::resolveHeatmap(double opacity, FrameResult *result)
{
    ++this->heatmap_frame;
    // Tiles seen long ago without a cell are forgotten now and then.
    if ((this->heatmap_frame & 255u) == 0)
    {
        for (QHash<quint64, HeatmapCell>::iterator it = this->heatmap_cells.begin();
             it != this->heatmap_cells.end();)
        {
            if (it.value().page < 0 && it.value().last_used_frame + 256u < this->heatmap_frame)
                it = this->heatmap_cells.erase(it);
            else
                ++it;
        }
    }
    for (TileImagery &state : this->window_imagery)
        state.heatmap_page = -1;
    if (!this->heatmap_gpu.ready() || this->heatmap_scene.isEmpty() || opacity <= 0.0)
        return;

    const quint64 revision = this->heatmap_scene.revision();
    const float solid_fraction = float(this->heatmap_scene.solidFraction());
    QVector<HeatmapBakeVertex> clears[HeatmapPageCount];
    QVector<HeatmapBakeVertex> stamps[HeatmapPageCount];
    QVector<quint64> baked_keys[HeatmapPageCount];
    int bakes = 0;
    const QVector<MapGlobeSurfaceTile> &tiles = this->surface_preparation.windowTiles();
    for (qsizetype index = 0; index < tiles.size(); ++index)
    {
        const MapGlobeSurfaceTile &tile = tiles.at(index);
        if (tile.is_cap)
            continue;
        const quint64 key = heatmapTileKey(tile.zoom, tile.virtual_x, tile.tile_y);
        HeatmapCell &cell = this->heatmap_cells[key];
        cell.last_used_frame = this->heatmap_frame;
        if (cell.revision != revision)
        {
            if (bakes >= kHeatmapBakesPerFrame)
            {
                // Shows its previous revision meanwhile (if any).
                result->pending = true;
            }
            else
            {
                MapGlobeHeatmapTile heatmap_tile;
                heatmap_tile.zoom = tile.zoom;
                heatmap_tile.virtual_x = tile.virtual_x;
                heatmap_tile.tile_y = tile.tile_y;
                const QVector<MapGlobeHeatmapStamp> tile_stamps =
                    this->heatmap_scene.stampsForTile(heatmap_tile, &cell.layout_cache);
                if (tile_stamps.isEmpty())
                {
                    // Nothing on this tile: no cell.
                    if (cell.page >= 0)
                        this->heatmap_slot_owners[cell.page][cell.slot] = 0;
                    cell.page = -1;
                    cell.slot = -1;
                    cell.revision = revision;
                }
                else if (cell.page >= 0 || allocateHeatmapCell(&cell))
                {
                    this->heatmap_slot_owners[cell.page][cell.slot] = key;
                    const float cell_x = float((cell.slot % kHeatmapCellsPerRow) * kHeatmapCellSize);
                    const float cell_y = float((cell.slot / kHeatmapCellsPerRow) * kHeatmapCellSize);
                    // The whole cell, cleared first (negative solid fraction).
                    for (const float (&corner)[2] : kStampCorners)
                    {
                        HeatmapBakeVertex vertex;
                        vertex.corner_x = corner[0];
                        vertex.corner_y = corner[1];
                        vertex.center_x = 0.5f * float(kHeatmapCellSize);
                        vertex.center_y = 0.5f * float(kHeatmapCellSize);
                        vertex.radius = 0.5f * float(kHeatmapCellSize);
                        vertex.solid_fraction = -1.0f;
                        vertex.cell_x = cell_x;
                        vertex.cell_y = cell_y;
                        clears[cell.page].append(vertex);
                    }
                    for (const MapGlobeHeatmapStamp &stamp : tile_stamps)
                    {
                        for (const float (&corner)[2] : kStampCorners)
                        {
                            HeatmapBakeVertex vertex;
                            vertex.corner_x = corner[0];
                            vertex.corner_y = corner[1];
                            vertex.center_x = float(stamp.center_x_pixels);
                            vertex.center_y = float(stamp.center_y_pixels);
                            vertex.radius = float(stamp.radius_pixels);
                            vertex.solid_fraction = solid_fraction;
                            vertex.red = float(stamp.color.redF());
                            vertex.green = float(stamp.color.greenF());
                            vertex.blue = float(stamp.color.blueF());
                            vertex.cell_x = cell_x;
                            vertex.cell_y = cell_y;
                            stamps[cell.page].append(vertex);
                        }
                    }
                    baked_keys[cell.page].append(key);
                    cell.revision = revision;
                    ++bakes;
                }
                else
                {
                    // Every cell is drawn this frame: try again next frame.
                    result->pending = true;
                }
            }
        }
        if (cell.page >= 0 && index < this->window_imagery.size())
        {
            TileImagery &state = this->window_imagery[index];
            state.heatmap_page = cell.page;
            // Texel centres of the cell's border: no neighbour bleeds in.
            const float cell_x = float((cell.slot % kHeatmapCellsPerRow) * kHeatmapCellSize);
            const float cell_y = float((cell.slot / kHeatmapCellsPerRow) * kHeatmapCellSize);
            state.heatmap_uniform[0] = (cell_x + 0.5f) / float(kHeatmapPageSize);
            state.heatmap_uniform[1] = (cell_y + 0.5f) / float(kHeatmapPageSize);
            state.heatmap_uniform[2] = float(kHeatmapCellSize - 1) / float(kHeatmapPageSize);
            state.heatmap_uniform[3] = float(kHeatmapCellSize - 1) / float(kHeatmapPageSize);
            ++result->heatmap_tiles;
        }
    }

    // Bake views (ordered before the map view in render()). Render owns
    // transient allocations, render targets and GPU submissions.
    for (int page = 0; page < HeatmapPageCount; ++page)
    {
        if (clears[page].isEmpty())
            continue;
        const bool baked = this->heatmap_gpu.bakePage(
            bgfx::ViewId(this->heatmap_bake_first_view + page), page,
            clears[page].constData(), std::uint32_t(clears[page].size()),
            stamps[page].constData(), std::uint32_t(stamps[page].size()));
        if (!baked)
        {
            // Roll back revision stamps: retry the page on a later frame.
            for (const quint64 key : baked_keys[page])
                this->heatmap_cells[key].revision = 0;
            result->pending = true;
            continue;
        }
        result->heatmap_bakes += baked_keys[page].size();
    }
}
