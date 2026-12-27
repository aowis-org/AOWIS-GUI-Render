# Native DEM terrain (increment 1)

The current renderer uses normalized Web Mercator XYZ terrain tiles for its
global terrain LOD. These tiles are generated from the DEM, but their vertex
positions and encoded heights are not the original DEM lattice. The
`/terrain/v1/native/grid` Map server endpoint instead returns the provider's
original sample positions (EPSG:4326), vertical datum and float32 heights.

This increment adds CPU-side source-window decoding and a native mesh builder.
It does not replace the existing quadtree surface or change runtime drawing.

- The wire decoder checks the dataset, CRS, datum, dimensions and exact payload
  size. Negative elevations and NaN no-data remain intact.
- A window is partitioned into rectangular patches of up to 65 by 65 samples,
  with a shared edge. Every original sample is retained. The topology uses
  the existing globe diagonal/winding and 16-bit index format. Faces with
  missing elevations are omitted. Normals at internal patch edges use the
  same neighboring elevations.
- Globe positions use the existing WGS84/ECEF projection, double precision
  relative to the retained origin, and the same vertical exaggeration as
  the existing terrain. Datum metadata is retained, not converted.
- Imagery UVs are projected independently from the source sample coordinates.
  The mesh is not yet clipped to texture tile boundaries.

The hydrology grid is cell-centred: its heatmap cell edges lie half a source
sample spacing from the DEM mesh vertices. Exact alignment means the heatmap
cell centre lands on the original DEM sample, not that every raster rectangle
edge should coincide with a triangle edge.

## Native acquisition (increment 2)

The existing Map terrain repository and REST transport now expose native
windows. Stable 1/32-degree geographic addresses define cache identity and
core extents; the 1/512-degree halo gives adjacent Copernicus GLO30 requests
overlap. These bounds are only a request envelope, never a new DEM lattice:
coordinates and elevations always come from the returned source geometry.
A window crossing a source spacing change or unsupported coverage can fail
without changing the existing XYZ path. Mixed-grid stitching is deferred.

The repository decodes native replies on the existing terrain decode pool,
keeps up to four requests in flight, caches 64 MiB of decoded native data
and uses the existing retry-delay policy. Native cache entries are snapshots
with shared ownership for mesh workers. Source cache deletion invalidates
native data and older attempts cannot repopulate the cache.

This is the REST acquisition path. Standalone's in-process transport still
reports native windows unavailable and retains the normalized fallback;
it will need an adapter to the MAP library native-grid API.

## Close-range live rendering (increment 3)

The bgfx globe uses native Copernicus GLO30 geometry tiles at XYZ zoom 17
and finer when the terrain is at the dataset's maximum detail. Requests use
the existing visible terrain priority. Replacement meshes are bounded to
eight builds per frame. Native triangles are clipped in the existing tile's
UV space, preserving source vertices inside the tile and interpolating only
where a triangle crosses an imagery boundary. The original XYZ leaf address
and local UV convention therefore continue to drive imagery and heatmaps.
The retained vertex pool and custom index-buffer path are reused.

The tile is replaced only if its full surface is covered by one native
window. No-data, unsupported coverage and mixed grid boundaries use the
normalized fallback. Skirts mask edges, including native-to-normalized
transitions; this is not yet a continuous mixed-LOD stitching algorithm.
Picking and draping use the retained surface triangles, excluding skirts.
The native terrain wireframe instead uses only original DEM triangle edges
clipped to the tile. The line indices reference the same retained surface
vertices, but imagery-tile cuts and triangulation fan edges do not appear. The collision export can consume the same
surface prefix, but walking/physics-coverage tiles deliberately stay
normalized for this increment, pending the navigation consistency work.

To compare with the existing renderer, launch the GUI with
`AOWIS_GLOBE_NATIVE_DEM=0`. Native close-range mode is otherwise enabled.
Standalone (in-process MAP) remains on normalized terrain until its transport
adapter is implemented.

## Multi-window native terrain (increment 4)

The native-detail geometry selection now starts at XYZ zoom 14 (the terrain
detail setting still determines when the dataset reaches maximum detail).
All geographic core windows intersecting a geometry tile are requested using
the same repository. Overlapping samples are merged by their integer indices
on the source lattice, without interpolation or averaging. Any inconsistent
spacing, vertical datum or overlapping sample value rejects the mosaic; the
normalized tile remains visible. Missing acquisition and actual NaN no-data
are distinguished. One surrounding sample is retained when available for
normals; the existing halo can be insufficient near coverage/spacing changes.

Native tiles spanning more than 65 samples are built from non-overlapping
source quads in rectangular CPU patches, with shared source boundaries.
The combined source topology is clipped once, and interior vertices are
indexed rather than duplicated for every triangle. Coarser native tiles
have a larger per-frame build cost; an elapsed-time budget bounds further
work after each build. This is still synchronous per individual tile, not a
hard frame-time limit.

## Native geometry priority and verification (increment 5)

For Copernicus GLO30 geometry patches at XYZ zoom 14 and finer, original
source triangles are now preferred regardless of normalized terrain
detail reduction or maximum XYZ DEM zoom. XYZ controls patch size and
texture addressing, not the native sample spacing. Overview and
walking/physics-coverage tiles retain the previous policy.

While the source is being loaded or is unavailable, the normalized terrain
provides a temporary visual surface. The wireframe switch draws original
DEM edges for native tiles, and retained surface triangles for fallback
terrain; it must never leave terrain undrawn merely because native data
is unavailable. Turning the
wireframe on prints native transport availability and the numbers of native,
waiting, rejected and other terrain tiles in the retained window. The
explicit diagnostic switch `AOWIS_GLOBE_NATIVE_DEM=0` restores the normalized
terrain policy. Original DEM mesh preparation, native window request errors,
unsupported transport and rejected native meshes are logged.
`AOWIS_MAP_RENDER_DIAGNOSTICS=1` additionally reports cumulative counts of
actually submitted native terrain tiles and normalized fallback tiles in
native-detail regions.

## Remaining integration

1. Verify native terrain live and bring hydrology cell boundaries onto
   the same original sample-vertex topology; the current cell-centred
   hydrology results still have a half-cell offset.
2. Implement Standalone native transport and connect the native terrain to
   camera elevation sampling and walking/physics coverage.
3. Stitch native-to-normalized mixed LOD edges (skirts are still the fallback).
   Check live imagery, seams, picking and performance during pan, zoom and
   orbit.

Tests: `aowis-render-native-dem-grid`, `aowis-render-native-dem-mesh`,
`aowis-render-native-dem-window`, `aowis-render-native-dem-tile-clip`,
`aowis-render-globe-native-dem`, plus native cases in
`aowis-render-map-data` and `aowis-render-globe-terrain`.

Multi-window test: `aowis-render-native-dem-mosaic`.
