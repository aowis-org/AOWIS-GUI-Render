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
it will need an adapter to the MAP library native-grid API. No native
requests are automatically scheduled by the globe yet.

## Remaining integration

1. Schedule native windows at native detail from the globe camera and connect
   the in-process Standalone adapter. Retain the current coarse global overview tiles.
2. Connect native patches to surface preparation and bgfx buffer submission.
   Separate imagery addresses from geometry addresses and handle texture
   boundaries and mixed native/overview edges without moving source vertices.
3. Switch terrain ray tests, draping, wireframe and Jolt collision consumers
   to the same retained topology. Keep existing fallback for unsupported
   datasets or missing native windows.
4. Verify native terrain and hydrology sample positions against the same
   server data; check seams during pan, zoom and orbit.

Tests: `aowis-render-native-dem-grid`, `aowis-render-native-dem-mesh`,
`aowis-render-globe-native-dem`.

Acquisition tests: `aowis-render-native-dem-window` and native cases in
`aowis-render-map-data`.
