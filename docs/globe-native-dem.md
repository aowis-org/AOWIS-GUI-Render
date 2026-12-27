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

## Remaining integration

1. Request/cache source windows at native detail through the existing map
   transport and repository. Use stable source-aligned windows with shared
   edges/neighbor samples; retain current coarse global overview tiles.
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
