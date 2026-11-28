# Adaptive terrain triangulation — CPU qualification

This stage deliberately does not change the live globe, its GPU buffers,
wireframe, picking, navigation or SSE defaults. It qualifies an adaptive
index generator before introducing tile-specific topology into those paths.
No MAP, terrain wire format, external cache or provider changes are needed.

## Design

The existing grid is the reference surface, including its NE–SW cell
triangulation. The generator tests a square region for replacement by a fan
from its centre to every perimeter sample. If the region exceeds the spatial
error tolerance, it splits into four subregions. At two cells per side or
smaller, the existing regular triangles are kept. The result references the
original vertex grid; it does not change the vertex coordinates or allocate
new vertices. All unit boundary segments are retained, so adjacent adaptive
regions of different sizes have no T-junctions and existing tile skirts can
be appended unchanged. It is a quadtree fan method, not RTIN/MARTINI.

Use actual ECEF positions (preferably relative to the render origin), not just
DEM elevations: a constant-height patch on the globe is curved. For each
candidate, the difference between the reference and simplified surfaces is
piecewise affine over their common grid parameter domain. In exact arithmetic
the maximum Euclidean norm occurs at a vertex of the overlay of the two
triangulations. The algorithm evaluates the reference samples and the
intersections of the fan spokes with the reference grid's horizontal,
vertical and NE–SW diagonal edges. Floating point arithmetic introduces
rounding; this is not a formally certified bound. The measured error is
relative to the existing mesh, not the original Copernicus or ETOPO raster.
It does not bound normals, image distortion, actual pixel displacement or
silhouette error. Zero tolerance explicitly returns the old regular topology.

## Offline real-terrain benchmark

Build with the normal Render test script. The executable
`build-linux-tests/aowis-render-benchmark-adaptive-terrain` is built alongside
the desktop tests when the globe terrain pipeline is enabled. It reads
existing v2-format `.aowterrain` files using the production decoder
and constructs the same vertex grid as the globe mesh worker, at vertical
exaggeration 1. It does not access the network or any cache itself.

Pass existing files from the MAP normalized terrain cache (or previously
saved HTTP responses in canonical uncompressed format). Choose representative
flat, mountainous, isolated-summit and overview tiles. Do not request uncached
native tiles simply to run this benchmark.

```sh
./compile_linux_tests.sh
./build-linux-tests/aowis-render-benchmark-adaptive-terrain \
    /path/to/cached-flat.aowterrain \
    /path/to/cached-mountain.aowterrain
```

The benchmark reports CSV columns for surface triangles, the unchanged skirt
triangles, total triangles, maximum error in metres and CPU build time. Each
row covers the entire input DEM tile, subdivided into one, four or sixteen
geometry patches (`geometry_delta` 0, 1, 2). Delta 1 corresponds to the
normal one-level terrain detail reduction. All cases reuse the same vertex
positions at that delta. The CPU timing covers the adaptive index generator
and its allocations, not DEM decoding, regular grid creation, GPU uploads
or frame rendering. A tolerance of 0 is the regular reference; subsequent
rows measure 1, 2, 4, 8, 16 and 32 metres. The original vertex memory is not
reduced by this implementation.

## Integration sequence

1. Qualify triangle savings and CPU cost on real terrain at representative
   zooms, with the ordinary reference surface as a control.
2. Add retained per-tile adaptive index state and GPU resources with the
   regular shared index path as fallback. Generate indices off the render
   thread, preserve skirts and handle resource lifetime/rebasing correctly.
3. Use the actual selected topology for wireframe, ray intersections and
   drawn-surface draping; do not use the old cell-only intersection for an
   adaptive tile. Keep numerical/engineering DEM queries separate.
4. Add camera-dependent tolerance and hysteresis, plus fixed-camera
   comparisons of FPS, triangle counts, silhouette, draping and transitions.
   No default change until those measurements justify it.
