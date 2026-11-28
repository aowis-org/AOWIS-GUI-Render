# Globe horizon and terrain benchmarks

The original floor comparison and the later SSE/adaptive sweeps remain
available as diagnostic tools. Neither SSE nor adaptive triangulation is
recommended for ordinary use. See [qualification outcome and decision](#qualification-outcome-and-decision).

## Run

Build the Render tests (`./compile_linux_tests.sh`) and rebuild the host GUI
against the patched Render library. Launch the GUI from a shell, replacing
`/path/to/aowis-gui` with the real executable:

```sh
AOWIS_MAP_RENDER_DIAGNOSTICS=1 AOWIS_GLOBE_MIN_FORESHORTENING=0.125 \
  AOWIS_BGFX_DEBUG=1 /path/to/aowis-gui 2>&1 | tee horizon-0125.log
```

Repeat in a fresh process with `0.25`, `0.5`, and `1.0` and separate log
files. `1.0` disables angle-related LOD reduction only. Ordinary distance
LOD, horizon and view-cone culling, and both quadtree budgets remain active.
The override is read once per process. Invalid values outside [0.125, 1.0]
fall back to the default with a warning. Unset the override for normal use.

`AOWIS_BGFX_DEBUG=1` forces continuous redraw and shows a text overlay. Use
it consistently for fixed-camera throughput comparisons, not to measure
normal idle power or frame pacing. Capture clean screenshots in separate
runs without the debug overlay. Keep wireframe off for the main benchmark.

## Cases and controls

Use the same actual camera pose (target longitude/latitude, yaw, pitch,
distance, vertical offset/lift or eye pose), viewport size, FOV, terrain
reduction, vertical exaggeration, imagery provider, and renderer backend.
Start with terrain reduction 0, exaggeration 1, and then repeat the normal
user setting. Suggested scenes: a recognizable Alpine peak (Matterhorn),
an isolated volcano, an extended mountain skyline, flat terrain, and a
straight-down control. Include a low grazing view and a zoomed-out view.

Warm the cache for each variant; wait for terrain and imagery to settle.
For each fixed camera use at least 20 seconds of steady-state counters and
repeat three times. Retain screenshots with the same pose; do not treat
`1.0` as ground truth (the DEM can still be coarse). Compare skyline pixel
positions and landmark silhouette against a finer DEM reference when one is
available. Record cold-cache load time separately from steady-state work.

## Counters

`AOWIS_MAP_RENDER_DIAGNOSTICS=1` emits cumulative JSON snapshots, at most
every five seconds when frames are presented. Subtract two snapshots from
the same stable-camera interval (never across process launches).

- `globe_leaf_selection`: number and CPU duration of quadtree selections;
  divide `globe_visited_nodes` and `globe_selected_leaves` deltas by this.
- `globe_visit_budget_reached` / `globe_leaf_budget_reached`: selections
  reaching the existing 20,000-node / 3,000-leaf limits. Nonzero deltas
  flag possible coverage truncation; inspect screenshots for missing areas.
- `globe_surface_frame`: number and CPU duration of surface preparation and
  draw submission; divide the following surface count deltas by this.
- `globe_surface_tiles_drawn`, `globe_surface_triangles`: successfully
  submitted window draws and triangles, including skirts but excluding caps,
  sky, wireframe and network. Counts are not GPU rasterized primitives.
- `globe_surface_relief_tiles`, `globe_surface_own_dem_tiles`: successfully
  drawn tiles with any DEM mesh or with their own DEM mesh, respectively.
  Tiles without a DEM by design (e.g. below minimum zoom) are not counted.
- `globe_surface_pending_frames`: frames with pending surface work. Zero is
  not proof that every requested tile is available; inspect DEM counts.
- Existing `frames`, `bgfx_present`, `tile_globe_upload` counters supply
  overall frame wall time, present wall time, and imagery upload counts.
  Frame timing can include vsync; none of these counters is GPU execution
  time. GPU timing, memory, network bytes, and numerical skyline error
  require separate profiling/reference data.

Use `tools/summarize_globe_benchmark.py LOG` for the last two snapshots, or
`tools/summarize_globe_benchmark.py LOG --intervals 4` for the last four
snapshot intervals. Ensure those intervals are entirely within the same
stationary scene. The script prints interval averages, not percentiles.

## Stage 2: automated fixed-camera sweep (desktop native bgfx window)

Rebuild the Render library and host GUI. Start the desktop GUI with:

```sh
export AOWIS_MAP_RENDER_DIAGNOSTICS=1
export AOWIS_GLOBE_BENCHMARK=1
unset AOWIS_BGFX_DEBUG AOWIS_GLOBE_MIN_FORESHORTENING
/path/to/aowis-gui
```

In the 3D map choose the desired scene; wait for the initial DEM to settle.
Use terrain detail reduction 0 and vertical exaggeration 1 for the first
comparison. Keep imagery on and wireframe off. Focus the map and press
**B** (no modifiers). The sweep tests 0.125, 0.25, 0.5, and 1.0, in that order.
Press **B** again to cancel, or after completion/cancellation to restart.
The shortcut is reserved in the focused window of the visible globe, including
when keyboard focus moves from the embedded map to its host. Text inputs and
other windows retain their ordinary keys. The log records each accepted B press.
The benchmark-only HUD shows readiness, the
current case and phase, quiet-window/measurement progress, and the final
completion or stop reason. The result remains visible until another run.
The notice is omitted from benchmark screenshots. No restarts or manual camera matching
are necessary. The ordinary launch floor is restored on completion or
cancellation. The shortcut is opt-in and only starts on a native desktop
map with diagnostics enabled and no secondary bgfx clients/probes.

The camera is retained in place, including its current terrain-follow height
and collision lift (terrain-follow updates pause during the sweep). Actual
camera motion, resize, changing the checked rendering settings, leaving the
globe, or shutting down the device aborts the sweep instead of mixing poses.
This is not a persistent camera bookmark/import feature. Do not change the
provider catalog, network, overlays, theme or other GUI state during a run.

Each case waits for local imagery/DEM requests and reported upstream activity,
mesh work, uploads and surface revisions to settle for five seconds. It then
measures a 20-second uninterrupted quiet interval; new work restarts that
interval. A case times out after five minutes rather than silently measuring
loading. A failed or unavailable tile can still be quiet, so inspect the DEM
coverage, budget counters and screenshots. This is a warm-cache/steady-state
comparison, not a controlled cold-cache benchmark; repeat sweeps for variance.

The benchmark forces continuous frames without debug text. When bgfx supplies
valid, distinct completed GPU timestamp pairs, their duration and sample count
are recorded; otherwise GPU timing is unavailable. These are device frame
queries, possibly delayed, not isolated terrain timings. Counters are sampled
at frame boundaries; the screenshot submission is outside the measured interval.

Output goes to `~/aowis-horizon-benchmark-<UTC timestamp>/` (exact directory
printed in the log). Each case produces a JSON with the scene, counter
snapshots and GPU statistics. The default bgfx screenshot callback is asked to
write a TGA (`0125.tga`, etc.) of the native map framebuffer. Capture depends
on the backend and pinned bgfx; verify the files exist. If not, the summary
explicitly reports the missing screenshots. GUI chrome outside the map is
not captured. The regular HUD remains enabled.

```sh
python3 tools/summarize_globe_sweep.py ~/aowis-horizon-benchmark-<timestamp>
```

Keep the output directory (four JSON files and four TGA screenshots when
supported), and repeat from another scene, preferably flat terrain as a
control. The script rejects mismatched scenes and reports incomplete sweeps.


## Experimental terrain geometric-error sweep

With v2 MAP tiles, set `AOWIS_MAP_RENDER_DIAGNOSTICS=1`,
`AOWIS_GLOBE_BENCHMARK=1`, and `AOWIS_GLOBE_BENCHMARK_MODE=sse` before
launching the native desktop GUI. Press B in the 3D map. This uses the same
fixed-pose warmup, measurement and screenshot facility, holding the imagery
foreshortening floor at 0.125 and comparing error thresholds off, 8, 4 and 2
logical pixels. The reports and screenshots have names `sse-off`, `sse-8`,
`sse-4`, and `sse-2`. The existing `tools/summarize_globe_sweep.py` recognizes
both benchmark modes. With the mode variable unset, the original floor sweep
runs with terrain-error refinement disabled. Either sweep restores the launch
settings at completion/cancellation.

To experiment outside a sweep, `AOWIS_GLOBE_TERRAIN_ERROR_PX=4` enables the
policy; the default is 0 (off) until measured. Values below 0.5 except zero
are rejected. The threshold applies to estimated vertical residuals at native
DEM pixel centres, scaled by exaggeration and projected using the actual eye,
visibility sphere nearest distance, vertical FOV and logical viewport height.
It is not a certified continuous mesh or pixel error bound. The projected
error is not reduced by imagery foreshortening. Both positive and negative
residual maxima matter. Partial metadata provides positive evidence only;
unknown metadata falls back to normal imagery selection and normal DEM
requests. No speculative requests for every ancestor or below-minimum tiles.

The ordinary imagery selection seeds a geometry-only refinement pass. A
single residual maximum applies to the whole covering DEM tile, so it can
overrefine adjacent subregions. The current DEM level must be below the native maximum.
Separate hysteresis merges error-only splits below half the threshold. At
most 128 additional splits are allowed per selection. First build the ordinary
imagery selection, then rank eligible leaves in a global priority queue. The
ranking uses projected residuals with a distance floor of half the centre
distance (at least one metre) and boosts summit underestimation up to 4x at
near-grazing angles. The eligibility threshold itself is unchanged. Newly
exposed children compete with the remaining candidates; ties use the position
key. This is a heuristic for silhouette relevance, not a skyline test.
A split is committed only if all visible children fit the existing global
node/leaf budgets; otherwise the parent remains. No speculative tile requests
are added by selection. The cap is a safety measure, not a guarantee of the
target error or a frame budget. Evicted or missing metadata can return a region
to ordinary selection. The summary reports extra splits, unknown/partial
metadata and candidates deferred by any budget. The old budget-fallback
counter remains for interpreting older reports. Reports identify the new
policy as `priority-v2-independent-imagery`. Compare the skyline as well as
workload; no claim of improved accuracy is made until compared against a
finer reference.

Every extra SSE geometry leaf inherits the imagery target of its ordinary
imagery ancestor, including across multiple refinement levels. Requests are
deduplicated by provider tile key and never request finer imagery solely due
to SSE. Atlas sampling starts at that target and uses its exact UV subrectangle,
falling back to coarser ancestors if the target is missing. It does not sample
finer cached images in SSE-only patches. The DEM zoom, geometry coordinates,
picking, skirts and heatmap placement still use the geometry leaf. There is no
change to tile formats or provider caches. This is one seeded tree with distinct
geometry and imagery LODs, not two completely independent traversals.

The summary includes `Imagery targets/selection` (unique logical imagery
addresses, before provider zoom clamping) and `Terrain-only leaves/selection`
(geometry patches finer than their target). At a fixed scene, the former
should remain equal to the SSE-off case even as the latter grows. These
counts are not network transfers or cache misses; the warm-cache benchmark
cannot measure cold-cache third-party bandwidth. Geometry triangle counts
are not expected to fall from imagery decoupling alone.

## Combined SSE/adaptive terrain sweep

Launch the rebuilt native GUI from the same shell:

```sh
export AOWIS_MAP_RENDER_DIAGNOSTICS=1
export AOWIS_GLOBE_BENCHMARK=1
export AOWIS_GLOBE_BENCHMARK_MODE=combined
```

The B shortcut runs the following four cases in one fixed camera pose:

| Case | DEM error refinement (logical px) | Adaptive tolerance cap (m) |
| --- | ---: | ---: |
| baseline | 0 | 0 |
| sse | 4 | 0 |
| adaptive | 0 | 32 |
| combined | 4 | 32 |

The foreshortening floor is always 0.125. The adaptation cap is not a fixed
error tolerance: the existing physical-pixel 0.5 px budget, near-field guard
and hysteresis remain in force. The cases override the launch settings only
on the benchmark surface, including explicitly disabling retained adaptive
indices for the first two cases. The ordinary launch settings are restored
on completion or cancellation. Existing floor and `sse` modes remain intact.

Disable wireframe, choose a low-angle mountain scene and wait for the initial
terrain to load. Press B once; do not move the camera. The existing quiet
windows and timeouts apply. Reports are named `baseline.json`, `sse.json`,
`adaptive.json`, `combined.json` and matching `.tga` screenshots. The existing
summary tool accepts the new directory without additional Python packages:

```sh
python3 tools/summarize_globe_sweep.py ~/aowis-horizon-benchmark-<timestamp>
```

New counters record actually submitted adaptive tiles and triangles saved
relative to regular topology for the **same** submitted leaves, including
skirts. The report includes separate pre-measurement and steady-state
mesh-worker build counts and elapsed durations. Worker duration includes
stale/discarded work, is not main-thread CPU time, and the adaptive timing is
a subset of the whole mesh-worker timing. The pre-measurement interval can
include loading/retries and the fixed quiet warmup, so it is not a cold-cache
benchmark. If worker activity persists into measurement, the summary warns.
The summary rejects nonzero adaptive draw counts in an explicitly disabled
case and warns if adaptation never occurred in an enabled case.

The screenshots allow relative skyline comparisons between regular and
adaptive variants at the same DEM selection policy. Absolute skyline error
requires an independent finer reference; no accuracy is inferred solely from
triangle savings. A repeat run on the warm cache helps check order effects.
No caches are cleared by the benchmark; normal requests for missing DEMs
remain enabled according to the server's existing settings.


## Qualification outcome and decision

Recorded 2026-11-28, using the `combined` sweep on the development workstation:
BGFX Vulkan, 1920 × 1080, 45° FOV, 12.67 km camera distance, 13.14° pitch,
terrain reduction 1, vertical exaggeration 1, hillshade on, wireframe off.
The reported catalog was Copernicus z8–14 (overview/native split not advertised
in this run). Each measurement lasted approximately 20 seconds, with no
mesh-worker builds or imagery uploads during the steady-state intervals.

| Metric | Baseline | SSE | Adaptive | Combined |
| --- | ---: | ---: | ---: | ---: |
| FPS | 48.89 | 25.95 | 48.84 | 31.93 |
| GPU ms (whole frame) | 18.68 | 36.30 | 18.69 | 29.48 |
| Drawn tiles/frame | 210 | 550 | 210 | 550 |
| Submitted terrain triangles/frame | 463504 | 1246864 | 446896 | 1222576 |
| Adaptive tiles/frame | 0 | 0 | 21 | 89 |
| Adaptive triangle savings vs same regular leaves | 0% | 0% | 3.58% | 1.95% |

SSE increased submitted triangles by about 169%; combined rendering remained
about 35% slower in FPS than baseline. Adaptive alone yielded no meaningful
steady-state FPS gain. The developer also reported worse perceived navigation
performance. Before the sweep, cumulative diagnostics recorded 9698 mesh-worker
executions, including 7683 adaptive builds; these are not controlled navigation
measurements and do not establish causality. This one scene is not a universal
performance claim, and GPU timing is for the entire frame, not terrain alone.

**Decision:** retain both experiments, disabled by default, and stop further
terrain optimization until a concrete user-facing problem warrants it. Keep
the 0.125 foreshortening floor, conservative horizon visibility, corrected
regular-mesh intersections, independent imagery targets, ETOPO fallback and
source geometric-error metadata. No production default change, cache invalidation,
source download or terrain regeneration is needed.

For ordinary launches, clear experimental overrides and restart the host:

```sh
unset AOWIS_GLOBE_TERRAIN_ERROR_PX AOWIS_GLOBE_ADAPTIVE_TERRAIN_M
unset AOWIS_GLOBE_MIN_FORESHORTENING AOWIS_GLOBE_BENCHMARK
unset AOWIS_GLOBE_BENCHMARK_MODE AOWIS_MAP_RENDER_DIAGNOSTICS AOWIS_BGFX_DEBUG
```

If terrain performance becomes a real limitation, reproduce it first and
measure moving-camera frame-time percentiles, stalls, rebuilds and upload
costs on the target device. Use the fixed-camera sweep for controlled
comparisons, not as proof of navigation smoothness. Keep correctness and
engineering elevation queries separate from visual optimization.
