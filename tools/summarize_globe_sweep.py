#!/usr/bin/env python3
"""Compare fixed-camera horizon benchmark reports; no third-party packages."""
import argparse
import json
from pathlib import Path


CASES = ('0125', '0250', '0500', '1000')
ERROR_CASES = {'sse-off': 0, 'sse-8': 8, 'sse-4': 4, 'sse-2': 2}
COMBINED_CASES = {'baseline': (0, 0), 'sse': (4, 0),
                  'adaptive': (0, 32), 'combined': (4, 32)}


def metrics(report):
    a, b = report['start'], report['end']
    def delta(key, section='counts'):
        return b.get(section, {}).get(key, 0) - a.get(section, {}).get(key, 0)
    seconds = (b['elapsed_ms'] - a['elapsed_ms']) / 1000
    frames = delta('frames')
    surface_frames = delta('globe_surface_frame')
    selections = delta('globe_leaf_selection')
    if seconds <= 0 or min(frames, surface_frames, selections) <= 0:
        raise ValueError('empty or invalid measurement interval')
    if any(delta(key) < 0 for key in b['counts']):
        raise ValueError('counters reset during measurement')
    gpu_samples = report['gpu_samples']
    if gpu_samples < 0 or report['gpu_total_ms'] < 0:
        raise ValueError('invalid GPU timing')
    def optional_delta(key, section='counts'):
        if key not in a['counts'] or key not in b['counts']:
            return None
        return delta(key, section)
    def per_surface(key):
        value = optional_delta(key)
        return value / surface_frames if value is not None else None
    def warmup_delta(key, section='counts'):
        c = report.get('case_start', {})
        if key not in c.get('counts', {}) or key not in a['counts']:
            return None
        value = a.get(section, {}).get(key, 0) - c.get(section, {}).get(key, 0)
        if value < 0:
            raise ValueError('counters reset during warmup')
        return value
    saved = per_surface('globe_surface_adaptive_triangles_saved')
    triangles = delta('globe_surface_triangles') / surface_frames
    return {
        'seconds': seconds,
        'warmup_seconds': (a['elapsed_ms'] - report['case_start']['elapsed_ms']) / 1000
                          if 'case_start' in report else None,
        'adaptive_tiles': per_surface('globe_surface_adaptive_tiles'),
        'adaptive_saved': saved,
        'adaptive_saved_pct': 100 * saved / (triangles + saved)
                              if saved is not None and triangles + saved > 0 else None,
        'warmup_meshes': warmup_delta('globe_terrain_mesh_worker'),
        'warmup_mesh_ms': warmup_delta('globe_terrain_mesh_worker', 'total_duration_ms'),
        'warmup_adaptive_builds': warmup_delta('globe_adaptive_mesh_build'),
        'warmup_adaptive_ms': warmup_delta('globe_adaptive_mesh_build', 'total_duration_ms'),
        'steady_meshes': optional_delta('globe_terrain_mesh_worker'),
        'steady_mesh_ms': optional_delta('globe_terrain_mesh_worker', 'total_duration_ms'),
        'steady_adaptive_builds': optional_delta('globe_adaptive_mesh_build'),
        'steady_adaptive_ms': optional_delta('globe_adaptive_mesh_build', 'total_duration_ms'),
        'fps': frames / seconds,
        'frame_wall_ms': delta('frames', 'total_duration_ms') / frames,
        'present_ms': delta('bgfx_present', 'total_duration_ms') / frames,
        'surface_ms': delta('globe_surface_frame', 'total_duration_ms') / surface_frames,
        'quadtree_ms': delta('globe_leaf_selection', 'total_duration_ms') / selections,
        'gpu_ms': report['gpu_total_ms'] / gpu_samples if gpu_samples else None,
        'gpu_samples': gpu_samples,
        'tiles': delta('globe_surface_tiles_drawn') / surface_frames,
        'triangles': delta('globe_surface_triangles') / surface_frames,
        'relief': delta('globe_surface_relief_tiles') / surface_frames,
        'own_dem': delta('globe_surface_own_dem_tiles') / surface_frames,
        'visited': delta('globe_visited_nodes') / selections,
        'pending': delta('globe_surface_pending_frames'),
        'uploads': delta('tile_globe_upload'),
        'budget': delta('globe_leaf_budget_reached') + delta('globe_visit_budget_reached'),
        'imagery_targets': (delta('globe_imagery_targets') / selections
                            if 'globe_imagery_targets' in a['counts'] and 'globe_imagery_targets' in b['counts'] else None),
        'terrain_only_leaves': (delta('globe_terrain_only_leaves') / selections
                               if 'globe_terrain_only_leaves' in a['counts'] and 'globe_terrain_only_leaves' in b['counts'] else None),
        'error_splits': delta('globe_terrain_error_splits') / selections,
        'error_unavailable': delta('globe_terrain_error_unavailable') / selections,
        'error_partial': delta('globe_terrain_error_partial') / selections,
        'error_deferred': delta('globe_terrain_error_deferred') / selections,
        'error_budget_fallback': delta('globe_terrain_error_budget_fallback'),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    reports = []
    warnings = []
    error_mode = any((args.directory / f'{case}.json').is_file() for case in ERROR_CASES)
    combined_mode = any((args.directory / f'{case}.json').is_file() for case in COMBINED_CASES)
    floor_mode = any((args.directory / f'{case}.json').is_file() for case in CASES)
    if sum((error_mode, combined_mode, floor_mode)) > 1:
        parser.error('mixed benchmark modes in one directory')
    cases = tuple(COMBINED_CASES) if combined_mode else tuple(ERROR_CASES) if error_mode else CASES
    for case in cases:
        path = args.directory / f'{case}.json'
        if not path.is_file():
            warnings.append(f'{case}: missing report (sweep incomplete)')
            continue
        try:
            report = json.loads(path.read_text(encoding='utf-8'))
            if combined_mode:
                threshold, cap = COMBINED_CASES[case]
                if (report['kind'] != 'aowis_globe_combined_case' or report['floor'] != 0.125
                        or report['case'] != case or report['error_threshold_px'] != threshold
                        or report['adaptive_cap_m'] != cap):
                    raise ValueError('wrong combined case configuration')
            elif error_mode:
                if (report['kind'] != 'aowis_globe_terrain_error_case' or report['floor'] != 0.125
                        or report['error_threshold_px'] != ERROR_CASES[case]):
                    raise ValueError('wrong report kind, floor or error threshold')
            elif (report['kind'] != 'aowis_globe_horizon_case' or report['floor'] != int(case) / 1000
                  or report.get('error_threshold_px', 0) != 0):
                raise ValueError('wrong report kind or floor')
            result = metrics(report)
        except (ValueError, KeyError, TypeError, OSError) as exc:
            parser.error(f'{path}: {exc}')
        reports.append((report, result))
        image = args.directory / f'{case}.tga'
        if not image.is_file() or image.stat().st_size <= 18:
            warnings.append(f'{case}: screenshot not available; capture may be unsupported')
        if result['pending'] or result['uploads'] or result['budget']:
            warnings.append(f'{case}: pending frames, uploads or budget saturation; inspect case')
        if result['own_dem'] < result['relief']:
            warnings.append(f'{case}: relief includes fallback DEM; inspect coverage')
        if result['relief'] < result['tiles']:
            warnings.append(f'{case}: some drawn tiles have no relief (possibly below minimum DEM zoom)')
        if (error_mode or combined_mode) and result['error_budget_fallback']:
            warnings.append(f'{case}: error refinement fell back to imagery selection')
        if (error_mode or combined_mode) and result['error_deferred']:
            warnings.append(f'{case}: terrain-error candidates deferred by refinement budgets')
        if (error_mode or combined_mode) and report['error_threshold_px'] and result['error_unavailable']:
            warnings.append(f'{case}: some eligible nodes lack error metadata')
        if combined_mode:
            if result['adaptive_tiles'] is None or result['adaptive_saved'] is None:
                parser.error(f'{case}: missing adaptive draw counters')
            if cap == 0 and (result['adaptive_tiles'] or result['adaptive_saved']):
                parser.error(f'{case}: adaptive triangles submitted while adaptation disabled')
            if cap > 0 and not result['adaptive_tiles']:
                warnings.append(f'{case}: no adaptive tiles drawn; scene may be too close or too complex')
            if result['steady_meshes'] or result['steady_adaptive_builds']:
                warnings.append(f'{case}: mesh worker active during steady measurement; inspect work counts')
        if result['own_dem'] == 0:
            warnings.append(f'{case}: no own DEM tiles; not a valid relief comparison')
    if not reports:
        parser.error('no case reports found')
    scene = reports[0][0]['scene']
    if any(report['scene'] != scene for report, _ in reports):
        parser.error('camera or scene differs between reports')
    print('Fixed scene:', json.dumps(scene, sort_keys=True))
    if error_mode or combined_mode:
        policies = {r.get('terrain_error_policy', 'legacy-traversal') for r, _ in reports}
        if len(policies) != 1:
            parser.error('mixed terrain error policies in one directory')
        print('Combined SSE/adaptive sweep' if combined_mode else
              'Terrain-error sweep (logical pixels; 0 = disabled; floor fixed at 0.125)')
        print('Terrain error policy:', next(iter(policies)))
        if combined_mode:
            print(f'{"Metric":<33}' + ''.join(f'{r["case"]:>13}' for r, _ in reports))
        else:
            print(f'{"Metric":<33}' + ''.join(f'{r["error_threshold_px"]:>13.1f}' for r, _ in reports))
    else:
        print(f'{"Metric":<33}' + ''.join(f'{r["floor"]:>13.3f}' for r, _ in reports))
    rows = [('Seconds', 'seconds'), ('FPS (wall-clock)', 'fps'),
            ('Frame wall ms', 'frame_wall_ms'), ('Present wall ms', 'present_ms'),
            ('Surface CPU ms', 'surface_ms'), ('Quadtree CPU ms', 'quadtree_ms'),
            ('GPU ms (completed query)', 'gpu_ms'), ('GPU samples', 'gpu_samples'),
            ('Drawn tiles/frame', 'tiles'), ('Triangles/frame', 'triangles'),
            ('Relief tiles/frame', 'relief'), ('Own DEM tiles/frame', 'own_dem'),
            ('Visited nodes/selection', 'visited'), ('Pending frames', 'pending'),
            ('Imagery uploads', 'uploads'), ('Budget hits', 'budget')]
    if any(m['imagery_targets'] is not None for _, m in reports):
        rows += [('Imagery targets/selection', 'imagery_targets'),
                 ('Terrain-only leaves/selection', 'terrain_only_leaves')]
    if error_mode or combined_mode:
        rows += [('Error splits/selection', 'error_splits'),
                 ('Unknown error/selection', 'error_unavailable'),
                 ('Partial error/selection', 'error_partial'),
                 ('Deferred splits/selection', 'error_deferred'),
                 ('Error budget fallbacks', 'error_budget_fallback')]
    if combined_mode:
        rows += [('Adaptive tiles/frame', 'adaptive_tiles'),
                 ('Triangles saved/frame', 'adaptive_saved'),
                 ('Same-topology savings (%)', 'adaptive_saved_pct'),
                 ('Warmup elapsed s', 'warmup_seconds'),
                 ('Warmup worker builds', 'warmup_meshes'),
                 ('Warmup worker elapsed ms', 'warmup_mesh_ms'),
                 ('Warmup adaptive builds', 'warmup_adaptive_builds'),
                 ('Warmup adaptive elapsed ms', 'warmup_adaptive_ms'),
                 ('Steady worker builds', 'steady_meshes'),
                 ('Steady worker elapsed ms', 'steady_mesh_ms'),
                 ('Steady adaptive builds', 'steady_adaptive_builds'),
                 ('Steady adaptive elapsed ms', 'steady_adaptive_ms')]
    for label, key in rows:
        def fmt(value):
            return f'{value:>13,.2f}' if value is not None else f'{"n/a":>13}'
        print(f'{label:<33}' + ''.join(fmt(m[key]) for _, m in reports))
    if combined_mode:
        by_case = {r['case']: m for r, m in reports}
        for before, after in [('baseline', 'adaptive'), ('sse', 'combined'), ('baseline', 'combined')]:
            if before in by_case and after in by_case and by_case[before]['triangles'] > 0:
                change = 100 * (by_case[after]['triangles'] / by_case[before]['triangles'] - 1)
                print(f'{before} -> {after}: submitted triangles {change:+.2f}%')
        print('Screenshots support relative silhouette comparison; absolute DEM accuracy needs an independent reference.')
        print('Worker elapsed time includes discarded results and is not main-thread frame time.')
    for warning in warnings:
        print('WARNING:', warning)
    print('GPU values are backend-reported whole-frame timing, not isolated terrain time.')
    return 1 if len(reports) != len(cases) else 0


if __name__ == '__main__':
    raise SystemExit(main())
