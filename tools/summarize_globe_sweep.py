#!/usr/bin/env python3
"""Compare fixed-camera horizon benchmark reports; no third-party packages."""
import argparse
import json
from pathlib import Path


CASES = ('0125', '0250', '0500', '1000')
ERROR_CASES = {'sse-off': 0, 'sse-8': 8, 'sse-4': 4, 'sse-2': 2}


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
    return {
        'seconds': seconds,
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
    if error_mode and any((args.directory / f'{case}.json').is_file() for case in CASES):
        parser.error('mixed benchmark modes in one directory')
    cases = tuple(ERROR_CASES) if error_mode else CASES
    for case in cases:
        path = args.directory / f'{case}.json'
        if not path.is_file():
            warnings.append(f'{case}: missing report (sweep incomplete)')
            continue
        try:
            report = json.loads(path.read_text(encoding='utf-8'))
            if error_mode:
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
        if error_mode and result['error_budget_fallback']:
            warnings.append(f'{case}: error refinement fell back to imagery selection')
        if error_mode and result['error_deferred']:
            warnings.append(f'{case}: terrain-error candidates deferred by refinement budgets')
        if error_mode and ERROR_CASES[case] and result['error_unavailable']:
            warnings.append(f'{case}: some eligible nodes lack error metadata')
        if result['own_dem'] == 0:
            warnings.append(f'{case}: no own DEM tiles; not a valid relief comparison')
    if not reports:
        parser.error('no case reports found')
    scene = reports[0][0]['scene']
    if any(report['scene'] != scene for report, _ in reports):
        parser.error('camera or scene differs between reports')
    print('Fixed scene:', json.dumps(scene, sort_keys=True))
    if error_mode:
        policies = {r.get('terrain_error_policy', 'legacy-traversal') for r, _ in reports}
        if len(policies) != 1:
            parser.error('mixed terrain error policies in one directory')
        print('Terrain-error sweep (logical pixels; 0 = disabled; floor fixed at 0.125)')
        print('Terrain error policy:', next(iter(policies)))
        print(f'{"Metric":<27}' + ''.join(f'{r["error_threshold_px"]:>12.1f}' for r, _ in reports))
    else:
        print(f'{"Metric":<27}' + ''.join(f'{r["floor"]:>12.3f}' for r, _ in reports))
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
    if error_mode:
        rows += [('Error splits/selection', 'error_splits'),
                 ('Unknown error/selection', 'error_unavailable'),
                 ('Partial error/selection', 'error_partial'),
                 ('Deferred splits/selection', 'error_deferred'),
                 ('Error budget fallbacks', 'error_budget_fallback')]
    for label, key in rows:
        def fmt(value):
            return f'{value:>12,.2f}' if value is not None else f'{"n/a":>12}'
        print(f'{label:<27}' + ''.join(fmt(m[key]) for _, m in reports))
    for warning in warnings:
        print('WARNING:', warning)
    print('GPU values are backend-reported whole-frame timing, not isolated terrain time.')
    return 1 if len(reports) != len(cases) else 0


if __name__ == '__main__':
    raise SystemExit(main())
