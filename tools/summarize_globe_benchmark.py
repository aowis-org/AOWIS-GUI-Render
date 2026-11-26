#!/usr/bin/env python3
"""Summarize a stationary-camera interval from cumulative render diagnostics."""
import argparse
import json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log')
    parser.add_argument('--intervals', type=int, default=1)
    args = parser.parse_args()
    if args.intervals < 1:
        parser.error('--intervals must be positive')
    samples = []
    with open(args.log, encoding='utf-8', errors='replace') as source:
        for line in source:
            start = line.find('{')
            if start < 0:
                continue
            try:
                obj, _ = json.JSONDecoder().raw_decode(line[start:])
            except ValueError:
                continue
            if isinstance(obj, dict) and obj.get('kind') == 'aowis_map_render_diagnostics':
                if samples and obj['elapsed_ms'] <= samples[-1]['elapsed_ms']:
                    samples.clear()  # A new process/session (or duplicate timestamp).
                samples.append(obj)
    if len(samples) <= args.intervals:
        parser.error('not enough diagnostic snapshots for the requested interval')
    a, b = samples[-args.intervals-1], samples[-1]
    def delta(key, section='counts'):
        return b.get(section, {}).get(key, 0) - a.get(section, {}).get(key, 0)
    def average(key, denominator, section='counts'):
        n = delta(denominator)
        return f'{delta(key, section)/n:,.2f}' if n > 0 else 'n/a'
    if any(delta(k) < 0 for k in b['counts']):
        parser.error('counters reset within the selected interval')
    elapsed = (b['elapsed_ms'] - a['elapsed_ms']) / 1000
    print(f'Interval: {elapsed:.2f} s; {delta("globe_surface_frame"):,.0f} globe surface frames')
    if delta('globe_surface_frame') <= 0:
        parser.error('no globe surface frames in selected interval')
    for key, label in [('globe_surface_tiles_drawn', 'Window tiles drawn/frame'),
                       ('globe_surface_triangles', 'Window triangles/frame'),
                       ('globe_surface_relief_tiles', 'DEM relief tiles/frame'),
                       ('globe_surface_own_dem_tiles', 'Own DEM tiles/frame'),
                       ('globe_surface_pending_frames', 'Pending-frame fraction')]:
        print(f'{label}: {average(key, "globe_surface_frame")}')
    print(f'Surface CPU ms/frame: {average("globe_surface_frame", "globe_surface_frame", "total_duration_ms")}')
    print(f'Quadtree CPU ms/selection: {average("globe_leaf_selection", "globe_leaf_selection", "total_duration_ms")}')
    for key in ('globe_visited_nodes', 'globe_selected_leaves'):
        print(f'{key}/selection: {average(key, "globe_leaf_selection")}')
    for key in ('globe_leaf_budget_reached', 'globe_visit_budget_reached', 'tile_globe_upload'):
        print(f'{key}: {delta(key):,.0f}')
    print(f'Overall frame wall ms: {average("frames", "frames", "total_duration_ms")}')
    print(f'Present wall ms: {average("bgfx_present", "bgfx_present", "total_duration_ms")}')
    print('Note: interval averages; CPU/present wall times are not GPU execution times.')


if __name__ == '__main__':
    main()
