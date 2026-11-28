#!/usr/bin/env python3
"""Standard-library regression for the developer benchmark summarizer."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / 'tools' / 'summarize_globe_sweep.py'
ADAPTIVE = 'globe_surface_adaptive_tiles'
SAVED = 'globe_surface_adaptive_triangles_saved'
WORKER = 'globe_terrain_mesh_worker'
BUILD = 'globe_adaptive_mesh_build'


def fixture(case, threshold, cap):
    counts = dict.fromkeys(('frames', 'globe_surface_frame', 'globe_leaf_selection',
                            'globe_surface_triangles', 'globe_surface_tiles_drawn',
                            'globe_surface_relief_tiles', 'globe_surface_own_dem_tiles',
                            ADAPTIVE, SAVED, WORKER, BUILD), 0)
    warm = dict(counts)
    warm.update({WORKER: 10, BUILD: 4 if cap else 0})
    end = dict(warm)
    end.update(frames=100, globe_surface_frame=100, globe_leaf_selection=100,
               globe_surface_triangles=700000 if cap else 1000000,
               globe_surface_tiles_drawn=1000, globe_surface_relief_tiles=1000,
               globe_surface_own_dem_tiles=1000)
    if cap:
        end.update({ADAPTIVE: 400, SAVED: 300000})
    return {'kind': 'aowis_globe_combined_case', 'case': case, 'floor': .125,
            'error_threshold_px': threshold, 'adaptive_cap_m': cap, 'scene': {'camera': 1},
            'gpu_samples': 100, 'gpu_total_ms': 1000,
            'case_start': {'elapsed_ms': 0, 'counts': counts},
            'start': {'elapsed_ms': 5000, 'counts': warm,
                      'total_duration_ms': {WORKER: 12, BUILD: 3 if cap else 0}},
            'end': {'elapsed_ms': 25000, 'counts': end,
                    'total_duration_ms': {WORKER: 12, BUILD: 3 if cap else 0}}}


class SummaryTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def write(self, case, report):
        (self.root / (case + '.json')).write_text(json.dumps(report))

    def run_summary(self):
        return subprocess.run([sys.executable, str(SCRIPT), str(self.root)],
                              capture_output=True, text=True)

    def combined(self):
        for case, sse, cap in [('baseline', 0, 0), ('sse', 4, 0),
                               ('adaptive', 0, 32), ('combined', 4, 32)]:
            self.write(case, fixture(case, sse, cap))

    def test_combined(self):
        self.combined()
        result = self.run_summary()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('sse -> combined: submitted triangles -30.00%', result.stdout)
        self.assertIn('Warmup adaptive elapsed ms', result.stdout)

    def test_disabled_indices_rejected(self):
        self.combined()
        report = fixture('baseline', 0, 0)
        report['end']['counts'][ADAPTIVE] = 1
        self.write('baseline', report)
        result = self.run_summary()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('while adaptation disabled', result.stderr)

    def test_incomplete_and_mixed(self):
        self.combined()
        (self.root / 'combined.json').unlink()
        self.assertEqual(self.run_summary().returncode, 1)
        self.write('0125', {})
        self.assertIn('mixed benchmark modes', self.run_summary().stderr)

    def test_legacy_modes(self):
        for kind, cases in [('aowis_globe_horizon_case', [('0125', 0), ('0250', 0),
                                                          ('0500', 0), ('1000', 0)]),
                            ('aowis_globe_terrain_error_case', [('sse-off', 0), ('sse-8', 8),
                                                               ('sse-4', 4), ('sse-2', 2)])]:
            for case, threshold in cases:
                report = fixture(case, threshold, 0)
                report['kind'] = kind
                if kind == 'aowis_globe_horizon_case':
                    report['floor'] = int(case) / 1000
                report.pop('case_start')
                for snap in ('start', 'end'):
                    for key in (ADAPTIVE, SAVED, WORKER, BUILD):
                        report[snap]['counts'].pop(key)
                self.write(case, report)
            result = self.run_summary()
            self.assertEqual(result.returncode, 0, result.stderr)
            for case, _ in cases:
                (self.root / (case + '.json')).unlink()


if __name__ == '__main__':
    unittest.main()
