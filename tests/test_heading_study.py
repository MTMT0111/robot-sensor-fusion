"""Check paired outage replay, synthetic compass timing and reproducibility."""

from contextlib import redirect_stderr, redirect_stdout
import csv
from dataclasses import replace
from io import StringIO
import json
from math import radians, remainder, tau
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from robot_sensor_fusion import Config, score
from robot_sensor_fusion.__main__ import run
from robot_sensor_fusion.core import NS
from tools.heading_study import EXAMPLES, ROUTES, WINDOWS, _compass, _load, main, run_case


class StudyTests(unittest.TestCase):
    def test_noise_matches_by_time_across_outages(self):
        samples, _ = _load('calibration')
        events = _compass(samples, 'calibration', 20)
        self.assertEqual(events[10:], _compass(samples, 'calibration', 30))
        self.assertEqual(events[20:], _compass(samples, 'calibration', 40))
        self.assertTrue(all(h.std_rad == radians(2) for h in events))
        self.assertEqual([h.t_ns for h in events], [samples[0].t_ns + i*NS for i in range(21, 51)])
        residual = remainder(events[0].yaw_rad - samples[21*50].yaw_rad, tau)
        self.assertAlmostEqual(residual, .014729807743462886, places=12)
        self.assertNotEqual(events, _compass(samples, 'evaluation', 20))
        stamps = {h.t_ns for h in events}
        changed = [s if s.t_ns in stamps else replace(s, yaw_rad=1.7) for s in samples]
        self.assertEqual(_compass(changed, 'calibration', 20), events)

    def test_first_measurement_and_baseline_identity(self):
        samples, dropped, recovered, stamps = run_case('evaluation', 10, 20)
        _, baseline, _ = run(EXAMPLES / 'evaluation', Config(), (10, 20))
        self.assertEqual(dropped.poses, baseline.ekf.poses)
        self.assertEqual(dropped.covariances, baseline.ekf.covariances)
        self.assertEqual(dropped.metrics, baseline.ekf.metrics)
        self.assertEqual(stamps, [samples[0].t_ns + s*NS for s in range(21, 101)])
        self.assertEqual(recovered.diagnostics['accepted'], len(stamps))
        first = 21*50
        self.assertEqual(dropped.poses[:first], recovered.poses[:first])
        self.assertEqual(dropped.covariances[:first], recovered.covariances[:first])
        self.assertLess(recovered.covariances[first][2][2], dropped.covariances[first][2][2])
        # The post-outage score includes the wait before the first heading.
        post = score(samples[1001:], recovered.poses[1001:])
        self.assertAlmostEqual(post['position_rmse_m'], .43377138, delta=1e-8)
        self.assertAlmostEqual(post['yaw_rmse_rad'], .05639072, delta=1e-8)

    def test_cli_reproduces_all_pairs_and_refuses_overwrite(self):
        with TemporaryDirectory() as tmp:
            target = Path(tmp) / 'paired.csv'
            output = StringIO()
            with redirect_stdout(output):
                main(['--csv', str(target)])
            summary = json.loads(output.getvalue())
            self.assertEqual(summary['cases'], 12)
            self.assertEqual(summary['events']['heading_observations'], 660)
            self.assertEqual(summary['events']['accepted'], 660)
            self.assertEqual(summary['metrics']['post_position_rmse_m']['lower_with_compass'], 12)
            self.assertEqual(summary['metrics']['final_position_error_m']['lower_with_compass'], 10)
            archived = EXAMPLES.parent / 'docs' / 'heading.csv'
            self.assertEqual(target.read_bytes(), archived.read_bytes())
            with target.open(encoding='utf-8', newline='') as stream:
                rows = list(csv.DictReader(stream))
            cases = [(route, lo, hi, method) for route in ROUTES for lo, hi in WINDOWS
                     for method in ('imu_resume', 'compass')]
            self.assertEqual([(r['route'], int(r['drop_start_s']), int(r['drop_end_s']), r['method'])
                              for r in rows], cases)
            for row in rows:
                end = int(row['drop_end_s'])
                self.assertEqual(int(row['removed_gyro_rows']), 2000)
                self.assertEqual(int(row['post_samples']), int(row['samples'])-50*end-1)
                expected = int(row['post_samples'])//50 if row['method'] == 'compass' else 0
                self.assertEqual(int(row['heading_observations']), expected)
            target.write_bytes(b'keep')
            with redirect_stderr(StringIO()), self.assertRaises(SystemExit) as error:
                main(['--csv', str(target)])
            self.assertEqual(error.exception.code, 2)
            self.assertEqual(target.read_bytes(), b'keep')

    def test_invalid_cases(self):
        for args in (('missing', 10, 20), ('calibration', 20, 10),
                     ('calibration', -1, 10), ('calibration', 40, 50)):
            with self.assertRaises(ValueError):
                run_case(*args)
