"""Regression checks on four Gazebo drives, including a repeat and IMU outages."""

import csv
from itertools import pairwise
import json
from pathlib import Path
import unittest

from robot_sensor_fusion import Config, read_imu
from robot_sensor_fusion.__main__ import run


EXAMPLES = Path(__file__).resolve().parents[1] / 'examples'
# Aligned frames, raw joint rows, raw world rows, raw gyro rows.
COUNTS = {
    'zigzag-repeat': (4776, 4776, 4777, 19108),
    'calibration': (2531, 2531, 2531, 10125),
    'evaluation': (5002, 5048, 5002, 20193),
    'validation': (4792, 4792, 4793, 19173),
}

# XY RMSE, final XY error, final x and final y in metres. Wheel-only estimates
# do not depend on IMU availability. The other baselines have two snapshots.
WHEEL = {
    'zigzag-repeat': (.6881194667, 1.5195110328, -.9755300922, .9570809278),
    'calibration': (.1881179492, .2486647718, 2.0387270031, -.5896023538),
    'evaluation': (1.2875245151, 2.5005246563, -.9629342301, -2.7842217816),
    'validation': (.6950043630, 1.4760181079, -.9313967734, .9250020506),
}
FULL = {
    'zigzag-repeat': {
        'gyro': (.1214009092, .1301425928, -.6457812888, -.5265606871),
        'ekf': (.1134873521, .1391076647, -.6583445146, -.5085085650),
    },
    'calibration': {
        'gyro': (.0718536213, .0735010333, 1.7198820193, -.5559893876),
        'ekf': (.0693365567, .0675875674, 1.7258600613, -.5565184115),
    },
    'evaluation': {
        'gyro': (.0898039849, .0877227162, -2.0652121576, -.5450829259),
        'ekf': (.0804138116, .1053136550, -2.0579959810, -.5821396325),
    },
    'validation': {
        'gyro': (.1180925025, .1258640745, -.6404829651, -.5293851703),
        'ekf': (.1095700852, .1337538808, -.6525055843, -.5116866707),
    },
}
DROPPED = {
    'zigzag-repeat': {
        'gyro': (.1863789997, .1452342426, -.5793853963, -.6251947742),
        'ekf': (.1827224143, .1324674578, -.5916712997, -.6040900317),
    },
    'calibration': {
        'gyro': (1.0608734087, 2.4346553479, .0018625241, -2.1992735509),
        'ekf': (1.0486928591, 2.4034667621, .0430853133, -2.1977845646),
    },
    'evaluation': {
        'gyro': (1.4884147771, 1.1778602062, -3.0829061841, -.0692698730),
        'ekf': (1.4584287500, 1.1574114199, -3.0781734621, -.1147326257),
    },
    'validation': {
        'gyro': (.2236252593, .1519374345, -.5596102051, -.6392787052),
        'ekf': (.2207799560, .1356391406, -.5713488809, -.6181567237),
    },
}


class CaptureTests(unittest.TestCase):
    def test_raw_streams_match_alignment_and_summary(self):
        for route, counts in COUNTS.items():
            with self.subTest(route=route):
                folder = EXAMPLES / route
                summary = json.loads((folder / 'summary.json').read_text(encoding='utf-8'))
                self.assertEqual(summary['route'], 'validation' if route == 'zigzag-repeat' else route)
                self.assertEqual(len(summary['reached']), len(summary['targets']))
                self.assertEqual(summary['interpolated_world'], 0)
                streams = []
                for filename in ('aligned.csv', 'joints.csv', 'world.csv'):
                    with (folder / filename).open(encoding='utf-8', newline='') as stream:
                        streams.append(list(csv.reader(stream)))
                aligned, joints, world = streams
                gyro = read_imu(folder / 'imu.csv')
                self.assertEqual((len(aligned)-1, len(joints)-1, len(world)-1, len(gyro)), counts)
                self.assertEqual(len(aligned)-1, summary['pairs'])
                # All captures share timestamps exactly. Raw tails outside the
                # common interval differ by route and must not extend alignment.
                for row, j, w in zip(aligned, joints, world):
                    self.assertEqual(row[:3], j)
                    self.assertEqual([row[0], *row[3:]], w)
                start, end = int(aligned[1][0]), int(aligned[-1][0])
                self.assertEqual((end-start) / 1e9, summary['duration_s'])
                stamps = [g.t_ns for g in gyro if start < g.t_ns <= end]
                self.assertEqual(len(gyro), summary['gyro']['raw_samples'])
                self.assertEqual(len(stamps), summary['gyro']['in_wheel_span'])
                self.assertEqual(max(b-a for a, b in pairwise(stamps)), summary['gyro']['max_gap_ns'])
                self.assertEqual(summary['gyro']['gaps_over_8ms'], 0)

    def check_replay(self, drop, expected):
        for route, (frames, _, _, raw_gyro) in COUNTS.items():
            with self.subTest(route=route, drop=drop):
                samples, result, report = run(EXAMPLES / route, Config(), drop)
                self.assertEqual(report['samples'], frames)
                self.assertEqual(report['gyro_rows'], raw_gyro)
                self.assertEqual(report['removed_gyro_rows'], 2000 if drop else 0)
                self.assertTrue(all(b.t_ns - a.t_ns == 20_000_000 for a, b in pairwise(samples)))
                # A ten-second outage at 50 Hz affects exactly intervals 500..999.
                n = frames - 1
                used = n - (500 if drop else 0)
                self.assertEqual(result.used_imu, [not (drop and 500 <= i < 1000) for i in range(n)])
                self.assertEqual(report['coverage'], dict(
                    intervals=n, used_intervals=used, fallback_intervals=n-used,
                    fraction=used/n, used_samples=4*used))
                for method, target in {'wheel': WHEEL[route], **expected[route]}.items():
                    with self.subTest(method=method):
                        metrics, end = report[method]['metrics'], report[method]['endpoint']
                        self.assertEqual(end['t_ns'], samples[-1].t_ns)
                        actual = (metrics['position_rmse_m'], metrics['final_position_error_m'],
                                  end['x_m'], end['y_m'])
                        for value, reference in zip(actual, target):
                            self.assertAlmostEqual(value, reference, delta=1e-8)

    def test_full_replay(self):
        self.check_replay(None, FULL)

    def test_replay_with_gyro_loss_from_10_to_20_seconds(self):
        self.check_replay((10, 20), DROPPED)
