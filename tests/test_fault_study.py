"""Check route coverage, matching noise draws, scoring windows and published cases."""

from contextlib import redirect_stderr
import csv
from io import StringIO
from itertools import product
from math import pi, radians, remainder, tau
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from xml.etree import ElementTree

from robot_sensor_fusion import Pose, Sample
from robot_sensor_fusion.core import NS
from robot_sensor_fusion.guard import robust_recover
from tools import fault_study as study
from tools.fault_plot import render
from tools.heading_study import METRICS, ROUTES, WINDOWS, _compass, _load


DOCS = Path(__file__).resolve().parents[1] / 'docs'


def read(name):
    with (DOCS / name).open(encoding='utf-8', newline='') as stream:
        return list(csv.DictReader(stream))


def key(row):
    return row['route'], int(row['drop_start_s']), row['profile'], row['method']


class FaultStudyTests(unittest.TestCase):
    def test_paired_noise_and_fault_timing(self):
        samples, _ = _load('evaluation')
        values = _compass(samples, 'evaluation', 0)
        for _, end in WINDOWS:
            original = _compass(samples, 'evaluation', end)
            startup, clean = study.inject(values, study.PROFILES['clean'], end)
            self.assertEqual(clean, original)
            self.assertEqual(startup, values[:8])
            warm, live = study.inject(values, study.PROFILES['combined'], end)
            for i, (a, b) in enumerate(zip(live, original, strict=True), 1):
                self.assertEqual(a.t_ns, b.t_ns)
                self.assertAlmostEqual(remainder(a.yaw_rad - b.yaw_rad, tau),
                                       radians(90 if i in (5, 6, 7) else 15))
            for a, b in zip(warm, startup, strict=True):
                self.assertAlmostEqual(remainder(a.yaw_rad - b.yaw_rad, tau), radians(15))
            after, shifted = study.inject(values, study.PROFILES['late_bias'], end)
            self.assertEqual(after, startup)
            self.assertEqual(shifted, study.inject(values, study.PROFILES['bias_plus'], end)[1])

    def test_first_hold_can_precede_a_relapse_or_remain_unconfirmed(self):
        samples = [Sample(i*NS, 0, 0, 0., 0., pi-.01) for i in range(9)]
        poses = [Pose(s.t_ns, .50, 0., -pi+.01) for s in samples]
        # Exactly on the tolerance boundary, including a wrapped heading.
        self.assertEqual(study.recovery_times(samples, poses, NS), (1., 1.))
        poses[5] = Pose(5*NS, 0., 0., 0.)
        self.assertEqual(study.recovery_times(samples, poses, NS), (1., 5.))
        self.assertEqual(study.recovery_times(samples[:-1], poses[:-1], NS), (1., None))
        poses[3] = Pose(3*NS, .501, 0., -pi)
        self.assertEqual(study.recovery_times(samples[:-1], poses[:-1], NS), (None, None))
        with self.assertRaises(ValueError):
            study.recovery_times(samples, poses[1:], NS)

    def test_all_methods_and_original_compass_regressions(self):
        rows = read('faults.csv')
        self.assertCountEqual([key(r) for r in rows],
                              product(ROUTES, (10, 20, 30), study.PROFILES, study.METHODS))
        indexed = {key(r): r for r in rows}
        for r in rows:
            self.assertEqual(int(r['drop_end_s']) - int(r['drop_start_s']), 10)
            self.assertEqual(int(r['removed_gyro_rows']), 2000)
            self.assertEqual(int(r['offered']), sum(int(r[k]) for k in ('accepted', 'withheld', 'gated')))
            self.assertLessEqual(int(r['burst_withheld']), int(r['burst_count']))
            if r['recovery_s']:
                self.assertLessEqual(float(r['first_hold_s']), float(r['recovery_s']))
        losses = []
        for reference in read('heading.csv'):
            case = reference['route'], int(reference['drop_start_s']), 'clean'
            row = indexed[case + (reference['method'],)]
            self.assertEqual([row[k] for k in METRICS], [reference[k] for k in METRICS])
            if row['method'] == 'compass':
                baseline = indexed[case + ('imu_resume',)]
                if float(row['final_position_error_m']) > float(baseline['final_position_error_m']):
                    losses.append(case[:2])
        self.assertCountEqual(losses, [('validation', 10), ('zigzag-repeat', 10)])

    def test_replay_one_window_and_compare_every_field(self):
        with patch.object(study, 'ROUTES', ('calibration',)), patch.object(study, 'WINDOWS', ((30, 40),)):
            actual = list(study.records())
        expected = [r for r in read('faults.csv') if key(r)[:2] == ('calibration', 30)]
        self.assertEqual(len(actual), 40)
        for row, published in zip(actual, expected, strict=True):
            for field, value in row.items():
                if isinstance(value, float):
                    self.assertAlmostEqual(float(published[field]), value, delta=5.1e-9)
                else:
                    self.assertEqual(published[field], '' if value is None else str(value))
        samples, imu = _load('calibration')
        t0 = samples[0].t_ns
        retained = [e for e in imu if not 30*NS < e.t_ns-t0 <= 40*NS]
        inputs = study.inject(_compass(samples, 'calibration', 0), study.PROFILES['early_burst'], 40)
        estimate, decisions = robust_recover(samples, retained, *inputs, confirm=4)
        row = next(r for r in actual if key(r)[2:] == ('early_burst', 'confirmed'))
        self.assertEqual(row['position_rmse_m'], estimate.metrics['position_rmse_m'])
        self.assertEqual(row['withheld'], len(decisions.withheld_ns))

    def test_failure_cases_and_chart_match_data(self):
        rows = read('faults.csv')
        for profile, method, caught, settled in (
                ('burst', 'guarded', 36, 11), ('early_burst', 'guarded', 0, 0),
                ('early_burst', 'confirmed', 36, 11), ('long_burst', 'confirmed', 36, 0),
                ('late_bias', 'confirmed', 0, 0)):
            cases = [r for r in rows if key(r)[2:] == (profile, method)]
            self.assertEqual(sum(int(r['burst_withheld']) for r in cases), caught)
            self.assertEqual(sum(bool(r['recovery_s']) for r in cases), settled)
        svg = render(rows)
        self.assertEqual(svg, (DOCS / 'faults.svg').read_text(encoding='utf-8'))
        labels = ' '.join(ElementTree.fromstring(svg).itertext())
        for value in ('0.960', '0.433', '0 / 12', '11 / 12', '1–5 s'):
            self.assertIn(value, labels)

    def test_output_collision_checks_precede_replay(self):
        with TemporaryDirectory() as tmp, patch.object(study, 'records') as replay:
            path = Path(tmp) / 'results'
            for args in (['--csv', str(path), '--svg', str(path)], ['--csv', str(path)]):
                with redirect_stderr(StringIO()), self.assertRaises(SystemExit) as exc:
                    study.main(args)
                self.assertEqual(exc.exception.code, 2)
                replay.assert_not_called()
                if not path.exists():
                    path.write_bytes(b'original')
            self.assertEqual(path.read_bytes(), b'original')
