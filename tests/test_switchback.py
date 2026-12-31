"""Check the pre-capture protocol, archive, original estimator and published results."""

from contextlib import redirect_stderr
import csv
from hashlib import sha256
from io import StringIO
from itertools import product
import json
from pathlib import Path
from shutil import copytree
from statistics import median
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree
from zipfile import ZipFile

from robot_sensor_fusion.core import NS, evaluate
from robot_sensor_fusion.guard import robust_recover
from tools import switchback as study
from tools import switchback_player as player
from tools.fault_study import PROFILES, inject, recovery_times
from tools.heading_study import _compass

DOCS = study.ROOT/'docs'


def read_scores():
    with (DOCS/'switchback.csv').open(encoding='utf8', newline='') as stream:
        return list(csv.DictReader(stream))


class SwitchbackTests(unittest.TestCase):
    def test_frozen_files_and_capture_clocks(self):
        info = json.loads((study.DATA/'source.json').read_text(encoding='utf8'))
        self.assertEqual(info['protocol_commit'], '227a1f92b931c00a2f32400faff0b17f96fb68d9')
        self.assertEqual(info['capture_commit'], '87c384ceffef9f4ff4a4a0ffa3c8d6d4d834187f')
        self.assertEqual(info['estimator_commit'], 'f9f2790552b9f05f1fd7b424fe54919078b3b91a')
        self.assertEqual(len(info['frozen_files']), 6)
        for name, digest in info['frozen_files'].items():
            self.assertEqual(sha256((study.ROOT/name).read_bytes()).hexdigest(), digest, name)
        self.assertEqual(info['sha256']['701/aligned.csv'], info['sha256']['703/aligned.csv'])
        self.assertNotEqual(info['sha256']['701/imu.csv'], info['sha256']['703/imu.csv'])
        for seed in study.SEEDS:
            samples, imu = study.load(seed)
            self.assertEqual({b.t_ns-a.t_ns for a, b in zip(samples, samples[1:])}, {20_000_000})
            gaps = [b.t_ns-a.t_ns for a, b in zip(imu, imu[1:]) if b.t_ns-a.t_ns > 8_000_000]
            self.assertEqual(gaps, [9_000_000]*2 if seed == 703 else [])
            self.assertEqual(evaluate(samples, imu).coverage['fallback_intervals'], int(seed == 703))

    def test_reject_modified_input(self):
        with TemporaryDirectory() as tmp:
            dest = Path(tmp)/'capture'
            copytree(study.DATA, dest)
            (dest/'701/imu.csv').write_bytes(b't_ns,wz_rad_s\n')
            with self.assertRaisesRegex(ValueError, 'checksum mismatch'):
                study.load(701, dest)

    def test_new_noise_generator_matches_original_draws(self):
        samples, _ = study.load(701)
        self.assertEqual(study.synthetic(samples, 1101), _compass(samples, 'calibration', 0))
        with self.assertRaisesRegex(ValueError, 'missing exact sample'):
            study.synthetic(samples[:50]+samples[51:], 10701)

    def test_unchanged_four_reading_rule(self):
        samples, imu = study.load(702)
        start = samples[0].t_ns
        end = start + 30*NS
        retained = [g for g in imu if not start+20*NS < g.t_ns <= end]
        startup, raw = inject(study.synthetic(samples, 10702), PROFILES['long_burst'], 30)
        estimate, check = robust_recover(samples, retained, startup, raw, confirm=4)
        self.assertEqual([h.t_ns-end for h in check.kept[:3]], [4*NS, 5*NS, 9*NS])
        row = next(r for r in read_scores() if r['seed'] == '702' and r['drop_end_s'] == '30'
                   and r['profile'] == 'long_burst' and r['method'] == 'confirmed')
        self.assertAlmostEqual(float(row['position_rmse_m']), estimate.metrics['position_rmse_m'])
        self.assertEqual(float(row['recovery_s']), recovery_times(samples, estimate.poses, end)[1])

    def test_all_paired_windows_and_controls(self):
        rows = read_scores()
        keys = [(int(r['seed']), int(r['drop_start_s']), r['profile'], r['method']) for r in rows]
        self.assertCountEqual(keys, product((701, 702, 703), (10, 20, 30),
                                            ('clean', 'early_burst', 'long_burst'), study.METHODS))
        by_key = dict(zip(keys, rows, strict=True))
        for row in rows:
            self.assertEqual(int(row['offered']), sum(int(row[k]) for k in
                                                      ('accepted', 'withheld', 'gated')))
            self.assertEqual(int(row['removed_gyro_rows']), 2000)
            self.assertEqual(int(row['drop_end_s']) - int(row['drop_start_s']), 10)
        changes = []
        for seed, lo, profile in product(study.SEEDS, (10, 20, 30), study.CONDITIONS):
            confirmed, independent, shared = (by_key[seed, lo, profile, name]
                                              for name in ('confirmed', 'independent', 'shared'))
            for key in ('post_position_rmse_m', 'final_position_error_m', 'recovery_s', 'vetoed'):
                self.assertEqual(shared[key], confirmed[key])
                if profile != 'long_burst':
                    self.assertEqual(independent[key], confirmed[key])
            if profile == 'long_burst':
                self.assertEqual(independent['vetoed'], '2')
                self.assertEqual(independent['burst_withheld'], '5')
                self.assertEqual(confirmed['burst_withheld'], '3')
                self.assertTrue(independent['recovery_s'])
                self.assertEqual(bool(confirmed['recovery_s']), lo == 20)
                changes.append(float(independent['post_position_rmse_m'])
                               - float(confirmed['post_position_rmse_m']))
        self.assertLess(max(changes), 0.)
        self.assertAlmostEqual(median(changes), -.382695, places=6)
        self.assertEqual(float(by_key[701, 10, 'long_burst', 'independent']['recovery_s']), 79.10)

    def test_offline_inspector_matches_replayed_events(self):
        with ZipFile(DOCS/'switchback-player.zip') as archive:
            self.assertEqual(archive.namelist(), ['switchback.html'])
            html = archive.read('switchback.html').decode('utf8')
        parsed = json.loads(html.split('const cases = ', 1)[1].split(';', 1)[0])
        self.assertEqual(len(parsed), 27)
        self.assertEqual(parsed, player.inspect_cases())
        for case, entry in parsed.items():
            for name in ('independent', 'shared'):
                self.assertEqual(len(entry[name]), 12)
                expected = [4, 5] if case.endswith('long_burst') and name == 'independent' else []
                self.assertEqual([i for i, e in enumerate(entry[name], 1) if e[3] == 'veto'], expected)
        self.assertNotIn('__CASES__', html)
        ElementTree.parse(DOCS/'switchback.svg')

    def test_output_collisions_fail_before_replay(self):
        with TemporaryDirectory() as tmp, redirect_stderr(StringIO()):
            path = Path(tmp)/'result'
            for args in (['--csv', str(path), '--svg', str(path)], ['--svg', str(DOCS/'switchback.svg')]):
                with self.assertRaises(SystemExit) as err:
                    study.main(args)
                self.assertEqual(err.exception.code, 2)
            with self.assertRaises(SystemExit):
                player.main([str(DOCS/'switchback-player.zip')])
            self.assertFalse(path.exists())


if __name__ == '__main__':
    unittest.main()
