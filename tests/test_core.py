"""Independent motion, uncertainty and timing checks with synthetic sensor data."""

from dataclasses import replace
from math import cos, pi, remainder, sin, tau
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from robot_sensor_fusion import (Config, Imu, Pose, Sample, evaluate, read_imu,
                                 read_samples, score)
from robot_sensor_fusion.core import _motion


MS = 1_000_000
START = 1_800_000_000_000_000_017  # Too large for exact nanoseconds as a float.
DT = .02


def drive(n, v=.2, w=0., yaw=0.):
    """Exact circle or straight path sampled at 50 Hz, with nonzero wheel zeroes."""
    data = []
    for i in range(n + 1):
        t = i * DT
        theta = yaw + w*t
        if w:
            x = v / w * (sin(theta) - sin(yaw))
            y = v / w * (cos(yaw) - cos(theta))
        else:
            x, y = v*t*cos(yaw), v*t*sin(yaw)
        data.append(Sample(START + 20*i*MS, -7 + (v - .08*w)*t/.033,
                           12 + (v + .08*w)*t/.033, x, y, remainder(theta, tau)))
    return data


def readings(n, w):
    return [Imu(START + i*5*MS + 5*MS//2, w) for i in range(4*n)]


class MotionTests(unittest.TestCase):
    def test_exact_twist_and_heading_wrap(self):
        for v, w in ((.15, .7), (-.1, -.85), (0., 1.), (.2, 0.)):
            samples = drive(80, v, w, 3.0)
            r = evaluate(samples, readings(80, w))
            for track in (r.wheel, r.gyro, r.ekf):
                self.assertLess(track.metrics['max_position_error_m'], 1e-12)
                self.assertLess(track.metrics['yaw_rmse_rad'], 1e-12)
                self.assertEqual([p.t_ns for p in track.poses], [p.t_ns for p in samples])

    def test_linearization_against_finite_differences(self):
        for turn in (-1.1, -.00001, 0., .00001, .91):
            yaw, d, h = .92, -.35, 1e-6
            _, _, gd, gt = _motion(yaw, d, turn)
            for column, dd, dt in ((gd, h, 0), (gt, 0, h)):
                a = _motion(yaw, d - dd, turn - dt)
                b = _motion(yaw, d + dd, turn + dt)
                for i in (0, 1):
                    self.assertAlmostEqual(column[i], (b[i] - a[i]) / (2*h), places=8)

    def test_gyro_corrects_position_and_turn_via_cross_covariance(self):
        # Straight wheel prediction. At zero heading the lateral derivative is d/2.
        r = evaluate(drive(2), readings(2, 1.))
        q, noise, d = (.20*DT)**2, (.05*DT)**2/4, .2*DT
        k = q / (q + noise)
        self.assertAlmostEqual(r.ekf.poses[1].yaw_rad, k*DT)
        self.assertAlmostEqual(r.ekf.poses[1].y_m, .5*d*k*DT)
        self.assertAlmostEqual(r.gyro.poses[1].yaw_rad, DT)
        self.assertAlmostEqual(r.wheel.poses[1].yaw_rad, 0.)
        self.assertAlmostEqual(r.ekf.poses[2].yaw_rad, 2*k*DT)

    def test_exact_covariance_of_straight_motion(self):
        r = evaluate(drive(2), readings(2, 0.))
        q, noise, d = (.20*DT)**2, (.05*DT)**2/4, .2*DT
        for track, v in ((r.wheel, q), (r.gyro, noise), (r.ekf, q*noise/(q+noise))):
            self.assertEqual(track.covariances[0], ((0., 0., 0.),)*3)
            # First turn affects the second position via a lever arm of 1.5 d.
            p = track.covariances[2]
            self.assertAlmostEqual(p[0][0], 2*(.02*DT)**2, delta=1e-19)
            self.assertAlmostEqual(p[1][1], 2.5*d*d*v, delta=1e-21)
            self.assertAlmostEqual(p[1][2], 2*d*v, delta=1e-19)
            self.assertAlmostEqual(p[2][2], 2*v, delta=1e-18)

    def test_covariance_is_symmetric_positive_semidefinite(self):
        r = evaluate(drive(140, .16, .55), readings(140, .46)[12:-16])
        for track in (r.wheel, r.gyro, r.ekf):
            self.assertEqual(len(track.covariances), len(track.poses))
            for p in track.covariances:
                self.assertEqual(p, tuple(zip(*p)))
                (a, b, c), (_, d, e), (_, _, f) = p
                self.assertGreaterEqual(min(a, d, f), 0.)
                self.assertGreaterEqual(min(a*d-b*b, a*f-c*c, d*f-e*e), -1e-22)
                det = a*d*f + 2*b*c*e - a*e*e - d*c*c - f*b*b
                self.assertGreaterEqual(det, -1e-24)

    def test_gyro_noise_controls_trust(self):
        samples, imu = drive(20), readings(20, 1.)
        low = evaluate(samples, imu, Config(gyro_std_rad_s=.001))
        high = evaluate(samples, imu, Config(gyro_std_rad_s=10.))
        self.assertGreater(low.ekf.poses[-1].yaw_rad, .39)
        self.assertLess(high.ekf.poses[-1].yaw_rad, .001)
        self.assertEqual(low.wheel, high.wheel)
        self.assertEqual(low.gyro.poses, high.gyro.poses)


class TimingTests(unittest.TestCase):
    def test_unequal_widths_apply_to_integral_and_noise(self):
        imu = [Imu(START + i*MS, w) for i, w in ((2, 1.), (6, 2.), (13, 3.), (17, 4.))]
        r = evaluate(drive(1), imu)
        widths = [.004, .0055, .0055, .005]
        self.assertAlmostEqual(r.gyro.poses[1].yaw_rad,
                               sum(t*w for t, w in zip(widths, (1, 2, 3, 4))))
        self.assertAlmostEqual(r.gyro.covariances[1][2][2],
                               .05**2 * sum(t*t for t in widths), delta=1e-20)

    def test_exclude_start_and_include_end_once(self):
        imu = [Imu(START + i*MS, 0.) for i in range(5, 41, 5)]
        imu[3] = Imu(START + 20*MS, 1.)
        imu.insert(0, Imu(START, 1000.))
        imu.append(Imu(START + 40*MS + 1, 1000.))
        r = evaluate(drive(2), imu)
        self.assertEqual(r.coverage['used_samples'], 8)
        self.assertAlmostEqual(r.gyro.poses[1].yaw_rad, .0025)
        self.assertAlmostEqual(r.gyro.poses[2].yaw_rad, .0025)

    def test_future_observations_and_reference_cannot_change_prefix(self):
        samples, imu = drive(6, .18, .4), readings(6, .32)
        prefix = evaluate(samples[:4], imu[:12])
        changed = [samples[0]] + [replace(s, x_m=99., y_m=-7., yaw_rad=2.) for s in samples[1:]]
        changed[-1] = replace(changed[-1], left_rad=changed[-1].left_rad + .2)
        full = evaluate(changed, imu[:12] + [replace(g, wz_rad_s=-3.) for g in imu[12:]])
        for a, b in ((prefix.wheel, full.wheel), (prefix.gyro, full.gyro), (prefix.ekf, full.ekf)):
            self.assertEqual(a.poses, b.poses[:4])
            self.assertEqual(a.covariances, b.covariances[:4])
            self.assertGreater(b.metrics['position_rmse_m'], 50.)

    def test_sparse_edges_internal_gaps_and_recovery(self):
        windows = [[2, 6, 14, 18], [9, 13, 17], [3, 7, 11], [1, 11, 16], [4, 8, 12, 16]]
        imu = [Imu(START + (i*20 + t)*MS, .5) for i, times in enumerate(windows) for t in times]
        r = evaluate(drive(5), imu)
        self.assertEqual(r.used_imu, [True, False, False, False, True])
        self.assertEqual(r.coverage, dict(intervals=5, used_intervals=2, fallback_intervals=3,
                                          fraction=.4, used_samples=8))
        self.assertAlmostEqual(r.gyro.poses[-1].yaw_rad, .02)
        for track in (r.ekf, r.gyro):
            self.assertAlmostEqual(track.poses[1].yaw_rad, track.poses[4].yaw_rad)
            self.assertAlmostEqual(track.covariances[4][2][2] - track.covariances[1][2][2],
                                   3*(.20*DT)**2)

    def test_empty_or_single_reading_falls_back_exactly(self):
        for imu in ([], [Imu(START + 10*MS, 3.)]):
            r = evaluate(drive(4, .2, .8), imu, Config(max_imu_gap_s=.03))
            self.assertEqual(r.wheel, r.ekf)
            self.assertEqual(r.wheel, r.gyro)
            self.assertEqual(r.coverage['fraction'], 0.)


class InputTests(unittest.TestCase):
    def test_csv_schema_and_precision(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / 'aligned.csv'
            path.write_text(f't_ns,left_rad,right_rad,x_m,y_m,yaw_rad\n'
                            f'{START},1,2,3,4,5\n{START+20*MS},1,2,3,4,5\n', encoding='utf-8-sig')
            self.assertEqual(read_samples(path)[0], Sample(START, 1., 2., 3., 4., 5.))
            with self.assertRaises(ValueError):
                read_imu(path)
            path.write_text('t_ns,wz_rad_s\n', encoding='utf-8')
            self.assertEqual(read_imu(path), [])
            for row in ('-1,0', '1.5,0', '1,nan', '1,1e999', '1,0,3', '1,0\n1,0'):
                path.write_text(f't_ns,wz_rad_s\n{row}\n', encoding='utf-8')
                with self.assertRaises(ValueError):
                    read_imu(path)

    def test_reject_invalid_drive_or_sensor_data(self):
        for key in vars(Config()):
            for value in (0., -1., float('inf'), float('nan'), True):
                with self.assertRaises(ValueError):
                    Config(**{key: value})
        a, b = drive(1)
        for rows in ([a], [a, a], [b, a], [a, replace(b, t_ns=START + 100*MS + 1)],
                     [a, replace(b, right_rad=a.right_rad+pi)]):
            with self.assertRaises(ValueError):
                evaluate(rows, [])
        with self.assertRaises(ValueError):
            evaluate([a, b], [Imu(100, 1.), Imu(99, 2.)])
        for stamp, value in ((True, 1.), (2**63, 0.), (0, float('nan'))):
            with self.assertRaises(ValueError):
                Imu(stamp, value)

    def test_scoring_wrap_and_timestamp_mismatch(self):
        reference = [Sample(0, 0., 0., 0., 0., pi-.1)]
        metrics = score(reference, [Pose(0, 3., 4., .1-pi)])
        self.assertAlmostEqual(metrics['yaw_rmse_rad'], .2)
        self.assertAlmostEqual(metrics['final_position_error_m'], 5.)
        with self.assertRaises(ValueError):
            score(reference, [Pose(1, 0., 0., 0.)])


if __name__ == '__main__':
    unittest.main()
