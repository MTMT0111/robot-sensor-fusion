"""Independent absolute heading events for the wheel/gyro EKF."""

from dataclasses import replace
from math import pi
import unittest

from robot_sensor_fusion import Imu, Sample, evaluate
from robot_sensor_fusion.recovery import Heading, recover


START = 1_000_000_000
MS = 1_000_000
DT = 20 * MS


def drive(n, yaw=0., drift=0.):
    """Straight reference, with optional wheel turn error in radians per step."""
    return [Sample(START + i*DT, i*(.004-.08*drift)/.033, i*(.004+.08*drift)/.033,
                   .004*i, 0., yaw) for i in range(n+1)]


def gyro(n):
    return [Imu(START + 5*MS*i, 0.) for i in range(1, 4*n+1)]


class RecoveryTests(unittest.TestCase):
    def test_absent_headings_preserve_ekf_exactly(self):
        samples, imu = drive(8, drift=.01), gyro(8)[8:]
        baseline = evaluate(samples, imu).ekf
        for headings in ([], [Heading(START, 1., .03), Heading(START+8*DT+1, 1., .03)]):
            r = recover(samples, imu, headings)
            self.assertEqual(r.poses, baseline.poses)
            self.assertEqual(r.covariances, baseline.covariances)
            self.assertEqual(r.metrics, baseline.metrics)
            self.assertEqual(r.diagnostics['ignored'], len(headings))

    def test_heading_corrects_position_and_contracts_covariance(self):
        # At zero yaw, d(y)/d(turn) = distance / 2. Equal variance gives K_yaw=.5.
        std, d = .004, .004
        r = recover(drive(1), [], [Heading(START+DT, .2, std)])
        self.assertAlmostEqual(r.poses[1].yaw_rad, .1)
        self.assertAlmostEqual(r.poses[1].y_m, .1*d/2)
        self.assertAlmostEqual(r.poses[1].x_m, d)
        p = r.covariances[1]
        self.assertEqual(p, tuple(zip(*p)))
        self.assertAlmostEqual(p[2][2], std**2/2, delta=1e-17)
        self.assertAlmostEqual(p[1][2], d*std**2/4, delta=1e-19)
        self.assertAlmostEqual(p[1][1], d*d*std**2/8, delta=1e-21)
        self.assertAlmostEqual(p[0][0], (.02*.02)**2, delta=1e-19)

    def test_wrap_residual_before_gate_and_wrap_state_after_update(self):
        for sign in (-1, 1):
            obs = Heading(START+DT, sign*(-pi+.03), .004)
            r = recover(drive(1, yaw=sign*(pi-.01)), [], [obs], gate_rad=.05)
            self.assertEqual(r.diagnostics['accepted'], 1)
            self.assertAlmostEqual(r.poses[-1].yaw_rad, sign*(-pi+.01))

    def test_stale_and_gated_events_are_consumed_once(self):
        events = [Heading(START-1, .1, .004), Heading(START, .1, .004),
                  Heading(START+15*MS-1, .1, .004), Heading(START+15*MS, .2, .004),
                  Heading(START+DT+1, .1, .004), Heading(START+2*DT, 2.4, .004),
                  Heading(START+4*DT+1, .1, .004)]
        r = recover(drive(4), [], events, max_age_s=.005)
        self.assertEqual(r.diagnostics, dict(accepted=1, rejected=3, stale=2, gated=1, ignored=3))
        expected = recover(drive(4), [], [Heading(START+DT, .2, .004)], max_age_s=0.)
        self.assertEqual(r.poses, expected.poses)
        self.assertEqual(r.covariances, expected.covariances)

    def test_two_independent_readings_share_an_endpoint(self):
        events = [Heading(START+DT-1, .3, .004), Heading(START+DT, .3, .004)]
        r = recover(drive(2), [], events)
        self.assertEqual(r.diagnostics['accepted'], 2)
        self.assertAlmostEqual(r.poses[1].yaw_rad, .2)
        self.assertAlmostEqual(r.poses[2].yaw_rad, .2)
        self.assertAlmostEqual(r.covariances[1][2][2], .004**2/3, delta=1e-17)

    def test_large_drift_can_be_corrected_after_gyro_resumes(self):
        samples, imu = drive(110, drift=.01), gyro(110)[400:]
        obs = [Heading(START+101*DT, 0., .003)]
        baseline = evaluate(samples, imu).ekf
        self.assertGreater(baseline.metrics['final_yaw_error_rad'], .99)
        strict = recover(samples, imu, obs, gate_rad=.25)
        self.assertEqual(strict.diagnostics['gated'], 1)
        self.assertEqual(strict.poses, baseline.poses)
        recovered = recover(samples, imu, obs)
        self.assertEqual(recovered.poses[:101], baseline.poses[:101])
        self.assertLess(recovered.metrics['final_yaw_error_rad'], .01)
        self.assertLess(recovered.covariances[-1][2][2], baseline.covariances[-1][2][2])

    def test_future_headings_and_reference_cannot_change_past_estimates(self):
        samples, imu = drive(6, drift=.01), gyro(6)
        events = [Heading(START+DT, .2, .01), Heading(START+3*DT+1, -.5, .01)]
        previous = recover(samples[:4], imu[:12], events[:1])
        changed = [samples[0]] + [replace(s, x_m=1., y_m=10., yaw_rad=-2.) for s in samples[1:]]
        r = recover(changed, imu, events)
        self.assertEqual(r.poses[:4], previous.poses)
        self.assertEqual(r.covariances[:4], previous.covariances)
        self.assertGreater(r.metrics['position_rmse_m'], 8.)

    def test_invalid_events_and_thresholds(self):
        for args in ((-1, 0., .1), (True, .1, .1), (1, float('nan'), .1),
                     (2, 0., 0.), (2, 0., -.1), (3, 0., float('inf')), (3, 0., 1e-200)):
            with self.assertRaises(ValueError):
                Heading(*args)
        a, b = Heading(START+1, .1, .1), Heading(START+2, .2, .1)
        for rows in ([a, a], [b, a], [None]):
            with self.assertRaises(ValueError):
                recover(drive(2), [], rows)
        for kwargs in (dict(max_age_s=-.1), dict(max_age_s=float('nan')),
                       dict(gate_rad=0.), dict(gate_rad=pi+.01), dict(gate_rad=True)):
            with self.assertRaises(ValueError):
                recover(drive(2), [], [a], **kwargs)
        with self.assertRaises(ValueError):
            recover(drive(2)[::-1], [], [])
        with self.assertRaises(ValueError):
            recover(drive(2), gyro(2)[::-1], [])
