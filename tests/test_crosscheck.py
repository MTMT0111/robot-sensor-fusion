"""The peer can withhold a primary update but can never supply an EKF state."""

from dataclasses import replace
from math import radians
import unittest

from robot_sensor_fusion import Sample
from robot_sensor_fusion.crosscheck import crosscheck
from robot_sensor_fusion.guard import screen
from robot_sensor_fusion.recovery import Heading, recover


def synthetic(angles, bias=0):
    samples = [Sample(i*20_000_000, .15*i, .15*i, 0., 0., 0.) for i in range(9+len(angles))]
    poses = recover(samples, [], ()).poses
    startup = [Heading(p.t_ns, radians(bias), .03) for p in poses[1:9]]
    primary = [Heading(p.t_ns, radians(angle), .03)
               for p, angle in zip(poses[9:], angles, strict=True)]
    return samples, screen(poses, startup, primary, confirm=4), primary


class CrossCheckTests(unittest.TestCase):
    def test_five_bad_readings_persist_through_confirmation(self):
        _, check, primary = synthetic([75]*5 + [0]*6)
        peer = [replace(p, yaw_rad=0.) for p in primary]
        combined = crosscheck(check, primary, peer)
        self.assertEqual(combined.vetoed_ns, tuple(p.t_ns for p in primary[3:5]))
        self.assertEqual(combined.kept, tuple(primary[8:]))
        # A veto must not reset the original gate's lookback.
        self.assertEqual(check.kept, tuple(primary[3:5]+primary[8:]))
        shared = crosscheck(check, primary, primary)
        self.assertEqual(shared.kept, check.kept)
        self.assertFalse(shared.vetoed_ns)

    def test_circular_tolerance_and_calibration(self):
        _, check, readings = synthetic([179]*5, bias=16)
        # A raw angle near -180 agrees even if the calibrated angle does not.
        other = [replace(h, yaw_rad=radians(-179)) for h in readings]
        keep = crosscheck(check, readings, other).kept
        self.assertEqual(keep, check.kept)
        self.assertAlmostEqual(keep[0].yaw_rad, radians(163))
        _, check, readings = synthetic([0]*5)
        other = [replace(h, yaw_rad=radians(12)) for h in readings]
        other[-1] = replace(other[-1], yaw_rad=radians(12.01))
        self.assertEqual(crosscheck(check, readings, other).vetoed_ns, (readings[-1].t_ns,))

    def test_no_postdating_or_silent_sample_substitution(self):
        _, check, primary = synthetic([0]*8)
        wrong = [replace(h, t_ns=h.t_ns+1) for h in primary]
        for peer in (wrong, primary[:-1], primary[::-1], [object()]*len(primary)):
            with self.assertRaises(ValueError):
                crosscheck(check, primary, peer)
        with self.assertRaisesRegex(ValueError, 'different primary'):
            crosscheck(check, [replace(h, yaw_rad=.1) for h in primary], primary)
        for limit in (0, -1., float('nan'), float('inf'), True, radians(200)):
            with self.assertRaises(ValueError):
                crosscheck(check, primary, primary, limit_rad=limit)

    def test_future_peer_and_reference_do_not_revise_estimate(self):
        samples, check, primary = synthetic([1]*10)
        peer = [replace(p, yaw_rad=.02) for p in primary]
        initial = crosscheck(check, primary, peer)
        self.assertEqual(initial.kept, check.kept)
        estimate = recover(samples, [], initial.kept, max_age_s=0.)
        peer[-1] = replace(peer[-1], yaw_rad=1.)
        altered = crosscheck(check, primary, peer)
        changed = [samples[0]] + [replace(p, yaw_rad=-2., y_m=9.) for p in samples[1:]]
        replay = recover(changed, [], altered.kept, max_age_s=0.)
        self.assertEqual(estimate.poses[:-1], replay.poses[:-1])
        self.assertNotEqual(estimate.poses[-1], replay.poses[-1])
        self.assertGreater(replay.metrics['position_rmse_m'], 8.)
