"""Reference isolation, circular calibration and causal acquisition tests."""

from dataclasses import replace
from math import pi, radians, remainder, tau
import unittest

from robot_sensor_fusion import Pose, Sample
from robot_sensor_fusion.guard import robust_recover, screen
from robot_sensor_fusion.recovery import Heading, recover


DT = 20_000_000


def inputs(offsets, startup=(0, 0, 0)):
    values = list(startup) + list(offsets)
    poses = [Pose(i*DT, 0., 0., remainder(3.1 + .22*i, tau)) for i in range(len(values) + 1)]
    events = [Heading(p.t_ns, remainder(p.yaw_rad + radians(delta), tau), .03)
              for p, delta in zip(poses[1:], values)]
    return poses, events[:len(startup)], events[len(startup):]


class GuardTests(unittest.TestCase):
    def test_bias_uses_wrapped_offsets_and_tolerates_one_bad_startup_value(self):
        p, calibration, readings = inputs([15] * 5, (15, 14, 15, 16, -170))
        result = screen(p, calibration, readings)
        self.assertAlmostEqual(result.bias_rad, radians(15))
        self.assertEqual(result.kept, result.calibrated)
        for event, pose in zip(result.kept, p[-5:]):
            self.assertAlmostEqual(remainder(event.yaw_rad - pose.yaw_rad, tau), 0.)
        p, c, h = inputs([179, -179, 178, -178], (179, -179, 179))
        self.assertEqual(len(screen(p, c, h, confirm=4).kept), 1)

    def test_middle_burst_rejected_while_turning(self):
        p, c, h = inputs([0] * 4 + [75] * 3 + [0] * 4)
        result = screen(p, c, h)
        self.assertEqual(result.withheld_ns, tuple(x.t_ns for x in h[4:7]))
        confirmed = screen(p, c, h, confirm=4)
        self.assertEqual(confirmed.kept, (h[3], *h[7:]))
        self.assertEqual(confirmed.withheld_ns, tuple(x.t_ns for x in h[:3] + h[4:7]))

    def test_early_burst_and_longer_failure_are_both_observable(self):
        p, c, h = inputs([75] * 3 + [0] * 5)
        naive = screen(p, c, h)
        self.assertEqual(naive.kept[:3], tuple(h[:3]))
        self.assertIn(h[3].t_ns, naive.withheld_ns)
        self.assertEqual(screen(p, c, h, confirm=4).kept, tuple(h[6:]))
        p, c, h = inputs([75] * 5 + [0] * 6)
        result = screen(p, c, h, confirm=4)
        self.assertEqual(result.kept, (*h[3:5], *h[8:]))
        self.assertEqual(len(result.kept) + len(result.withheld_ns), len(h))

    def test_confirmation_requires_pairwise_agreement_and_a_consecutive_run(self):
        p, c, h = inputs([0, 8, 15, 18, 19, 0, 0, 19, 0, 0, 0, 0])
        result = screen(p, c, h, confirm=4)
        self.assertEqual(result.kept, (h[4], h[7], h[11]))

    def test_future_headings_and_scoring_reference_do_not_affect_states(self):
        samples = [Sample(i*DT, .1*i, .1*i, 0, 0, 0) for i in range(16)]
        events = [Heading(i*DT, 0 if i <= 3 else .2, .004) for i in range(1, 16)]
        c, h = events[:3], events[3:]
        baseline = recover(samples, [], [])
        guarded, decisions = robust_recover(samples, [], c, h, confirm=4)
        self.assertEqual(decisions.kept[0].t_ns, 7*DT)
        self.assertEqual(guarded.poses[:7], baseline.poses[:7])
        self.assertEqual(guarded.covariances[:7], baseline.covariances[:7])
        self.assertNotEqual(guarded.poses[7], baseline.poses[7])
        altered = samples[:1] + [replace(s, x_m=11., y_m=-42., yaw_rad=-pi) for s in samples[1:]]
        changed, other = robust_recover(altered, [], c, h, confirm=4)
        self.assertEqual(changed.poses, guarded.poses)
        self.assertEqual(other, decisions)
        self.assertGreater(changed.metrics['position_rmse_m'], 20)
        prefix, checks = robust_recover(samples[:10], [], c, h[:6], confirm=4)
        self.assertEqual(prefix.poses, guarded.poses[:10])
        self.assertEqual(checks.kept, tuple(e for e in decisions.kept if e.t_ns <= 9*DT))

    def test_reject_bad_clock_and_policy_parameters(self):
        p, c, h = inputs([0] * 3)
        for kwargs in (dict(window=0), dict(window=True), dict(confirm=0), dict(confirm=8),
                       dict(confirm=1.5), dict(gate_rad=0), dict(gate_rad=float('inf'))):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                screen(p, c, h, **kwargs)
        for poses, start, live in ((p, c[:2], h), (p, c, c), (p, c, h[::-1]),
                                   (p[:-1], c, h), (p, c, [None]), (p[:2] + p, c, h),
                                   (p, c, [replace(h[0], t_ns=h[0].t_ns + 1)])):
            with self.assertRaises(ValueError):
                screen(poses, start, live)
