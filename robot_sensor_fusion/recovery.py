"""Causal wheel/gyro EKF with optional independent absolute heading updates."""

from dataclasses import dataclass
from math import isfinite, pi, remainder, tau

from .core import (Config, Estimate, NS, Pose, ZERO, _check_times, _finite,
                   _initial_pose, _intervals, _step, _transport, _validate_row, score)


@dataclass(frozen=True)
class Heading:
    """Absolute yaw in the starting pose's world frame, with 1-sigma uncertainty."""

    t_ns: int
    yaw_rad: float
    std_rad: float

    def __post_init__(self):
        _validate_row(self)
        variance = self.std_rad * self.std_rad
        if self.std_rad <= 0 or not isfinite(variance) or variance <= 0:
            raise ValueError('heading std_rad must give a finite positive variance')


@dataclass
class Recovery(Estimate):
    diagnostics: dict[str, int]


def _correct(pose, p, residual, variance):
    """A scalar yaw measurement H = [0, 0, 1] also corrects correlated x and y."""
    s = p[2][2] + variance
    if not isfinite(s) or s <= 0:
        raise ValueError('invalid heading innovation variance')
    gain = tuple(row[2] / s for row in p)
    updated = Pose(pose.t_ns, pose.x_m + gain[0] * residual, pose.y_m + gain[1] * residual,
                   remainder(pose.yaw_rad + gain[2] * residual, tau))
    # Joseph form preserves the full covariance, including position/yaw terms.
    a = ((1., 0., -gain[0]), (0., 1., -gain[1]), (0., 0., 1. - gain[2]))
    return updated, _transport(p, a, (variance, gain))


def recover(samples, imu, headings, config: Config = Config(), *,
            max_age_s=.020, gate_rad=2.0) -> Recovery:
    """Correct each heading once at the first wheel endpoint at or after its stamp.

    Heading stamps must strictly increase. Stamps outside (first, last] are
    ignored. An observation within max_age_s is treated as the endpoint heading,
    without delay compensation. Use zero for exact timestamps only. Independent
    observations sharing an endpoint are processed in stamp order.

    Reject shortest-angle residuals above gate_rad. This fixed absolute gate
    allows large corrections after gyro loss even if predicted variance is small.
    Accepted outliers within the gate can still bias position and orientation.
    Diagnostics partition all observations into accepted, rejected (stale plus
    gated), and ignored. Invalid data raises ValueError. The reference trajectory
    is only used for initialization and for scoring the completed estimates.
    """
    if not _finite(max_age_s) or max_age_s < 0:
        raise ValueError('max_age_s must be finite and nonnegative')
    if not _finite(gate_rad) or not 0 < gate_rad <= pi:
        raise ValueError('gate_rad must be in (0, pi]')
    pose = _initial_pose(samples, imu)
    headings = tuple(headings)
    if not all(isinstance(row, Heading) for row in headings):
        raise ValueError('expected Heading observations')
    _check_times(headings, 'heading')
    poses, covariances = [pose], [ZERO]
    accepted = stale = gated = index = 0
    while index < len(headings) and headings[index].t_ns <= pose.t_ns:
        index += 1
    ignored = index
    p = ZERO
    for t_ns, distance, turn, var_d, var_t, gyro, _ in _intervals(samples, imu, config):
        pose, p = _step(pose, p, t_ns, distance, turn, var_d, var_t, gyro)
        while index < len(headings) and headings[index].t_ns <= t_ns:
            event = headings[index]
            index += 1
            if (t_ns - event.t_ns) / NS > max_age_s:
                stale += 1
                continue
            residual = remainder(event.yaw_rad - pose.yaw_rad, tau)
            if abs(residual) > gate_rad:
                gated += 1
                continue
            pose, p = _correct(pose, p, residual, event.std_rad * event.std_rad)
            accepted += 1
        poses.append(pose)
        covariances.append(p)
    ignored += len(headings) - index
    diagnostics = dict(accepted=accepted, rejected=stale+gated, ignored=ignored,
                       stale=stale, gated=gated)
    return Recovery(poses, covariances, score(samples, poses), diagnostics)
