"""Causal checks for a compass that can be calibrated before gyro loss."""

from collections import deque
from dataclasses import dataclass, replace
from math import pi, radians, remainder, tau

from .core import Config, Pose, _check_times, _finite
from .recovery import Heading, recover


@dataclass(frozen=True)
class Screen:
    """All post-gap readings after bias removal, plus the temporal gate decision."""

    bias_rad: float
    calibrated: tuple[Heading, ...]
    kept: tuple[Heading, ...]
    withheld_ns: tuple[int, ...]


def _medoid(angles):
    """Observed direction minimizing summed circular distance. Ties favor the newest."""
    costs = [(sum(abs(remainder(b - a, tau)) for b in angles), a) for a in angles]
    # Even samples often have tied middle observations. Ignore rounding at
    # the last few digits so wrapping and platform libm do not flip the tie.
    threshold = min(c for c, _ in costs) + 1e-12
    return next(a for c, a in reversed(costs) if c <= threshold)


def screen(inertial, calibration, headings, *, window=7, gate_rad=radians(12), confirm=1):
    """Screen exact-stamp events using the unaided wheel/gyro EKF yaw.

    Supply at least three earlier startup events, then an ordered sequence of
    live readings. Only the signed differences at event timestamps are used.
    With confirm=1 the first observation establishes a fresh offset after the
    outage. Rejected offsets enter history too. With confirm>1, require a run
    of mutually consistent offsets to acquire or replace an anchor. The EKF
    receives only the current confirmed reading. No earlier state is revised.
    """
    if type(window) is not int or not 1 <= window <= 101:
        raise ValueError('window must be an integer in 1..101')
    if type(confirm) is not int or not 1 <= confirm <= window:
        raise ValueError('confirm must be an integer in 1..window')
    if not _finite(gate_rad) or not 0 < gate_rad <= pi:
        raise ValueError('gate_rad must be in (0, pi]')
    calibration, headings = tuple(calibration), tuple(headings)
    if not 3 <= len(calibration) <= 101:
        raise ValueError('expected 3 to 101 startup readings')
    events = calibration + headings
    if not all(isinstance(e, Heading) for e in events):
        raise ValueError('expected Heading observations')
    _check_times(events, 'heading')
    inertial = iter(inertial)
    previous = -1

    def offset(event):
        nonlocal previous
        for pose in inertial:
            if not isinstance(pose, Pose) or pose.t_ns <= previous:
                raise ValueError('expected strictly increasing unaided poses')
            previous = pose.t_ns
            if pose.t_ns == event.t_ns:
                return remainder(event.yaw_rad - pose.yaw_rad, tau)
            if pose.t_ns > event.t_ns:
                break
        raise ValueError('each heading requires an exact wheel timestamp')

    bias = _medoid([offset(e) for e in calibration])
    history = deque(maxlen=window)
    pending = deque()
    calibrated, kept, withheld = [], [], []
    for event in headings:
        delta = offset(event)
        adjusted = replace(event, yaw_rad=remainder(event.yaw_rad - bias, tau))
        calibrated.append(adjusted)
        consistent = bool(history) and abs(remainder(delta - _medoid(history), tau)) <= gate_rad
        if confirm == 1:
            use = not history or consistent
            history.append(delta)
        elif consistent:
            pending.clear()
            history.append(delta)
            use = True
        else:
            # Keep the longest suffix whose offsets are mutually consistent.
            while any(abs(remainder(delta - old, tau)) > gate_rad for old in pending):
                pending.popleft()
            pending.append(delta)
            use = len(pending) == confirm
            if use:
                history.clear()
                history.extend(pending)
                pending.clear()
        if use:
            kept.append(adjusted)
        else:
            withheld.append(event.t_ns)
    return Screen(bias, tuple(calibrated), tuple(kept), tuple(withheld))


def robust_recover(samples, imu, calibration, headings, config: Config = Config(), **options):
    """Return (EKF recovery, screen) using only the initial pose and sensor streams.

    The two passes are equivalent to concurrent filters. The screen consumes
    the unaided yaw only up to each heading's timestamp. Both estimates are
    scored separately from their state updates.
    """
    inertial = recover(samples, imu, (), config)
    decisions = screen(inertial.poses, calibration, headings, **options)
    return recover(samples, imu, decisions.kept, config, max_age_s=0.), decisions
