"""Causal planar odometry from cumulative wheel angles and body-frame gyro z.

Both wheels increase in forward motion. The reference point is the axle midpoint.
Assume a shared clock, a level robot, constant twist per wheel interval and
independent zero-mean rate errors. Gyro bias, tilt and correlated slip are not
modelled. The covariance is a model prediction, not an accuracy guarantee.
"""

import csv
from dataclasses import dataclass
from itertools import pairwise
from math import cos, fsum, hypot, isfinite, pi, remainder, sin, sqrt, tau
from pathlib import Path
import re


NS = 1_000_000_000
NUMBER = re.compile(r'[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?')
Matrix = tuple[tuple[float, ...], ...]
ZERO = ((0., 0., 0.),) * 3


def _finite(value):
    return type(value) in (int, float) and isfinite(value)


@dataclass(frozen=True)
class Config:
    """Nominal Burger geometry and assumed standard deviations, not a fit.

    Wheel speed and turn rate errors apply to one interval average. Gyro
    standard deviation applies to one reading. All three are independent.
    """

    radius_m: float = .033
    track_m: float = .160
    wheel_speed_std_m_s: float = .02
    wheel_turn_std_rad_s: float = .20
    gyro_std_rad_s: float = .05
    max_imu_gap_s: float = .008
    max_wheel_gap_s: float = .10

    def __post_init__(self):
        for field, value in vars(self).items():
            if not _finite(value) or value <= 0:
                raise ValueError(f'{field} must be positive and finite')


def _validate_row(row):
    if type(row.t_ns) is not int or not 0 <= row.t_ns < 2**63:
        raise ValueError('expected nonnegative int64 t_ns')
    for name, value in vars(row).items():
        if not _finite(value):
            raise ValueError(f'expected finite {name}')


@dataclass(frozen=True)
class Sample:
    t_ns: int
    left_rad: float
    right_rad: float
    x_m: float
    y_m: float
    yaw_rad: float

    __post_init__ = _validate_row


@dataclass(frozen=True)
class Imu:
    t_ns: int
    wz_rad_s: float

    __post_init__ = _validate_row


@dataclass(frozen=True)
class Pose:
    t_ns: int
    x_m: float
    y_m: float
    yaw_rad: float

    __post_init__ = _validate_row


@dataclass
class Estimate:
    poses: list[Pose]
    covariances: list[Matrix]  # One symmetric 3x3 matrix in (x, y, yaw) per pose.
    metrics: dict[str, float]


@dataclass
class Result:
    wheel: Estimate
    gyro: Estimate
    ekf: Estimate
    coverage: dict[str, int | float]
    used_imu: list[bool]  # Index i denotes (samples[i].t_ns, samples[i+1].t_ns].


def _check_times(rows, stream):
    for line, (a, b) in enumerate(pairwise(rows), 3):
        if b.t_ns <= a.t_ns:
            raise ValueError(f'{stream} line {line}: timestamps must strictly increase')


def _read(path, row_type):
    header = list(row_type.__annotations__)
    data = []
    with Path(path).open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.reader(stream, strict=True)
        if next(reader, None) != header:
            raise ValueError('expected CSV header ' + ','.join(header))
        for row in reader:
            try:
                if len(row) != len(header) or not re.fullmatch('[0-9]+', row[0]):
                    raise ValueError(f'expected {len(header)} fields starting with integer t_ns')
                for field, raw in zip(header[1:], row[1:]):
                    if not NUMBER.fullmatch(raw):
                        raise ValueError(f'expected decimal {field}')
                data.append(row_type(int(row[0]), *map(float, row[1:])))
            except ValueError as exc:
                raise ValueError(f'line {reader.line_num}: {exc}') from exc
    _check_times(data, row_type.__name__)
    return data


def read_samples(path) -> list[Sample]:
    """Load aligned wheels and reference. Motion limits are checked by evaluate."""
    data = _read(path, Sample)
    if len(data) < 2:
        raise ValueError('expected at least two wheel samples')
    return data


def read_imu(path) -> list[Imu]:
    """Load raw gyro z. A header alone represents a complete dropout."""
    return _read(path, Imu)


def _gyro(a, b, readings, config):
    """Integrate readings strictly inside (a,b] by nearest sample in this window.

    Each sample owns the time up to the midpoint with its neighbour. Hold the
    edge samples to a and b. Never interpolate across an interval boundary.
    Subtract integer timestamps before converting durations to seconds.
    """
    if len(readings) < 2:
        return None
    stamps = [a, *(r.t_ns for r in readings), b]
    if any((y - x) / NS > config.max_imu_gap_s for x, y in pairwise(stamps)):
        return None
    # Twice each cell boundary in nanoseconds preserves half-nanosecond edges.
    edges = [2*a, *(x.t_ns + y.t_ns for x, y in pairwise(readings)), 2*b]
    widths = [(y - x) / (2*NS) for x, y in pairwise(edges)]
    angle = fsum(r.wz_rad_s * dt for r, dt in zip(readings, widths))
    variance = config.gyro_std_rad_s**2 * fsum(dt*dt for dt in widths)
    if not isfinite(angle) or not 0 < variance < float('inf'):
        raise ValueError('gyro integral or variance outside floating-point range')
    return angle, variance


def _motion(yaw, distance, turn):
    """Return the exact constant-twist displacement and its two control columns."""
    h = .5 * turn
    sinc = sin(h) / h if h else 1.
    # Derivative of sinc(turn/2) with respect to turn, smooth at zero.
    derivative = h * (-1/6 + h*h/60) if abs(h) < 1e-4 else .5 * (cos(h) - sinc) / h
    c, s = cos(yaw + h), sin(yaw + h)
    dx, dy = distance * sinc * c, distance * sinc * s
    g_distance = (sinc*c, sinc*s, 0., 0.)
    g_turn = (distance * derivative * c - .5*dy,
              distance * derivative * s + .5*dx, 1., 1.)
    return dx, dy, g_distance, g_turn


def _transport(p, f, *noises):
    """F P Fᵀ plus independent variance * g gᵀ terms. Mirror one triangle."""
    columns = tuple(zip(*p))
    fp = [[sum(x*y for x, y in zip(row, col)) for col in columns] for row in f]
    result = [[0.] * len(f) for _ in f]
    for i, row in enumerate(fp):
        for j in range(i + 1):
            value = sum(x*y for x, y in zip(row, f[j]))
            value += sum(v*g[i]*g[j] for v, g in noises)
            if not isfinite(value):
                raise ValueError('covariance exceeds floating-point range')
            result[i][j] = result[j][i] = value
    return tuple(map(tuple, result))


def _step(pose, covariance, t_ns, distance, turn, var_d, var_t, measurement=None):
    """Predict (x, y, yaw, interval turn), optionally correct, then drop turn.

    The auxiliary turn is new each interval. Its uncertainty is shared with
    pose via g_turn. A gyro measures this turn, never absolute heading.
    """
    dx, dy, gd, gt = _motion(pose.yaw_rad, distance, turn)
    f = ((1., 0., -dy), (0., 1., dx), (0., 0., 1.), (0., 0., 0.))
    p = _transport(covariance, f, (var_d, gd), (var_t, gt))
    x, y, yaw = pose.x_m + dx, pose.y_m + dy, pose.yaw_rad + turn
    if measurement is not None:
        angle, r = measurement
        # H = [0, 0, 0, 1]. The innovation is a difference of unwrapped turns.
        gain = tuple(row[3] / (p[3][3] + r) for row in p)
        innovation = angle - turn
        x += gain[0] * innovation
        y += gain[1] * innovation
        yaw += gain[2] * innovation
        # Joseph form: (I-KH) P (I-KH)ᵀ + K R Kᵀ.
        a = ((1., 0., 0., -gain[0]), (0., 1., 0., -gain[1]),
             (0., 0., 1., -gain[2]), (0., 0., 0., 1. - gain[3]))
        p = _transport(p, a, (r, gain))
    return Pose(t_ns, x, y, remainder(yaw, tau)), tuple(row[:3] for row in p[:3])


def score(samples, poses) -> dict[str, float]:
    """Compare timestamp-matched poses, weighting each reference sample equally."""
    if not samples or len(samples) != len(poses):
        raise ValueError('expected a pose for every reference sample')
    distances, angles = [], []
    for sample, pose in zip(samples, poses):
        if sample.t_ns != pose.t_ns:
            raise ValueError('reference and estimate timestamps differ')
        distances.append(hypot(pose.x_m - sample.x_m, pose.y_m - sample.y_m))
        angles.append(abs(remainder(pose.yaw_rad - sample.yaw_rad, tau)))

    def rmse(values):
        return sqrt(fsum(v*v for v in values) / len(values))

    metrics = dict(position_rmse_m=rmse(distances), yaw_rmse_rad=rmse(angles),
                   final_position_error_m=distances[-1], final_yaw_error_rad=angles[-1],
                   max_position_error_m=max(distances))
    if not all(map(isfinite, metrics.values())):
        raise ValueError('error exceeds floating-point range')
    return metrics


def _initial_pose(samples, imu):
    if len(samples) < 2:
        raise ValueError('expected at least two wheel samples')
    _check_times(samples, 'wheel')
    _check_times(imu, 'gyro')
    start = samples[0]
    return Pose(start.t_ns, start.x_m, start.y_m, start.yaw_rad)


def _intervals(samples, imu, config):
    """Yield controls, optional gyro integrals, and raw counts for each (a,b]."""
    index = 0
    while index < len(imu) and imu[index].t_ns <= samples[0].t_ns:
        index += 1
    for a, b in pairwise(samples):
        dt = (b.t_ns - a.t_ns) / NS
        if dt > config.max_wheel_gap_s:
            raise ValueError(f'wheel sample gap {dt:g} s exceeds {config.max_wheel_gap_s:g} s')
        left, right = b.left_rad - a.left_rad, b.right_rad - a.right_rad
        if max(abs(left), abs(right)) >= pi:
            raise ValueError('wheel increments must be below pi, check unwrapping')
        distance = (left + right) * config.radius_m / 2
        turn = (right - left) * config.radius_m / config.track_m
        var_d = (config.wheel_speed_std_m_s * dt)**2
        var_t = (config.wheel_turn_std_rad_s * dt)**2
        if not all(isfinite(x) for x in (distance, turn, var_d, var_t)) or min(var_d, var_t) <= 0:
            raise ValueError('wheel motion or variance outside floating-point range')
        first = index
        while index < len(imu) and imu[index].t_ns <= b.t_ns:
            index += 1
        observation = _gyro(a.t_ns, b.t_ns, imu[first:index], config)
        yield b.t_ns, distance, turn, var_d, var_t, observation, index - first


def evaluate(samples, imu, config: Config = Config()) -> Result:
    """Run wheel-only, wheel-distance/gyro-turn and EKF from the same first pose.

    IMU can be prefiltered or empty. Both gyro methods use wheel turns when
    coverage is insufficient. Only scoring reads reference poses after t0.
    """
    initial = _initial_pose(samples, imu)
    wheel, gyro, ekf = (Estimate([initial], [ZERO], {}) for _ in range(3))
    used = []
    used_samples = 0
    for t_ns, distance, turn, var_d, var_t, observation, n in _intervals(samples, imu, config):
        used.append(observation is not None)
        if observation is not None:
            used_samples += n
        for track in (wheel, gyro, ekf):
            angle, var = observation if track is gyro and observation else (turn, var_t)
            pose, p = _step(track.poses[-1], track.covariances[-1], t_ns,
                            distance, angle, var_d, var, observation if track is ekf else None)
            track.poses.append(pose)
            track.covariances.append(p)

    for track in (wheel, gyro, ekf):
        track.metrics = score(samples, track.poses)
    count = sum(used)
    coverage = dict(intervals=len(used), used_intervals=count, fallback_intervals=len(used)-count,
                    fraction=count / len(used), used_samples=used_samples)
    return Result(wheel, gyro, ekf, coverage, used)
