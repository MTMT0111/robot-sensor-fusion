"""Replay IMU outages with and without a hypothetical 1 Hz absolute heading.

Each route uses its own integer seed. Draw two Random.random() values per
whole second from t0+1 s, including skipped seconds. Box-Muller supplies one
standard normal draw per second. Every outage on a drive shares the same
noise at matching timestamps. Only post-outage observations see reference yaw.
"""

import argparse
from bisect import bisect_right
import csv
import json
from math import cos, log, radians, remainder, sqrt, tau
from pathlib import Path
from random import Random
from statistics import median

from robot_sensor_fusion.core import NS, read_imu, read_samples, score
from robot_sensor_fusion.recovery import Heading, recover


EXAMPLES = Path(__file__).resolve().parents[1] / 'examples'
SEEDS = {'calibration': 1101, 'evaluation': 1102, 'validation': 1103, 'zigzag-repeat': 1104}
ROUTES = tuple(SEEDS)
WINDOWS = ((10, 20), (20, 30), (30, 40))
STD_DEG = 2
METRICS = ('position_rmse_m', 'final_position_error_m', 'final_yaw_error_rad',
           'post_position_rmse_m', 'post_yaw_rmse_rad')


def _compass(samples, route, end_s):
    """Simulate independent 2° measurements at end+1, end+2, ... without interpolation."""
    by_stamp = {sample.t_ns: sample for sample in samples}
    start = samples[0].t_ns
    sigma = radians(STD_DEG)
    rng = Random(SEEDS[route])
    headings = []
    for second in range(1, (samples[-1].t_ns - start) // NS + 1):
        z = sqrt(-2 * log(1. - rng.random())) * cos(tau * rng.random())
        if second <= end_s:
            continue
        stamp = start + second*NS
        if stamp not in by_stamp:
            raise ValueError(f'{route}: missing exact reference at {second} seconds')
        yaw = remainder(by_stamp[stamp].yaw_rad + sigma*z, tau)
        headings.append(Heading(stamp, yaw, sigma))
    return headings


def _load(route):
    if route not in SEEDS:
        raise ValueError(f'unknown drive {route!r}')
    folder = EXAMPLES / route
    return read_samples(folder / 'aligned.csv'), read_imu(folder / 'imu.csv')


def _compare(samples, imu, route, start_s, end_s):
    t0 = samples[0].t_ns
    if (type(start_s) is not int or type(end_s) is not int or not 0 <= start_s < end_s
            or t0 + (end_s+1)*NS > samples[-1].t_ns):
        raise ValueError('expected a whole-second outage with room for a post-outage reading')
    left, right = t0 + start_s*NS, t0 + end_s*NS
    retained = [g for g in imu if not left < g.t_ns <= right]
    events = _compass(samples, route, end_s)
    dropped = recover(samples, retained, [])
    recovered = recover(samples, retained, events)
    return dropped, recovered, [h.t_ns for h in events], len(imu)-len(retained)


def run_case(route, start_s, end_s):
    """Return samples, IMU-resume estimate, compass estimate and raw heading stamps (ns)."""
    samples, imu = _load(route)
    dropped, recovered, stamps, _ = _compare(samples, imu, route, start_s, end_s)
    return samples, dropped, recovered, stamps


def study():
    """One row per method per outage. Post-outage scores include all times > end."""
    rows = []
    for route in ROUTES:
        samples, imu = _load(route)
        times = [s.t_ns for s in samples]
        for lo, hi in WINDOWS:
            dropped, recovered, stamps, removed = _compare(samples, imu, route, lo, hi)
            first = bisect_right(times, times[0] + hi*NS)
            for method, estimate in (('imu_resume', dropped), ('compass', recovered)):
                compass = method == 'compass'
                post = score(samples[first:], estimate.poses[first:])
                rows.append(dict(
                    route=route, drop_start_s=lo, drop_end_s=hi, method=method,
                    samples=len(samples), post_samples=len(samples)-first, removed_gyro_rows=removed,
                    seed=SEEDS[route] if compass else '', heading_std_deg=STD_DEG if compass else '',
                    heading_observations=len(stamps) if compass else 0, **estimate.diagnostics,
                    position_rmse_m=estimate.metrics['position_rmse_m'],
                    final_position_error_m=estimate.metrics['final_position_error_m'],
                    final_yaw_error_rad=estimate.metrics['final_yaw_error_rad'],
                    post_position_rmse_m=post['position_rmse_m'], post_yaw_rmse_rad=post['yaw_rmse_rad']))
    return rows


def _summary(rows):
    baseline, compass = rows[::2], rows[1::2]
    metrics = {}
    for key in METRICS:
        metrics[key] = dict(
            median_imu_resume=median(r[key] for r in baseline),
            median_compass=median(r[key] for r in compass),
            lower_with_compass=sum(b[key] < a[key] for a, b in zip(baseline, compass)))
    totals = {key: sum(r[key] for r in compass)
              for key in ('heading_observations', 'accepted', 'rejected', 'ignored', 'stale', 'gated')}
    return dict(cases=len(compass), windows_s=WINDOWS, synthetic_heading_std_deg=STD_DEG,
                seeds=SEEDS, events=totals, metrics=metrics)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--csv', type=Path, help='write paired metrics to a new CSV file')
    args = parser.parse_args(argv)
    try:
        if args.csv and (args.csv.exists() or args.csv.is_symlink()):
            raise FileExistsError(f'refusing to overwrite {args.csv}')
        rows = study()
        summary = json.dumps(_summary(rows), indent=2, allow_nan=False)
        if args.csv:
            with args.csv.open('x', encoding='utf-8', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
                writer.writeheader()
                for row in rows:
                    writer.writerow({**row, **{field: f'{row[field]:.8f}' for field in METRICS}})
    except (OSError, ValueError, csv.Error, ArithmeticError) as exc:
        parser.error(str(exc))
    print(summary)


if __name__ == '__main__':
    main()
