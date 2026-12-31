"""Paired compass faults after a gyro outage on four archived Gazebo drives."""

import argparse
from bisect import bisect_right
import csv
from dataclasses import dataclass, replace
import json
from math import degrees, hypot, radians, remainder, tau
from pathlib import Path
from statistics import median

from robot_sensor_fusion.core import NS, score
from robot_sensor_fusion.guard import screen
from robot_sensor_fusion.recovery import recover
from .heading_study import ROUTES, SEEDS, STD_DEG, WINDOWS, _compass, _load


@dataclass(frozen=True)
class Fault:
    bias_deg: int = 0       # Also present during startup.
    shift_deg: int = 0      # Appears only after the outage.
    burst_start: int = 0   # One-based post-gap reading index, zero disables.
    burst_count: int = 0
    burst_deg: int = 0


PROFILES = {
    'clean': Fault(),
    'bias_plus': Fault(bias_deg=15),
    'bias_minus': Fault(bias_deg=-15),
    'burst': Fault(burst_start=5, burst_count=3, burst_deg=75),
    'combined': Fault(bias_deg=15, burst_start=5, burst_count=3, burst_deg=75),
    'late_bias': Fault(shift_deg=15),
    'early_burst': Fault(burst_start=1, burst_count=3, burst_deg=75),
    'long_burst': Fault(burst_start=1, burst_count=5, burst_deg=75),
}
METHODS = ('imu_resume', 'compass', 'calibrated', 'guarded', 'confirmed')
STARTUP = 8
POSITION_M = .50
YAW_RAD = radians(10)
HOLD_NS = 2 * NS


def inject(clean, fault, end_s):
    """Return startup and post-gap observations, reusing each original noise draw."""
    def offset(event, angle):
        return replace(event, yaw_rad=remainder(event.yaw_rad + radians(angle), tau))

    startup = [offset(e, fault.bias_deg) for e in clean[:STARTUP]]
    readings = []
    for i, event in enumerate(clean[end_s:], 1):
        burst = fault.burst_start <= i < fault.burst_start + fault.burst_count
        angle = fault.bias_deg + fault.shift_deg + (fault.burst_deg if burst else 0)
        readings.append(offset(event, angle))
    return startup, readings


def recovery_times(samples, poses, end_ns):
    """Return first two-second entry and entry sustained through drive end.

    Scores at wheel timestamps only. None means no such observed interval before
    this drive ended. This diagnostic never feeds back into the estimator.
    """
    start = first = last = None
    for s, p in zip(samples, poses, strict=True):
        if s.t_ns != p.t_ns:
            raise ValueError('mismatched estimate time')
        if s.t_ns <= end_ns:
            continue
        last = s.t_ns
        if (hypot(s.x_m - p.x_m, s.y_m - p.y_m) > POSITION_M
                or abs(remainder(s.yaw_rad - p.yaw_rad, tau)) > YAW_RAD):
            start = None
            continue
        if start is None:
            start = s.t_ns
        if first is None and s.t_ns - start >= HOLD_NS:
            first = (start - end_ns) / NS
    settled = (start - end_ns) / NS if start is not None and last - start >= HOLD_NS else None
    return first, settled


def _metrics(samples, estimate, first, end_ns):
    post = score(samples[first:], estimate.poses[first:])
    transient, settled = recovery_times(samples, estimate.poses, end_ns)
    return dict(position_rmse_m=estimate.metrics['position_rmse_m'],
                final_position_error_m=estimate.metrics['final_position_error_m'],
                final_yaw_error_rad=estimate.metrics['final_yaw_error_rad'],
                post_position_rmse_m=post['position_rmse_m'], post_yaw_rmse_rad=post['yaw_rmse_rad'],
                first_hold_s=transient, recovery_s=settled)


def records():
    for route in ROUTES:
        samples, imu = _load(route)
        clean = _compass(samples, route, 0)
        times = [s.t_ns for s in samples]
        for lo, hi in WINDOWS:
            start_ns, end_ns = times[0] + lo*NS, times[0] + hi*NS
            retained = [e for e in imu if not start_ns < e.t_ns <= end_ns]
            first = bisect_right(times, end_ns)
            baseline = recover(samples, retained, ())
            memo = {(): (baseline.diagnostics, _metrics(samples, baseline, first, end_ns))}

            def replay(events):
                if events not in memo:
                    estimate = recover(samples, retained, events, max_age_s=0.)
                    memo[events] = estimate.diagnostics, _metrics(samples, estimate, first, end_ns)
                return memo[events]

            for profile, fault in PROFILES.items():
                calibration, events = inject(clean, fault, hi)
                checks = screen(baseline.poses, calibration, events)
                confirmed = screen(baseline.poses, calibration, events, confirm=4)
                # Fault labels are used only here for scoring the gate decisions.
                burst_stamps = {e.t_ns for i, e in enumerate(events, 1)
                                if fault.burst_start <= i < fault.burst_start + fault.burst_count}
                streams = ((), tuple(events), checks.calibrated, checks.kept, confirmed.kept)
                for method, stream in zip(METHODS, streams, strict=True):
                    aided = method != 'imu_resume'
                    fitted = method in ('calibrated', 'guarded', 'confirmed')
                    held = {'guarded': checks.withheld_ns, 'confirmed': confirmed.withheld_ns}.get(method, ())
                    diagnostics, metrics = replay(stream)
                    caught = len(burst_stamps.intersection(held))
                    yield dict(route=route, drop_start_s=lo, drop_end_s=hi, profile=profile,
                               method=method, **vars(fault), seed=SEEDS[route], noise_deg=STD_DEG,
                               post_samples=len(samples) - first, removed_gyro_rows=len(imu)-len(retained),
                               startup_used=STARTUP if fitted else 0,
                               bias_est_deg=degrees(checks.bias_rad) if fitted else None,
                               offered=len(events) if aided else 0, withheld=len(held),
                               burst_withheld=caught,
                               accepted=diagnostics['accepted'], gated=diagnostics['gated'],
                               **metrics)


def summary(rows):
    groups = {}
    for name in PROFILES:
        data = [row for row in rows if row['profile'] == name]
        methods = {m: [r for r in data if r['method'] == m] for m in METHODS}
        groups[name] = {
            m: dict(median_post_xy_m=round(median(r['post_position_rmse_m'] for r in cases), 4),
                    median_post_yaw_deg=round(degrees(median(r['post_yaw_rmse_rad'] for r in cases)), 3),
                    recovered=sum(r['recovery_s'] is not None for r in cases),
                    withheld=sum(r['withheld'] for r in cases))
            for m, cases in methods.items()
        }
        for m in ('guarded', 'confirmed'):
            groups[name][m]['lower_xy_than_compass'] = sum(
                g['post_position_rmse_m'] < p['post_position_rmse_m']
                for p, g in zip(methods['compass'], methods[m], strict=True))
    return groups


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--csv', type=Path, help='create a new per-replay CSV file')
    parser.add_argument('--svg', type=Path, help='create a new comparison figure')
    args = parser.parse_args(argv)
    try:
        outputs = [p for p in (args.csv, args.svg) if p]
        if len({p.resolve() for p in outputs}) != len(outputs):
            raise ValueError('use distinct output paths')
        for path in outputs:
            if path.exists() or path.is_symlink():
                raise FileExistsError(f'refusing to overwrite {path}')
            if not path.parent.is_dir():
                raise ValueError(f'no output directory for {path}')
        rows = list(records())
        report = summary(rows)
        if args.svg:
            from .fault_plot import render
            figure = render(rows)
        if args.csv:
            with args.csv.open('x', encoding='utf-8', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
                writer.writeheader()
                for row in rows:
                    writer.writerow({k: f'{v:.8f}' if isinstance(v, float) else v
                                     for k, v in row.items()})
        if args.svg:
            with args.svg.open('x', encoding='utf-8', newline='\n') as stream:
                stream.write(figure)
    except (OSError, ValueError, ArithmeticError, csv.Error) as exc:
        parser.error(str(exc))
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
