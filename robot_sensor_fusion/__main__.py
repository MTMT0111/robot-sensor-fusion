"""Replay aligned wheel samples and raw z-axis gyro rates, with optional IMU loss."""

import argparse
import csv
from dataclasses import asdict, fields
import json
from pathlib import Path

from .core import Config, NS, evaluate, read_imu, read_samples


def run(folder, config, drop=None):
    samples = read_samples(folder / 'aligned.csv')
    gyro = read_imu(folder / 'imu.csv')
    start = samples[0].t_ns
    duration = (samples[-1].t_ns - start) / NS
    original = len(gyro)
    if drop is not None:
        lo, hi = drop
        if not (0 <= lo < hi <= duration):
            raise ValueError('outage must satisfy 0 <= start < end <= duration in seconds')
        left, right = round(lo*NS), round(hi*NS)
        if left >= right:
            raise ValueError('outage is shorter than the timestamp resolution')
        gyro = [row for row in gyro if not left < row.t_ns - start <= right]

    result = evaluate(samples, gyro, config)
    report = dict(schema_version=1, samples=len(samples), duration_s=duration,
                  gyro_rows=original, removed_gyro_rows=original - len(gyro),
                  drop_seconds=drop, config=asdict(config), coverage=result.coverage)
    for key in ('wheel', 'gyro', 'ekf'):
        estimate = getattr(result, key)
        report[key] = dict(metrics=estimate.metrics, endpoint=asdict(estimate.poses[-1]),
                           final_covariance_xy_yaw=estimate.covariances[-1])
    return samples, result, report


def main(argv=None):
    parser = argparse.ArgumentParser(prog='robot-sensor-fusion',
                                     description=__doc__, allow_abbrev=False)
    parser.add_argument('folder', type=Path, help='directory with aligned.csv and imu.csv')
    parser.add_argument('--drop', type=float, nargs=2, metavar=('START', 'END'),
                        help='remove IMU readings in (START, END] seconds from the first wheel stamp')
    parser.add_argument('--svg', type=Path, help='write a new SVG summary')
    defaults = Config()
    for f in fields(Config):
        parser.add_argument('--' + f.name.replace('_', '-'), type=float,
                            default=getattr(defaults, f.name),
                            help=f'{f.name} (default %(default)s)')
    args = parser.parse_args(argv)
    try:
        cfg = Config(**{f.name: getattr(args, f.name) for f in fields(Config)})
        samples, result, report = run(args.folder, cfg, args.drop)
        text = json.dumps(report, indent=2, allow_nan=False)
        if args.svg:
            if args.svg.suffix.lower() != '.svg':
                raise ValueError('expected a new .svg output path')
            from .plot import render
            svg = render(samples, result)
            with args.svg.open('x', encoding='utf-8', newline='\n') as fp:
                fp.write(svg)
    except (ValueError, OSError, csv.Error, ArithmeticError) as exc:
        parser.error(str(exc))
    print(text)


if __name__ == '__main__':
    main()
