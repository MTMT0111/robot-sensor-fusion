"""Replay the held-out switchback plan under clean and paired compass faults."""

import argparse
from bisect import bisect_right
import csv
from hashlib import sha256
import json
from math import cos, log, radians, remainder, sqrt, tau
from pathlib import Path
from random import Random
from statistics import median

from robot_sensor_fusion.core import NS, read_imu, read_samples
from robot_sensor_fusion.crosscheck import crosscheck
from robot_sensor_fusion.guard import screen
from robot_sensor_fusion.recovery import Heading, recover
from .fault_study import PROFILES, _metrics, inject
from .heading_study import STD_DEG, WINDOWS


ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT/'examples/switchback'
SEEDS = (701, 702, 703)
CONDITIONS = ('clean', 'early_burst', 'long_burst')
METHODS = ('imu_resume', 'compass', 'confirmed', 'independent', 'shared')


def synthetic(samples, seed):
    """Same 1 Hz Box–Muller draws and exact clocks as heading_study._compass."""
    clock = {p.t_ns: p.yaw_rad for p in samples}
    start = samples[0].t_ns
    rng = Random(seed)
    stream = []
    sigma = radians(STD_DEG)
    for stamp in range(start+NS, samples[-1].t_ns+1, NS):
        if stamp not in clock:
            raise ValueError(f'missing exact sample at {stamp}')
        z = sqrt(-2*log(1.-rng.random())) * cos(tau*rng.random())
        stream.append(Heading(stamp, remainder(clock[stamp]+sigma*z, tau), sigma))
    return stream


def load(seed, folder=DATA):
    if seed not in SEEDS:
        raise ValueError('unknown switchback seed')
    meta = json.loads((folder/'source.json').read_text(encoding='utf8'))
    for name in ('aligned.csv', 'imu.csv', 'summary.json', 'source.json'):
        key = f'{seed}/{name}'
        if sha256((folder/key).read_bytes()).hexdigest() != meta['sha256'].get(key):
            raise ValueError(f'checksum mismatch for {key}')
    drive = folder/str(seed)
    samples = read_samples(drive/'aligned.csv')
    imu = read_imu(drive/'imu.csv')
    info = json.loads((drive/'summary.json').read_text(encoding='utf8'))
    provenance = json.loads((drive/'source.json').read_text(encoding='utf8'))
    if (provenance != dict(seed=seed, source=meta['capture_commit'])
            or info['route'] != 'switchback' or len(info['reached']) != 9 or len(info['targets']) != 9
            or info['pairs'] != len(samples) or info['gyro']['raw_samples'] != len(imu)
            or samples[-1].t_ns - samples[0].t_ns < 55*NS):
        raise ValueError(f'incomplete switchback recording {seed}')
    return samples, imu


def window_inputs(samples, imu, lo, hi):
    left, end = samples[0].t_ns + lo*NS, samples[0].t_ns + hi*NS
    retained = [g for g in imu if not left < g.t_ns <= end]
    return retained, end, recover(samples, retained, ())


def screened(poses, primary, peer, profile, hi):
    fault = PROFILES[profile]
    startup, raw = inject(primary, fault, hi)
    _, common = inject(peer, fault, hi)
    confirmed = screen(poses, startup, raw, confirm=4)
    independent = crosscheck(confirmed, raw, peer[hi:])
    shared = crosscheck(confirmed, raw, common)
    return raw, common, confirmed, independent, shared


def records():
    for seed in SEEDS:
        samples, imu = load(seed)
        primary = synthetic(samples, 10000+seed)
        peer = synthetic(samples, 20000+seed)
        stamps = [p.t_ns for p in samples]
        for lo, hi in WINDOWS:
            retained, end, base = window_inputs(samples, imu, lo, hi)
            first = bisect_right(stamps, end)
            memo = {(): (base.diagnostics, _metrics(samples, base, first, end))}

            def evaluate(events):
                if events not in memo:
                    estimate = recover(samples, retained, events, max_age_s=0.)
                    memo[events] = estimate.diagnostics, _metrics(samples, estimate, first, end)
                return memo[events]

            for profile in CONDITIONS:
                fault = PROFILES[profile]
                raw, _, confirmed, independent, shared = screened(
                    base.poses, primary, peer, profile, hi)
                streams = ((), tuple(raw), confirmed.kept, independent.kept, shared.kept)
                for method, stream in zip(METHODS, streams, strict=True):
                    diag, scores = evaluate(stream)
                    aided = method != 'imu_resume'
                    vetoes = {'independent': independent.vetoed_ns,
                              'shared': shared.vetoed_ns}.get(method, ())
                    # The injected labels appear here only for counting rejections.
                    withheld = ({h.t_ns for h in raw} - {h.t_ns for h in stream}) if aided else set()
                    yield dict(seed=seed, drop_start_s=lo, drop_end_s=hi, profile=profile,
                               method=method, primary_seed=10000+seed, secondary_seed=20000+seed,
                               post_samples=len(samples)-first, removed_gyro_rows=len(imu)-len(retained),
                               offered=len(raw) if aided else 0, withheld=len(withheld),
                               vetoed=len(vetoes),
                               burst_withheld=sum(h.t_ns in withheld for h in raw[:fault.burst_count]),
                               accepted=diag['accepted'], gated=diag['gated'], **scores)


def summary(rows):
    """Match the 9 cases by capture and window before computing changes."""
    out = {}
    for profile in CONDITIONS:
        subset = [r for r in rows if r['profile'] == profile]
        by_key = {(r['seed'], r['drop_start_s'], r['method']): r for r in subset}
        keys = [(s, start) for s in SEEDS for start, _ in WINDOWS]
        if len(by_key) != len(subset) or len(subset) != len(METHODS)*len(keys):
            raise ValueError(f'duplicate or missing replay for {profile}')
        methods = {}
        for method in METHODS:
            group = [by_key[s, start, method] for s, start in keys]
            changes = [r['post_position_rmse_m'] - by_key[s, start, 'confirmed']['post_position_rmse_m']
                       for (s, start), r in zip(keys, group, strict=True)]
            methods[method] = dict(
                median_post_xy_m=round(median(r['post_position_rmse_m'] for r in group), 6),
                median_final_xy_m=round(median(r['final_position_error_m'] for r in group), 6),
                median_paired_delta_m=round(median(changes), 6),
                lower_than_confirmed=sum(d < 0 for d in changes),
                higher_than_confirmed=sum(d > 0 for d in changes),
                recovered=sum(r['recovery_s'] is not None for r in group),
                vetoed=sum(r['vetoed'] for r in group))
        out[profile] = methods
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--csv', type=Path, help='new per-replay CSV')
    parser.add_argument('--svg', type=Path, help='new result figure')
    args = parser.parse_args(argv)
    try:
        outputs = [p for p in (args.csv, args.svg) if p]
        if len({p.resolve() for p in outputs}) != len(outputs):
            raise ValueError('use distinct output paths')
        for path in outputs:
            if path.exists() or path.is_symlink() or not path.parent.is_dir():
                raise ValueError(f'choose a new file in an existing directory for {path}')
        rows = list(records())
        report = summary(rows)
        if args.svg:
            from .switchback_plot import render
            figure = render(rows, report)
        if args.csv:
            with args.csv.open('x', encoding='utf8', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
                writer.writeheader()
                for row in rows:
                    writer.writerow({k: f'{v:.8f}' if isinstance(v, float) else v
                                     for k, v in row.items()})
        if args.svg:
            with args.svg.open('x', encoding='utf8', newline='\n') as stream:
                stream.write(figure)
    except (OSError, ValueError, KeyError, ArithmeticError, csv.Error) as exc:
        parser.error(str(exc))
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
