"""Build the offline event inspector from the archived CSV and replayed gates."""

import argparse
import csv
import json
from math import degrees, remainder, tau
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

from .switchback import (
    CONDITIONS, METHODS, ROOT, SEEDS, WINDOWS, load, screened, synthetic, window_inputs,
)


def inspect_cases():
    with (ROOT/'docs/switchback.csv').open(encoding='utf8', newline='') as stream:
        scores = list(csv.DictReader(stream))
    cases = {}
    for seed in SEEDS:
        samples, imu = load(seed)
        primary, peer = [synthetic(samples, base + seed) for base in (10000, 20000)]
        for lo, hi in WINDOWS:
            _, _, base = window_inputs(samples, imu, lo, hi)
            for profile in CONDITIONS:
                rows = [r for r in scores if (r['seed'], r['drop_start_s'], r['profile'])
                        == (str(seed), str(lo), profile)]
                if tuple(r['method'] for r in rows) != METHODS:
                    raise ValueError('missing or duplicate score')
                metrics = [[round(float(r['post_position_rmse_m']), 3),
                            float(r['recovery_s']) if r['recovery_s'] else None]
                           for r in rows]
                raw, common, confirmed, independent, shared = screened(
                    base.poses, primary, peer, profile, hi)
                entry = {'metrics': metrics}
                for name, second, check in (('independent', peer[hi:], independent),
                                            ('shared', common, shared)):
                    score = rows[METHODS.index(name)]
                    if (len(check.vetoed_ns) != int(score['vetoed'])
                            or len(raw) - len(check.kept) != int(score['withheld'])):
                        raise ValueError('event counts disagree with score')
                    events = []
                    for a, b in zip(raw[:12], second[:12], strict=True):
                        delta = abs(remainder(a.yaw_rad - b.yaw_rad, tau))
                        status = ('held' if a.t_ns in confirmed.withheld_ns else
                                  'veto' if a.t_ns in check.vetoed_ns else 'sent')
                        angles = [round(degrees(v), 2) for v in (a.yaw_rad, b.yaw_rad, delta)]
                        events.append([*angles, status])
                    entry[name] = events
                cases[f'{seed}/{lo}/{profile}'] = entry
    if len(scores) != len(cases) * len(METHODS):
        raise ValueError('unexpected scores')
    return cases


def render():
    data = json.dumps(inspect_cases(), allow_nan=False, separators=(',', ':'))
    template = Path(__file__).with_name('switchback.html').read_text(encoding='utf8')
    return template.replace('__CASES__', data.replace('<', r'\u003c')).encode('utf8')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', type=Path, help='new .html or .zip file')
    args = parser.parse_args(argv)
    try:
        path = args.path
        if path.suffix not in ('.html', '.zip') or path.exists() or path.is_symlink():
            raise ValueError('choose a new .html or .zip file')
        html = render()
        if path.suffix == '.zip':
            with ZipFile(path, 'x') as archive:
                archive.writestr(ZipInfo('switchback.html'), html,
                                 compress_type=ZIP_DEFLATED, compresslevel=9)
        else:
            with path.open('xb') as out:
                out.write(html)
    except (OSError, ValueError, KeyError, ArithmeticError, csv.Error) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
