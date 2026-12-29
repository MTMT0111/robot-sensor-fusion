"""Render a standalone position error plot with a shared elapsed-time axis."""

from itertools import groupby
from math import ceil, degrees, floor, hypot, isfinite, log10
from .core import NS


INK, DIM, GRID = '#152b3e', '#475f72', '#dce5ed'
WHEEL, GYRO, EKF = '#bd482c', '#5647b6', '#007568'


def _nice(value):
    base = 10 ** floor(log10(value))
    return next(i * base for i in (1, 2, 2.5, 5, 10, 20) if i * base >= value)


def _changes(used):
    start = 0
    for active, group in groupby(used):
        end = start + sum(1 for _ in group)
        yield start, end, active
        start = end


def render(samples, result):
    duration = (samples[-1].t_ns - samples[0].t_ns) / NS
    series = [('Wheels', WHEEL, result.wheel), ('Gyro turn', GYRO, result.gyro),
              ('EKF', EKF, result.ekf)]
    coverage = result.coverage
    out = ['<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="712" '
           'viewBox="0 0 1200 712" font-family="Arial, Helvetica, sans-serif">',
           '<title>Wheel and gyro replay against reference poses</title>',
           '<desc>Common initial pose. Gyro turn and EKF use wheel heading increments '
           'in the amber intervals. All three use wheel travel.</desc>']

    def rect(x, y, w, h, color):
        out.append(f'<rect x="{x:.2f}" y="{y}" width="{w:.2f}" height="{h}" fill="{color}"/>')

    def label(x, y, value, size=16, color=DIM, weight=400, anchor='start'):
        out.append(f'<text x="{x:.2f}" y="{y:.2f}" text-anchor="{anchor}" font-size="{size}" '
                   f'fill="{color}" font-weight="{weight}">{value}</text>')

    def line(x1, y1, x2, y2, color=GRID, width=1):
        out.append(f'<path d="M{x1:.2f} {y1:.2f}L{x2:.2f} {y2:.2f}" '
                   f'stroke="{color}" stroke-width="{width}"/>')

    def trace(points, color, width, dash='none'):
        coords = ' '.join(k for k, _ in groupby(f'{x:.2f},{y:.2f}' for x, y in points))
        out.append(f'<polyline fill="none" stroke="{color}" stroke-width="{width}" '
                   f'stroke-linejoin="round" stroke-linecap="round" stroke-dasharray="{dash}" '
                   f'points="{coords}"/>')

    rect(0, 0, 1200, 712, '#f8fafc')
    rect(0, 0, 1200, 97, INK)
    label(34, 43, 'Wheel and gyro replay', 31, '#ffffff', 700)
    label(35, 75, 'One initial pose. Wheel distance in every method. No later pose corrections.',
          17, '#c4d8e7')
    label(1164, 43, f'{duration:.2f} s', 25, '#7ce0c5', 700, 'end')
    label(1164, 74, f'{len(samples):,} reference poses', 17, '#c4d8e7', 400, 'end')
    label(34, 142, 'Planar motion', 21, INK, 700)
    label(510, 142, 'x and y in metres', 16, DIM, 400, 'end')
    label(568, 142, 'Position error', 21, INK, 700)
    label(1164, 142, 'centimetres', 16, DIM, 400, 'end')

    groups = [('Reference', '#607486', samples)] + [(name, c, e.poses) for name, c, e in series]
    xs, ys = zip(*[(p.x_m, p.y_m) for _, _, path in groups for p in path])
    span = max(.01, max(xs)-min(xs), max(ys)-min(ys))
    if not isfinite(span):
        raise ValueError('plot span is too large')
    unit = _nice(span/5)
    mx, my = min(xs)+(max(xs)-min(xs))/2, min(ys)+(max(ys)-min(ys))/2
    scale = 393/span

    def project(x, y):
        return 288+(x-mx)*scale, 391-(y-my)*scale

    def ticks(center):
        for i in range(ceil((center-.55*span)/unit), floor((center+.55*span)/unit)+1):
            yield i*unit

    for xt in ticks(mx):
        x = project(xt, my)[0]
        line(x, 172, x, 610)
        label(x, 635, f'{xt:g}', 14, DIM, 400, 'middle')
    for yt in ticks(my):
        y = project(mx, yt)[1]
        line(69, y, 507, y)
        label(59, y+5, f'{yt:g}', 14, DIM, 400, 'end')
    for i, (name, color, path) in enumerate(groups):
        trace((project(p.x_m, p.y_m) for p in path), color, [7, 3, 4, 2.6][i],
              '7 5' if i == 3 else 'none')
        x, y = project(path[-1].x_m, path[-1].y_m)
        out.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{8-i}" fill="{color}" '
                   'stroke="white" stroke-width="1.5"/>')
        x = (34, 175, 297, 436)[i]
        line(x, 675, x+20, 675, color, 4)
        label(x+28, 681, name, 15, color, 700)

    def time_x(s):
        return 619 + 540 * ((s.t_ns - samples[0].t_ns) / NS / duration)

    maximum = max(.001, max(e.metrics['max_position_error_m'] for _, _, e in series))
    step = _nice(maximum*100/4)
    for start, end, active in _changes(result.used_imu):
        x = time_x(samples[start])
        w = time_x(samples[end]) - x
        rect(x, 369, w, 9, '#44ab9e' if active else '#d67e16')
        if not active:
            rect(x, 176, w, 183, '#faead4')
    for i in range(5):
        y = 359-45.75*i
        line(619, y, 1159, y)
        label(609, y+5, f'{i*step:g}', 14, DIM, 400, 'end')
        x = 619+135*i
        line(x, 176, x, 359)
        label(x, 400, f'{duration*i/4:.1f}', 14, DIM, 400, 'middle')
    for name, color, e in series:
        trace(((time_x(s), 359 - 45.75*100*hypot(p.x_m-s.x_m, p.y_m-s.y_m)/step)
               for p, s in zip(e.poses, samples)), color, 2.7, '6 4' if name == 'EKF' else 'none')
    label(568, 439, f"IMU used in {coverage['used_intervals']:,} of {coverage['intervals']:,} intervals",
          16, EKF, 700)
    label(1164, 439, 'Elapsed time (s)', 15, DIM, 400, 'end')
    label(568, 489, 'Heading', 16, DIM, 700)
    columns = [826, 990, 1164]
    for x, heading in zip(columns, ['XY RMSE', 'Final XY', 'Yaw RMSE']):
        label(x, 489, heading, 16, DIM, 700, 'end')
    for i, (name, color, e) in enumerate(series):
        y = 532+47*i
        line(568, y-30, 1164, y-30)
        label(568, y, name, 18, color, 700)
        m = e.metrics
        for x, value in zip(columns, [f"{100*m['position_rmse_m']:.2f} cm",
                                      f"{100*m['final_position_error_m']:.2f} cm",
                                      f"{degrees(m['yaw_rmse_rad']):.2f}°"]):
            label(x, y, value, 18, INK, 700, 'end')
    line(568, 645, 1164, 645)
    fallback = coverage['fallback_intervals']
    label(568, 680, f'{fallback:,} wheel-only fallback intervals' +
          (' shown in amber.' if fallback else '. Dots mark endpoints.'), 16)
    return '\n'.join(out + ['</svg>', ''])
