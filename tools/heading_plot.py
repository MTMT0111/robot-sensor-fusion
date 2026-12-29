"""Render the original circuit outage with and without simulated heading updates."""

import argparse
from math import degrees, hypot, remainder, tau
from pathlib import Path

from robot_sensor_fusion.plot import _nice
from .heading_study import run_case


INK, DIM, GRID = '#132e42', '#435d6c', '#d8e1e8'
BASE, AIDED = '#b64828', '#037563'


def render():
    samples, resumed, aided, stamps = run_case('evaluation', 10, 20)
    t0 = samples[0].t_ns
    t = [(p.t_ns - t0)*1e-9 for p in samples]
    start = (stamps[0]-t0)*1e-9
    x = lambda sec: 89 + 712*sec/t[-1]
    out = ['<svg xmlns="http://www.w3.org/2000/svg" width="1220" height="690" '
           'viewBox="0 0 1220 690" font-family="Arial, Helvetica, sans-serif">',
           '<title>Simulated heading updates after a gyro outage</title>',
           '<desc>Position and yaw errors on the Gazebo circuit. Synthetic observations '
           'are generated from reference yaw plus noise once per second.</desc>']

    def rect(left, top, w, h, color):
        out.append(f'<rect x="{left:.2f}" y="{top:.2f}" width="{w:.2f}" height="{h}" fill="{color}"/>')

    def label(left, top, text, size=16, color=DIM, bold=False, align='start'):
        out.append(f'<text x="{left:.2f}" y="{top:.2f}" font-size="{size}" '
                   f'font-weight="{700 if bold else 400}" text-anchor="{align}" fill="{color}">'
                   f'{text}</text>')

    rect(0, 0, 1220, 690, '#f8fafc')
    rect(0, 0, 1220, 108, INK)
    label(34, 47, 'After the gyro returns', 33, 'white', True)
    label(34, 81, 'Same Gazebo circuit and wheel data. The second replay adds a synthetic compass.',
          18, '#d2e1e9')
    label(1185, 48, '10–20 s', 29, '#ffdc99', True, 'end')
    label(1185, 80, 'Gyro data removed', 16, '#d2e1e9', False, 'end')
    rect(88, 134, 28, 5, BASE)
    label(126, 142, 'Gyro resumes', 16, BASE, True)
    rect(293, 134, 28, 5, AIDED)
    label(331, 142, 'Gyro + simulated compass', 16, AIDED, True)
    rect(631, 129, 20, 14, '#ffe4af')
    label(661, 142, 'Gyro outage', 16)
    cases = [(resumed, BASE), (aided, AIDED)]
    panels = [
        ('Position error (m)', 198, lambda a, b: hypot(a.x_m-b.x_m, a.y_m-b.y_m)),
        ('Absolute yaw error (degrees)', 433,
         lambda a, b: abs(degrees(remainder(a.yaw_rad-b.yaw_rad, tau)))),
    ]
    for title, y, error in panels:
        label(88, y-13, title, 18, INK, True)
        series = [([error(s, p) for s, p in zip(samples, e.poses)], c) for e, c in cases]
        step = _nice(max(max(v) for v, _ in series)/4)
        rect(x(10), y, x(20)-x(10), 158, '#ffebc6')
        for i in range(5):
            yp = y+158-39.5*i
            rect(89, yp, 712, 1, GRID)
            label(76, yp+5, f'{i*step:g}', 14, DIM, False, 'end')
        for sec in range(0, 101, 20):
            rect(x(sec), y, 1, 158, GRID)
            label(x(sec), y+180, str(sec), 14, DIM, False, 'middle')
        for values, color in series:
            coords = ' '.join(f'{x(sec):.2f},{y+158-39.5*v/step:.2f}' for sec,v in zip(t,values))
            out.append(f'<polyline points="{coords}" stroke="{color}" fill="none" '
                       'stroke-width="2.4" stroke-linejoin="round"/>')
    for stamp in stamps:
        rect(x((stamp-t0)/1e9), 625, 1.5, 9, AIDED)
    label(89, 661, 'Elapsed time (s)', 15)
    label(801, 661, 'Each tick marks one simulated heading reading', 15, DIM, False, 'end')
    rect(840, 133, 1, 516, GRID)
    label(875, 164, 'Full circuit', 22, INK, True)
    for row, (e, color) in enumerate(cases):
        y = 207+155*row
        label(875, y, ('Gyro resumes', 'Gyro + simulated compass')[row], 18, color, True)
        m = e.metrics
        for i, (name, value) in enumerate([
                ('XY RMSE', f"{100*m['position_rmse_m']:.2f} cm"),
                ('Final XY error', f"{100*m['final_position_error_m']:.2f} cm"),
                ('Yaw RMSE', f"{degrees(m['yaw_rmse_rad']):.2f}°")]):
            label(875, y+33+29*i, name)
            label(1180, y+33+29*i, value, 17, INK, True, 'end')
        rect(875, y+119, 305, 1, GRID)
    label(875, 527, 'Synthetic observations', 18, INK, True)
    for i, line in enumerate([f'First reading at {start:g} s, then 1 Hz.',
                              'Reference yaw plus Gaussian noise',
                              'with a 2° standard deviation.',
                              'No position observations.']):
        label(875, 563+26*i, line, 16)
    return '\n'.join(out+['</svg>', ''])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--svg', type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.svg.suffix.lower() != '.svg':
            raise ValueError('choose a new .svg file')
        svg = render()
        with args.svg.open('x', encoding='utf-8', newline='\n') as stream:
            stream.write(svg)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
