"""An accessible table of per-condition medians and recovery counts."""

from html import escape
from statistics import median


METHODS = ('imu_resume', 'compass', 'calibrated', 'guarded', 'confirmed')
TITLES = ('No compass', 'Plain compass', 'Calibrated', 'Immediate gate', 'Four to confirm')
LABELS = {
    'clean': 'Noise only',
    'bias_plus': 'Fixed +15°',
    'bias_minus': 'Fixed −15°',
    'burst': 'Outliers at 5–7 s',
    'combined': 'Fixed +15° and outliers at 5–7 s',
    'late_bias': 'New +15° after outage',
    'early_burst': 'Outliers at 1–3 s',
    'long_burst': 'Outliers at 1–5 s',
}
INK, GRAY, TEAL, BLUE = '#132e42', '#445d6b', '#006a5a', '#334b98'


def render(rows):
    groups = {(p, m): [r for r in rows if (r['profile'], r['method']) == (p, m)]
              for p in LABELS for m in METHODS}
    if any(len(g) != 12 for g in groups.values()):
        raise ValueError('expected 12 paired results per method and condition')
    out = ['<svg xmlns="http://www.w3.org/2000/svg" width="1260" height="860" '
           'viewBox="0 0 1260 860" font-family="Arial, Helvetica, sans-serif" role="img" '
           'aria-labelledby="title desc">',
           '<title id="title">Compass recovery under eight sensor conditions</title>',
           '<desc id="desc">Median position errors of five estimators on twelve paired replays. '
           'Confirmation helps when the first three headings fail. With five early outliers '
           'no confirmed trajectory finishes within tolerance for two seconds.</desc>']

    def box(x, y, w, h, color, radius=0):
        out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{color}" rx="{radius}"/>')

    def text(x, y, value, size, color=INK, bold=False, align='start'):
        out.append(f'<text x="{x}" y="{y}" fill="{color}" font-size="{size}" '
                   f'font-weight="{700 if bold else 400}" text-anchor="{align}">{escape(value)}</text>')

    box(0, 0, 1260, 860, '#ffffff')
    box(0, 0, 1260, 129, INK)
    text(34, 34, 'SENSOR FUSION    /    SYNTHETIC COMPASS', 15, '#88e5ca', True)
    text(1225, 34, '4 DRIVES    ×    3 GYRO OUTAGES', 15, '#c0d6e4', True, 'end')
    text(32, 78, 'When the first headings are wrong', 37, '#ffffff', True)
    text(34, 109, 'Median position RMSE after a 10 s gyro outage, in meters. Shorter bars mean less error.',
         19, '#d9e9f1')

    centers = [408 + i*181 for i in range(5)]
    text(34, 167, 'Compass condition', 18, GRAY, True)
    for x, label, color in zip(centers, TITLES, (GRAY, GRAY, GRAY, TEAL, BLUE)):
        text(x, 167, label, 18, color, True, 'middle')

    for i, (profile, label) in enumerate(LABELS.items()):
        top = 184 + i*52
        box(20, top, 1220, 51, '#f5f8f9' if i % 2 == 0 else '#ffffff')
        text(34, top+32, label, 18, INK, i >= 6)
        for j, (x, method) in enumerate(zip(centers, METHODS)):
            value = median(float(r['post_position_rmse_m']) for r in groups[profile, method])
            color = (GRAY, INK, INK, TEAL, BLUE)[j]
            if j >= 3 and i >= 6:
                box(x-86, top, 172, 51, '#e2f3ed' if j == 3 else '#e9edfc')
            text(x, top+26, f'{value:.3f}', 22, color, True, 'middle')
            box(x-63, top+35, 126, 5, '#dce5ea', 2)
            box(x-63, top+35, f'{126*value/1.5:.2f}', 5, color, 2)
    text(34, 627, 'Outliers add 75° to each listed 1 Hz reading. Times start when the gyro returns.',
         17, GRAY)

    box(0, 650, 1260, 210, INK)
    text(34, 688, 'Recovered through the finish', 24, '#ffffff', True)
    text(1226, 686, 'Replays meeting both limits for at least the last 2 s', 17, '#d9e9f1', False, 'end')
    for i, profile in enumerate(('early_burst', 'long_burst')):
        y = 733 + 48*i
        text(34, y, LABELS[profile], 18, '#ffffff', True)
        for x, method in zip(centers, METHODS):
            count = sum(r['recovery_s'] not in ('', None) for r in groups[profile, method])
            color = '#8ceacf' if count >= 6 else '#ffffff'
            text(x, y, f'{count} / 12', 21, color, True, 'middle')
            for k in range(12):
                box(x-59+10*k, y+8, 7, 5, color if k < count else '#456075', 1)
    text(34, 835, 'Limits are 0.50 m in position and 10° in heading. Four-reading confirmation was added after inspecting early failures.',
         17, '#d9e9f1')
    out.append('</svg>')
    return '\n'.join(out) + '\n'
