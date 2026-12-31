"""A dependency-free paired comparison of the nine switchback windows."""

from .switchback import CONDITIONS, METHODS, SEEDS, WINDOWS


def render(rows, report):
    ink, muted, line = '#112e43', '#4f6575', '#d5e0e5'
    orange, teal = '#a74318', '#006959'
    case = {(r['seed'], r['drop_start_s'], r['method']): r['post_position_rmse_m']
            for r in rows if r['profile'] == 'long_burst'}
    lines = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1180 822" role="img" '
             'aria-labelledby="title description">',
             '<title id="title">Switchback • five incorrect compass readings</title>',
             '<desc id="description">Post-gap position RMSE for nine paired windows. '
             'Circles show four-reading confirmation. Squares add an independent veto. '
             'The table includes clean and shared-fault controls.</desc>',
             '<rect width="1180" height="822" fill="#f7fafb"/>',
             '<g font-family="DejaVu Sans,Arial,sans-serif">']

    def text(x, y, msg, size=18, weight=400, fill=ink, align='start'):
        lines.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}" '
                     f'fill="{fill}" text-anchor="{align}">{msg}</text>')

    def stroke(x, y, end, h, color=line, width=1):
        lines.append(f'<path d="M{x} {y}L{end} {h}" stroke="{color}" stroke-width="{width}"/>')

    def marker(x, y, square):
        if square:
            lines.append(f'<rect x="{x-7:.1f}" y="{y-7}" width="14" height="14" fill="{teal}"/>')
        else:
            lines.append(f'<circle cx="{x:.1f}" cy="{y}" r="7" fill="{orange}"/>')

    text(34, 36, 'GAZEBO   /   SWITCHBACK     •     TWO SYNTHETIC HEADINGS     /     1 Hz', 16, 700, muted)
    text(32, 83, 'What if the first five compass readings are wrong?', 36, 700)
    text(34, 119, 'Each point shows post-gap position RMSE in metres. Lower is better.', 20, 400, muted)
    marker(47, 159, False)
    text(66, 165, 'Four to confirm', 19, 700, orange)
    marker(278, 159, True)
    text(297, 165, 'Add independent veto', 19, 700, teal)
    delta = report['long_burst']['independent']['median_paired_delta_m']
    text(1146, 165, f'Median paired change    {delta:+.3f} m', 21, 700, teal, 'end')
    for i, (lo, hi) in enumerate(WINDOWS):
        x = 34 + i*380
        text(x, 218, f'Gyro off   ({lo}, {hi}] s', 20, 700)
        origin = x + 59
        for tick in (0, .4, .8, 1.2):
            xp = origin + round(tick * 214)
            stroke(xp, 238, xp, 352)
            text(xp, 376, f'{tick:.1f}', 16, 400, muted, 'middle')
        for j, seed in enumerate(SEEDS):
            y = 255 + 40*j
            text(x, y+6, seed, 17, 700, muted)
            a, b = [round(origin + 214*case[seed, lo, m], 1) for m in ('confirmed', 'independent')]
            stroke(a, y, b, y, '#89a3ae', 3)
            marker(a, y, False)
            marker(b, y, True)
    text(34, 414, 'Rows show Gazebo seeds 701–703. Each drive appears in all three windows.', 18, 400, muted)
    stroke(34, 438, 1146, 438)
    text(34, 477, 'Median RMSE (m)   /   sustained recoveries', 25, 700)
    text(34, 519, 'Method', 18, 700, muted)
    headers = ('No burst', 'First three wrong', 'First five wrong')
    centers = [458, 731, 1005]
    for x, header in zip(centers, headers, strict=True):
        text(x, 519, header, 18, 700, muted, 'middle')
    labels = ('Wheels + gyro', 'Raw primary', 'Four to confirm', 'Add independent veto', 'Add shared-fault veto')
    for j, (method, label) in enumerate(zip(METHODS, labels, strict=True)):
        y = 554 + j*43
        if method == 'independent':
            lines.append(f'<rect x="22" y="{y-28}" width="1136" height="43" fill="#dbf1eb"/>')
        stroke(34, y-28, 1146, y-28)
        color = {'confirmed': orange, 'independent': teal}.get(method, ink)
        weight = 700 if method in ('confirmed', 'independent') else 400
        text(34, y, label, 18, weight, color)
        for cx, profile in zip(centers, CONDITIONS, strict=True):
            metrics = report[profile][method]
            text(cx-14, y, f"{metrics['median_post_xy_m']:.3f}", 19, weight, color, 'end')
            text(cx+13, y, f"·   {metrics['recovered']}/9", 19, weight, color)
    stroke(34, 745, 1146, 745)
    text(34, 776, 'Sustained recovery requires ≤0.50 m and ≤10° through the finish for at least 2 s.', 18, 400, muted)
    text(34, 803, 'Both channels have 2° noise. The shared control adds the same +75° burst to both.', 18, 400, muted)
    return '\n'.join(lines + ['</g>', '</svg>', ''])
