"""Render the same scored frames as route and elapsed-time plots, with shared scales."""

from html import escape
from itertools import groupby
from math import ceil, degrees, floor, hypot, log10

from .replay import EPSILON, NS, Run

INK, FAINT, GRID = '#132e43', '#486073', '#dce5e9'
BLUE, RED, GREEN = '#275c9e', '#c9442e', '#007d67'


def _step(span):
    target = span / 4
    decade = 10 ** floor(log10(target))
    return next(n * decade for n in (1, 2, 5, 10) if n * decade >= target)


def render(runs: list[Run], *, arrivals: dict[str, bool] | None = None) -> str:
    height = 140 + 286 * len(runs)
    cfg = runs[0].settings
    out = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="{height}" '
        f'viewBox="0 0 1200 {height}" font-family="Arial, sans-serif">',
        '<title>Sampled rover clearance by route</title>',
        '<desc>Solid rectangles show both rovers at minimum signed clearance. '
        'The graph marks that sample with a dot. Negative values mean overlap.</desc>',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
    ]

    def label(x, y, content, size=17, color=FAINT, bold=False, anchor='start'):
        out.append(f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" '
                   f'font-weight="{700 if bold else 400}" text-anchor="{anchor}" '
                   f'fill="{color}">{escape(str(content))}</text>')

    def line(x1, y1, x2, y2, color=GRID, width=1, dash='none'):
        out.append(f'<path d="M{x1:.2f} {y1:.2f} L{x2:.2f} {y2:.2f}" fill="none" '
                   f'stroke="{color}" stroke-width="{width}" stroke-dasharray="{dash}"/>')

    def route(run, top, center_x, center_y, color):
        def point(p):
            return 420 + (p.x - center_x) * scale, top + 143 - (p.y - center_y) * scale

        for key, size, paint in (('a', cfg.size_a, BLUE), ('b', cfg.size_b, color)):
            poses = [getattr(f, key) for f in run.frames]
            coords = ' '.join(f'{x:.2f},{y:.2f}' for (x, y), _ in groupby(map(point, poses)))
            out.append(f'<polyline points="{coords}" stroke="{paint}" stroke-width="3" '
                       'stroke-linejoin="round" fill="none"/>')
            for pose, ghost in [(poses[0], True), (poses[-1], True),
                                (getattr(run.minimum, key), False)]:
                x, y = point(pose)
                w, h = scale * size.length, scale * size.width
                out.append(f'<g transform="translate({x:.2f} {y:.2f}) rotate({-degrees(pose.yaw):.3f})">'
                           f'<rect x="{-w/2:.2f}" y="{-h/2:.2f}" width="{w:.2f}" height="{h:.2f}" '
                           f'fill="{paint}" fill-opacity="{0.06 if ghost else 0.72}" '
                           f'stroke="{paint}" stroke-width="{1.6 if ghost else 2.4}" '
                           f'stroke-dasharray="{"5 4" if ghost else "none"}"/>')
                if not ghost:
                    out.append(f'<path d="M{w*.10:.2f} {-h*.20:.2f} L{w*.33:.2f} 0 '
                               f'L{w*.10:.2f} {h*.20:.2f}" fill="none" stroke="#fff" '
                               'stroke-width="3" stroke-linejoin="round"/>')
                out.append('</g>')
            if point(poses[0]) != point(poses[-1]):
                for pose, fill in ((poses[0], '#fff'), (poses[-1], paint)):
                    x, y = point(pose)
                    out.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="4.5" '
                               f'fill="{fill}" stroke="{paint}" stroke-width="2"/>')

    # All maps have identical scale. Each is recentred for traces with different origins.
    bounds = []
    padding = max(hypot(s.length, s.width) for s in (cfg.size_a, cfg.size_b))
    for run in runs:
        xs = [p.x for f in run.frames for p in (f.a, f.b)]
        ys = [p.y for f in run.frames for p in (f.a, f.b)]
        bounds.append((min(xs), max(xs), min(ys), max(ys)))
    scale = min(min(256 / (r-l+padding), 236 / (t-b+padding)) for l, r, b, t in bounds)
    duration = max(r.frames[-1].time_s for r in runs)
    dt = _step(duration)
    ticks = ceil(duration / dt)
    lo = min(0, min(r.minimum.gap_m for r in runs))
    hi = max(.01, cfg.margin_m, max(f.gap_m for r in runs for f in r.frames))
    dg = _step((hi - lo) * 0.8)
    lower, upper = floor(lo / dg), ceil(hi / dg)
    label(38, 53, 'Rover clearance', 33, INK, True)
    label(330, 51, 'A', 18, BLUE, True)
    line(355, 45, 378, 45, BLUE, 7)
    label(406, 51, 'B', 18, INK, True)
    line(430, 45, 443, 45, RED, 7)
    line(443, 45, 456, 45, GREEN, 7)
    label(499, 51, '○ Start    ● Finish    /    Solid outlines at minimum')
    detail = (f'Margin {cfg.margin_m * 100:g} cm' if arrivals is not None
              else f'Step ≤ {cfg.step_ns / NS:g} s')
    label(1158, 51, detail, 18, FAINT, anchor='end')
    for x, head in [(40, 'MINIMUM GAP'), (294, 'TOP VIEW'), (649, 'SIGNED GAP  /  CM')]:
        label(x, 101, head, 15, FAINT, True)
    label(1158, 101, 'ELAPSED TIME  /  S', 15, FAINT, True, 'end')

    for index, (run, (l, r, b, t)) in enumerate(zip(runs, bounds)):
        top = 118 + index * 286
        line(38, top, 1158, top)
        color = RED if run.failed else GREEN
        worst = run.minimum
        name = run.name[:14] + '…' if len(run.name) > 15 else run.name
        label(40, top+62, name[:1].upper()+name[1:], 25, INK, True)
        label(40, top+121, f'{100 * worst.gap_m:+.2f} cm'.replace('-', '−'), 34, color, True)
        state = ('Overlap' if worst.gap_m < -EPSILON else 'Contact' if worst.gap_m <= EPSILON
                 else 'Within margin' if run.failed else 'Gap')
        label(40, top+156, f'{state} at {worst.time_s:g} s', 19, INK)
        if arrivals is not None:
            arrived = arrivals[run.name]
            label(40, top+183, 'Reached target' if arrived else 'Stopped short',
                  18, GREEN if arrived else '#93530c', True)
        label(40, top+210, f'{len(run.frames)} samples  /  {run.frames[-1].time_s:g} s', 18)
        label(40, top+235, f'End gap {run.frames[-1].gap_m*100:+.2f} cm', 18)
        route(run, top, (l+r)/2, (b+t)/2, color)

        def px(seconds):
            return 650 + seconds / (ticks * dt) * 500

        def py(metres):
            return top + 38 + (upper - metres / dg) / (upper - lower) * 202

        for i in range(ticks + 1):
            x = px(i * dt)
            line(x, top+38, x, top+240)
            label(x, top+265, f'{i*dt:g}', 16, anchor='middle')
        for i in range(lower, upper+1):
            y = py(i * dg)
            line(650, y, 1150, y, FAINT if i == 0 else GRID, 1.6 if i == 0 else 1)
            label(632, y+5, f'{i*dg*100:g}', 16, anchor='end')
        if cfg.margin_m:
            y = py(cfg.margin_m)
            line(650, y, 1150, y, RED, 1.6, '6 5')
        coords = ' '.join(f'{px(f.time_s):.2f},{py(f.gap_m):.2f}' for f in run.frames)
        out.append(f'<polyline points="{coords}" stroke="{color}" fill="none" '
                   'stroke-width="3.5" stroke-linecap="round" stroke-linejoin="round"/>')
        x, y = px(worst.time_s), py(worst.gap_m)
        line(x, top+38, x, top+240, color, 1.6, '4 4')
        out.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="6.5" fill="{color}" '
                   'stroke="#fff" stroke-width="2"/>')
    out.append('</svg>')
    return '\n'.join(out) + '\n'
