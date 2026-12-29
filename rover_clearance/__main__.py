"""Check two rectangular footprints at synchronized samples in each CSV file."""

import argparse
import csv
from dataclasses import asdict
import json
from pathlib import Path
import sys

from .geometry import Size
from .plot import render
from .replay import EPSILON, Settings, nanoseconds, replay


class Parser(argparse.ArgumentParser):
    """Route invalid arguments through the same JSON diagnostics as bad data."""

    def error(self, message):
        raise ValueError(message)


def options(argv):
    parser = Parser(description=__doc__, allow_abbrev=False)
    parser.add_argument('files', type=Path, nargs='+', help='CSV with both A and B')
    for rover in ('a', 'b'):
        parser.add_argument(f'--size-{rover}', type=float, nargs=2, default=(.45, .32),
                            metavar=('LENGTH', 'WIDTH'), help='footprint in metres (0.45 0.32)')
    parser.add_argument('--step', default='0.05', help='maximum replay step in seconds (0.05)')
    parser.add_argument('--max-gap', default='1', help='maximum input gap in seconds (1)')
    parser.add_argument('--margin', type=float, default=0, help='required clearance in metres (0)')
    parser.add_argument('--trim', action='store_true', help='restrict mismatched spans to overlap')
    parser.add_argument('--svg', type=Path, help='write a route and time comparison figure')
    parser.add_argument('--json', action='store_true', help='print machine-readable results')
    return parser.parse_args(argv)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    try:
        args = options(argv)
        cfg = Settings(size_a=Size(*args.size_a), size_b=Size(*args.size_b),
                       step_ns=nanoseconds(args.step), max_gap_ns=nanoseconds(args.max_gap),
                       margin_m=args.margin, trim=args.trim)
        runs = []
        for path in args.files:
            try:
                runs.append(replay(path, cfg))
            except (ValueError, csv.Error) as exc:
                raise ValueError(f'{path}: {exc}') from exc
        if args.svg:
            if args.svg.exists() and any(args.svg.samefile(p) for p in args.files):
                raise ValueError('SVG output would overwrite input CSV')
            figure = render(runs).encode('utf-8')
            with args.svg.open('xb') as destination:
                destination.write(figure)
    except (OSError, ValueError) as exc:
        if '--json' in argv:
            print(json.dumps({'status': 'invalid', 'error': str(exc)}))
        else:
            print(f'INVALID  {exc}', file=sys.stderr)
        return 2

    failed = any(run.failed for run in runs)
    if args.json:
        print(json.dumps({'status': 'fail' if failed else 'pass', 'settings': asdict(cfg),
                          'epsilon_m': EPSILON, 'runs': [run.summary() for run in runs]},
                         indent=2, allow_nan=False))
    else:
        for run in runs:
            m = run.minimum
            tag = 'FAIL' if run.failed else 'PASS'
            scope = 'shared interval only' if run.trimmed else 'full interval'
            print(f'{tag}  {run.name}  min {m.gap_m:+.6g} m at {m.time_s:g} s'
                  f'  |  end {run.frames[-1].gap_m:+.6g} m  |  {len(run.frames)} samples  |  {scope}')
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
