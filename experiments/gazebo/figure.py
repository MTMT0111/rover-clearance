"""Render arrival and sampled clearance as separate outcomes for the three drives."""

import argparse
from math import hypot
from pathlib import Path

from experiments.gazebo.control import INSPECTION, MARGIN
from rover_clearance.plot import render
from rover_clearance.replay import Settings, replay


def figure(folder):
    runs = [replay(folder / f'{name}.csv', Settings(margin_m=MARGIN))
            for name in ('direct', 'guarded', 'detour')]
    arrivals = {}
    for run in runs:
        b = run.frames[-1].b
        arrivals[run.name] = (hypot(b.x - INSPECTION.x, b.y - INSPECTION.y) <= 0.03
                              and abs(b.yaw) <= 0.08)
    return render(runs, arrivals=arrivals)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('svg', type=Path)
    args = parser.parse_args()
    svg = figure(args.folder)
    with args.svg.open('x', encoding='utf-8', newline='\n') as stream:
        stream.write(svg)
