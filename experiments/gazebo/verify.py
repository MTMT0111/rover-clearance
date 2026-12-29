"""Check the recorded outcomes independently of the online controller."""

import json
from math import hypot
from pathlib import Path
import sys

from experiments.gazebo.control import ANCHOR, INSPECTION, MARGIN, OPERATOR
from rover_clearance.replay import Settings, replay


def check(folder):
    report = json.loads((folder / 'report.json').read_text())
    if report['settings']['margin_m'] != MARGIN:
        raise ValueError('Unexpected margin')
    for i, route in enumerate(('direct', 'detour')):
        trial = json.loads((folder / route / 'trial.json').read_text())
        run = replay(folder / f'{route}.csv', Settings(margin_m=MARGIN))
        if run.summary() != report['runs'][i] or run.summary() != trial['summary']:
            raise ValueError('Online log and offline replay differ')
        expected = (['approach', 'inspect', 'margin_stop'] if route == 'direct'
                    else ['approach', 'reverse', 'pass', 'inspect', 'arrived'])
        if [e['phase'] for e in trial['events']] != expected:
            raise ValueError(f'Unexpected mission phases for {route}')
        for robot, goal in (('a', OPERATOR), ('b', ANCHOR)):
            p = trial['events'][1][robot]
            if hypot(p['x'] - goal.x, p['y'] - goal.y) > .02:
                raise ValueError(f'{robot} did not reach its work pose')
        if run.minimum.gap_m <= 0 or run.failed != (route == 'direct'):
            raise ValueError(f'Expected only the direct approach to violate the margin: {route}')
        if route == 'detour':
            b = run.frames[-1].b
            if hypot(b.x - INSPECTION.x, b.y - INSPECTION.y) > .03 or abs(b.yaw) > .08:
                raise ValueError(f'Check inspection endpoint: {b}')
        print(f'{route}: {trial["stop"]}, minimum measured gap {run.minimum.gap_m:.5f} m')


if __name__ == '__main__':
    check(Path(sys.argv[1]))
