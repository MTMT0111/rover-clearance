"""Check the recorded outcomes independently of the online controller."""

import json
from math import hypot
from pathlib import Path
import sys

from experiments.gazebo.control import ANCHOR, GUARD, INSPECTION, MARGIN, OPERATOR
from rover_clearance.replay import Settings, replay


def check(folder):
    report = json.loads((folder / 'report.json').read_text())
    if report['settings']['margin_m'] != MARGIN:
        raise ValueError('Unexpected margin')
    phases = {
        'direct': ['approach', 'inspect', 'margin_stop'],
        'guarded': ['approach', 'inspect', 'guard_stop'],
        'detour': ['approach', 'reverse', 'pass', 'inspect', 'arrived'],
    }
    if [row['name'] for row in report['runs']] != list(phases):
        raise ValueError('Missing or unexpected trials')
    for i, (route, expected) in enumerate(phases.items()):
        trial = json.loads((folder / route / 'trial.json').read_text())
        run = replay(folder / f'{route}.csv', Settings(margin_m=MARGIN))
        if run.summary() != report['runs'][i] or run.summary() != trial['summary']:
            raise ValueError('Online log and offline replay differ')
        if [e['phase'] for e in trial['events']] != expected:
            raise ValueError(f'Unexpected mission phases for {route}')
        for robot, goal in (('a', OPERATOR), ('b', ANCHOR)):
            p = trial['events'][1][robot]
            if hypot(p['x'] - goal.x, p['y'] - goal.y) > .02:
                raise ValueError(f'{robot} did not reach its work pose')
        if run.minimum.gap_m <= 0 or run.failed != (route == 'direct'):
            raise ValueError(f'Expected only the direct approach to violate the margin: {route}')
        b = run.frames[-1].b
        arrived = hypot(b.x - INSPECTION.x, b.y - INSPECTION.y) <= .03 and abs(b.yaw) <= .08
        if arrived != (route == 'detour') or arrived != trial['arrived']:
            raise ValueError(f'Check inspection endpoint for {route}: {b}')
        trigger = GUARD if route == 'guarded' else MARGIN
        if trigger != trial['brake_trigger_m']:
            raise ValueError(f'Unexpected brake threshold for {route}')
        if route != 'detour':
            first = next(f for f in run.frames if f.gap_m <= trigger)
            if first.time_s != trial['stop_request_s']:
                raise ValueError(f'Unexpected brake time for {route}')
        print(f'{route}: {trial["stop"]}, minimum measured gap {run.minimum.gap_m:.5f} m')


if __name__ == '__main__':
    check(Path(sys.argv[1]))
