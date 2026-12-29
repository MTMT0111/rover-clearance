"""Re-score archived Gazebo odometry and check the controller's stop decisions offline."""

import csv
from itertools import pairwise
import json
from math import hypot
from pathlib import Path
import unittest

from experiments.gazebo.control import ANCHOR, INSPECTION, OPERATOR, Controller, ZERO
from experiments.gazebo.scene import SPAWNS
from rover_clearance.geometry import signed_gap
from rover_clearance.replay import NS, Settings, nanoseconds, replay


EXAMPLES = Path(__file__).resolve().parents[1] / 'examples'
RECORDS = EXAMPLES / 'gazebo'
LIMITS = Settings(margin_m=.10)
PHASES = {
    'direct': ['approach', 'inspect', 'margin_stop'],
    'guarded': ['approach', 'inspect', 'guard_stop'],
    'detour': ['approach', 'reverse', 'pass', 'inspect', 'arrived'],
}


def recorded(route):
    trial = json.loads((RECORDS / route / 'trial.json').read_text(encoding='utf-8'))
    return replay(RECORDS / f'{route}.csv', LIMITS), trial


def distance(a, b):
    return hypot(a.x - b.x, a.y - b.y)


class RecordedTrials(unittest.TestCase):
    def assert_record(self, actual, saved):
        """Keep identifiers and nanosecond stamps exact, allowing libm rounding differences."""
        if isinstance(actual, dict):
            self.assertEqual(set(actual), set(saved))
            for key, value in actual.items():
                self.assert_record(value, saved[key])
        elif isinstance(actual, float):
            self.assertAlmostEqual(actual, saved, delta=1e-9)
        else:
            self.assertEqual(actual, saved)

    def test_exact_pairs_and_offline_replay(self):
        for route in PHASES:
            with self.subTest(route=route):
                run, trial = recorded(route)
                stamps = {'A': [], 'B': []}
                with (RECORDS / f'{route}.csv').open(encoding='utf-8', newline='') as stream:
                    for row in csv.DictReader(stream):
                        stamps[row['rover']].append(nanoseconds(row['time_s']))
                times = stamps['A']
                self.assertEqual(times, stamps['B'])
                self.assertEqual({b - a for a, b in pairwise(times)}, {20_000_000})
                self.assertFalse(run.trimmed)
                self.assertEqual(run.start_ns, times[0])
                self.assertEqual(trial['route'], route)
                self.assert_record(run.summary(), trial['summary'])
                self.assert_record(vars(run.frames[-1].a), trial['final_a'])
                self.assert_record(vars(run.frames[-1].b), trial['final_b'])
                self.assertGreater(run.minimum.gap_m, 0)
                self.assertEqual(run.failed, route == 'direct')
                self.assertEqual(run.minimum.gap_m < .10, route == 'direct')

    def test_phases_follow_recorded_pairs(self):
        for route, expected in PHASES.items():
            with self.subTest(route=route):
                run, trial = recorded(route)
                events = trial['events']
                self.assertEqual([e['phase'] for e in events], expected)
                self.assertEqual(trial['stop'], expected[-1])
                first = run.frames[0]
                self.assertLess(distance(first.a, SPAWNS['A']), .02)
                self.assertLess(distance(first.b, SPAWNS['B']), .02)
                # Only paired observations were available to the online controller.
                # Exclude any intermediate frames inserted by the offline replay.
                with (RECORDS / f'{route}.csv').open(encoding='utf-8', newline='') as stream:
                    observed = {nanoseconds(row['time_s']) for row in csv.DictReader(stream)}
                ctl = Controller(route)
                ctl.change('approach', run.start_ns, first.a, first.b)
                with (RECORDS / route / 'commands.csv').open(encoding='utf-8', newline='') as stream:
                    logged = {int(row['stamp_ns']): row for row in csv.DictReader(stream)}
                self.assertEqual(observed, set(logged))
                for frame in run.frames:
                    stamp = run.start_ns + round(frame.time_s * NS)
                    if stamp in observed:
                        commands = ctl.step(stamp, frame.a, frame.b)
                        log = logged[stamp]
                        self.assertEqual(ctl.phase, log['phase'])
                        self.assertAlmostEqual(frame.gap_m, float(log['gap_m']), delta=1e-9)
                        for field, value in zip(('a_m_s', 'a_rad_s', 'b_m_s', 'b_rad_s'),
                                                (*commands[0], *commands[1])):
                            self.assertAlmostEqual(value, float(log[field]), delta=1e-9)
                        if stamp >= events[-1]['stamp_ns']:
                            self.assertEqual(commands, (ZERO, ZERO))
                self.assertEqual(len(ctl.events), len(events))
                for actual, saved in zip(ctl.events, events):
                    self.assert_record(actual, saved)
                self.assertGreaterEqual(max(observed) - ctl.stop_ns, NS)

    def test_stop_requests_and_arrival(self):
        stops = {}
        for route in PHASES:
            with self.subTest(route=route):
                run, trial = recorded(route)
                trigger = .14 if route == 'guarded' else .10
                self.assertAlmostEqual(trial['brake_trigger_m'], trigger)
                stamp = trial['events'][-1]['stamp_ns']
                request_s = (stamp - run.start_ns) / NS
                self.assertAlmostEqual(trial['stop_request_s'], request_s, delta=1e-9)
                stop = next(f for f in run.frames if round(f.time_s * NS) == stamp - run.start_ns)
                self.assertAlmostEqual(trial['gap_at_stop_request_m'], stop.gap_m, delta=1e-9)
                end = run.frames[-1].b
                error = distance(end, INSPECTION)
                self.assertAlmostEqual(error, trial['distance_to_goal_m'], delta=1e-9)
                self.assertEqual(trial['arrived'], route == 'detour')
                if route == 'detour':
                    self.assertGreater(run.minimum.gap_m, trigger)
                    self.assertLess(error, .03)
                    self.assertLess(abs(end.yaw), .08)
                else:
                    self.assertGreater(error, 1.)
                    self.assertLessEqual(stop.gap_m, trigger)
                    self.assertLess(run.minimum.gap_m, stop.gap_m)
                    self.assertGreater(run.minimum.time_s, request_s)
                    stops[route] = request_s
        self.assertLess(stops['guarded'], stops['direct'])

    def test_intermediate_samples_retain_measured_minima(self):
        for route in PHASES:
            measured, _ = recorded(route)
            for step in (10_000_000, 5_000_000):
                dense = replay(RECORDS / f'{route}.csv', Settings(step_ns=step, margin_m=.10))
                self.assertAlmostEqual(dense.minimum.gap_m, measured.minimum.gap_m)
                self.assertEqual(dense.minimum.time_s, measured.minimum.time_s)
                self.assertEqual(dense.failed, measured.failed)

    def test_static_targets_and_unbraked_reference_routes(self):
        start_gap = signed_gap(OPERATOR, ANCHOR)
        end_gap = signed_gap(OPERATOR, INSPECTION)
        self.assertAlmostEqual(start_gap, .38)
        self.assertAlmostEqual(end_gap, .48)
        for route in PHASES:
            with self.subTest(route=route):
                run, trial = recorded(route)
                anchor_ns = trial['events'][1]['stamp_ns'] - run.start_ns
                work = next(f for f in run.frames if round(f.time_s * NS) == anchor_ns)
                self.assertLess(distance(work.a, OPERATOR), .02)
                self.assertLess(distance(work.b, ANCHOR), .02)
                self.assertAlmostEqual(work.gap_m, start_gap, delta=.02)
                reference = 'detour' if route == 'detour' else 'direct'
                plan = replay(EXAMPLES / f'{reference}.csv', LIMITS)
                self.assertAlmostEqual(plan.frames[0].gap_m, start_gap)
                self.assertAlmostEqual(plan.frames[-1].gap_m, end_gap)
                if route == 'detour':
                    self.assertAlmostEqual(run.frames[-1].gap_m, end_gap, delta=.02)
                    self.assertAlmostEqual(run.minimum.gap_m, plan.minimum.gap_m, delta=.02)
                else:
                    self.assertLess(plan.minimum.gap_m, 0)
                    self.assertGreater(run.minimum.gap_m, 0)
