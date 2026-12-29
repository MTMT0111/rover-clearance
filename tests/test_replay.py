"""Timing, sampling limits and user-facing exit codes with the standard library."""

import json
from math import pi, radians
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree

from rover_clearance.geometry import Pose
from rover_clearance.plot import render
from rover_clearance.replay import NS, Settings, at, replay

ROOT = Path(__file__).resolve().parents[1]
DIRECT = ROOT / 'examples/direct.csv'
DETOUR = ROOT / 'examples/detour.csv'
HEADER = 'time_s,rover,x_m,y_m,yaw_rad\n'
CROSSING = '0,A,0,0,0\n1,A,0,0,0\n0,B,-1,0,0\n1,B,1,0,0\n'


class ReplayTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / 'A&B.csv'

    def write(self, rows):
        self.path.write_text(HEADER + rows, encoding='utf-8')
        return self.path

    def test_defaults_and_time_of_first_minimum(self):
        direct, detour = replay(DIRECT), replay(DETOUR)
        self.assertTrue(direct.failed)
        self.assertFalse(detour.failed)
        self.assertEqual(len(direct.frames), 281)
        self.assertEqual(len(detour.frames), 381)
        self.assertEqual(direct.minimum.time_s, 6.45)
        self.assertAlmostEqual(direct.minimum.gap_m, -.298441496795)
        self.assertEqual(detour.minimum.time_s, 6.7)
        self.assertEqual(detour.minimum.gap_m, .215)
        self.assertEqual(direct.summary()['first_violation_s'], 4.65)
        for run in (direct, detour):
            self.assertEqual(run.frames[0].gap_m, .38)
            self.assertEqual(run.frames[-1].gap_m, .48)

    def test_async_knots_retained_and_both_rovers_move(self):
        rows = '0,A,0,0,0\n0.25,A,0.5,0,0\n1,A,2,0,0\n0,B,2,0,0\n0.5,B,1,0,0\n1,B,0,0,0\n'
        run = replay(self.write(rows), Settings(step_ns=NS))
        self.assertEqual([f.time_s for f in run.frames], [0, .25, .5, 1])
        self.assertEqual(run.minimum.time_s, .5)
        self.assertEqual(run.minimum.gap_m, -.32)

    def test_wraparound_and_half_turn(self):
        track = {0: Pose(0, 0, radians(179)), 2: Pose(0, 0, radians(-179))}
        self.assertAlmostEqual(at(track, [0, 2], 1).yaw, pi)
        track = {0: Pose(0, 0, 0), 2: Pose(0, 0, pi)}
        self.assertAlmostEqual(at(track, [0, 2], 1).yaw, -pi/2)
        with self.assertRaisesRegex(ValueError, 'extrapolate'):
            at(track, [0, 2], 3)

    def test_subsecond_timestamps_at_epoch_scale(self):
        rows = ''.join(f'1711111111.00000000{i},{r},0,0,0\n' for i in (1, 4) for r in 'AB')
        run = replay(self.write(rows), Settings(step_ns=2))
        self.assertEqual(run.start_ns, 1711111111000000001)
        self.assertEqual([f.time_s for f in run.frames], [0, 1e-9, 3e-9])

    def test_coarse_sampling_can_miss_an_overlap(self):
        self.write(CROSSING)
        self.assertFalse(replay(self.path, Settings(step_ns=NS)).failed)
        self.assertTrue(replay(self.path).failed)

    def test_different_spans_need_explicit_trim(self):
        self.write(CROSSING.replace('0,B', '0.2,B').replace('1,B', '0.8,B'))
        with self.assertRaisesRegex(ValueError, '--trim'):
            replay(self.path)
        run = replay(self.path, Settings(trim=True))
        self.assertTrue(run.trimmed)
        self.assertEqual(run.start_ns, 200_000_000)
        self.assertEqual(run.minimum.time_s, .3)
        self.assertEqual(run.frames[-1].time_s, .6)

    def test_no_common_interval_even_with_trim(self):
        self.write(CROSSING.replace('1,B', '2,B').replace('0,B', '1,B'))
        with self.assertRaisesRegex(ValueError, 'shared interval'):
            replay(self.path, Settings(trim=True))

    def test_bad_rows_and_gaps_are_invalid(self):
        for bad in ('1,B,1,0,NaN', '1,C,0,0,0', '1,B,inf,0,0', '0,B,0,0,0',
                    '1.1,B,0,0,0', '1,B,0', 'NaN,B,1,1,0', '1.0000000001,B,1,1,0'):
            with self.subTest(row=bad), self.assertRaisesRegex(ValueError, 'line 5'):
                replay(self.write(CROSSING.replace('1,B,1,0,0', bad)))
        with self.assertRaisesRegex(ValueError, 'samples'):
            replay(self.write(CROSSING), Settings(step_ns=1))

    def test_contact_and_margin_equality_fail(self):
        self.write(CROSSING.replace('-1,0,0', '.45,0,0'))
        self.assertTrue(replay(self.path).failed)
        self.assertTrue(replay(DETOUR, Settings(margin_m=.215)).failed)
        self.assertFalse(replay(DETOUR, Settings(margin_m=.214)).failed)

    def test_svg_matches_scored_frames_and_escapes_filename(self):
        actual = render([replay(DIRECT), replay(DETOUR)])
        self.assertEqual(actual, (ROOT / 'docs/comparison.svg').read_text(encoding='utf-8'))
        tree = ElementTree.fromstring(render([replay(self.write(CROSSING))]))
        self.assertIn('A&B', ''.join(tree.itertext()))

    def test_cli_codes_and_no_input_overwrite(self):
        def cli(*args):
            result = subprocess.run([sys.executable, '-m', 'rover_clearance', '--json', *args],
                                    cwd=ROOT, text=True, capture_output=True)
            payload = json.loads(result.stdout)
            return result.returncode, payload['status']

        self.assertEqual(cli(DETOUR), (0, 'pass'))
        self.assertEqual(cli(DIRECT, DETOUR), (1, 'fail'))
        self.assertEqual(cli(DETOUR, '--step', '0'), (2, 'invalid'))
        self.assertEqual(cli(DETOUR, '--margin', 'nan'), (2, 'invalid'))
        self.assertEqual(cli(self.write(CROSSING), '--svg', self.path), (2, 'invalid'))
        self.assertEqual(self.path.read_text(encoding='utf-8'), HEADER + CROSSING)
        output = self.path.with_suffix('.svg')
        output.write_bytes(b'previous report')
        self.assertEqual(cli(DETOUR, '--svg', output), (2, 'invalid'))
        self.assertEqual(output.read_bytes(), b'previous report')
