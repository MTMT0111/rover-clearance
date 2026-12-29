"""Offline scene and guidance checks. These kinematic tests do not emulate Gazebo."""

from math import cos, hypot, pi, sin
import unittest
from xml.etree import ElementTree as ET

from experiments.gazebo.control import Controller, GUARD, INSPECTION, MARGIN, ZERO, steer
from experiments.gazebo.scene import SPAWNS, world
from rover_clearance.geometry import Pose, signed_gap


class TestGazebo(unittest.TestCase):
    def test_physical_models_use_separate_topics_and_common_world(self):
        scene = ET.fromstring(world('fixture')).find('world')
        self.assertEqual(scene.find('physics').get('type'), 'ode')
        self.assertGreater(signed_gap(*SPAWNS.values()), .35)
        for robot, spawn in SPAWNS.items():
            rover = scene.find(f"model[@name='rover_{robot}']")
            self.assertEqual([float(v) for v in rover.findtext('pose').split()[:2]],
                             [spawn.x, spawn.y])
            size = rover.findtext("link[@name='body']/collision[@name='chassis']/geometry/box/size")
            self.assertEqual(size, '0.45 0.32 0.15')
            self.assertEqual(len(rover.findall("joint[@type='revolute']")), 2)
            drive = rover.find('plugin')
            self.assertEqual(drive.get('filename'), 'libgazebo_ros_diff_drive.so')
            self.assertEqual(drive.findtext('ros/namespace'), f'/fixture/{robot}')
            self.assertEqual(drive.findtext('odometry_frame'), 'world')
            self.assertEqual(drive.findtext('odometry_source'), '1')
            self.assertEqual(drive.findtext('update_rate'), '50')

    def test_reverse_and_wraparound(self):
        v, w = steer(Pose(0, 0, 0), Pose(-1, 0, 0), True)
        self.assertLess(v, 0)
        self.assertAlmostEqual(w, 0)
        self.assertEqual(steer(Pose(0, 0, -pi+.01), Pose(0, 0, pi-.01)), ZERO)

    def test_margin_stop_latches(self):
        ctl = Controller('direct')
        self.assertEqual(ctl.step(100, Pose(0, 0, 0), Pose(0, .4, 0)), (ZERO, ZERO))
        self.assertEqual(ctl.step(200, *SPAWNS.values()), (ZERO, ZERO))
        self.assertEqual(ctl.stop_ns, 100)
        self.assertEqual(ctl.phase, 'margin_stop')

    def test_guard_is_a_trigger_not_a_different_acceptance_threshold(self):
        self.assertEqual(MARGIN, .10)
        self.assertAlmostEqual(GUARD, .14)
        ctl = Controller('guarded')
        direct = Controller('direct')
        self.assertEqual(ctl.legs, direct.legs)
        a, b = Pose(0, 0, 0), Pose(0, .44, 0)  # 12 cm between body edges
        self.assertEqual(ctl.step(10, a, b), (ZERO, ZERO))
        self.assertEqual(ctl.phase, 'guard_stop')
        self.assertEqual(ctl.step(20, *SPAWNS.values()), (ZERO, ZERO))
        self.assertNotEqual(direct.step(10, a, b), (ZERO, ZERO))
        self.assertIsNone(direct.stop_ns)

    def test_ideal_drive_routes(self):
        def advance(p, command):
            v, w = command
            return Pose(p.x + .02*v*cos(p.yaw), p.y + .02*v*sin(p.yaw), p.yaw + .02*w)

        for route in ('direct', 'guarded', 'detour'):
            ctl = Controller(route)
            a, b = SPAWNS.values()
            minimum = signed_gap(a, b)
            for step in range(3000):
                ca, cb = ctl.step(step*20_000_000, a, b)
                a, b = advance(a, ca), advance(b, cb)
                minimum = min(minimum, signed_gap(a, b))
                if ctl.stop_ns is not None:
                    break
            self.assertGreater(a.x, 1.18)
            self.assertGreater(minimum, 0)
            if route == 'direct':
                self.assertEqual(ctl.phase, 'margin_stop')
                self.assertLessEqual(minimum, MARGIN)
            elif route == 'guarded':
                self.assertEqual(ctl.phase, 'guard_stop')
                self.assertGreater(minimum, MARGIN)
                self.assertLessEqual(minimum, GUARD)
                self.assertGreater(hypot(b.x-INSPECTION.x, b.y-INSPECTION.y), 1.)
            else:
                self.assertEqual(ctl.phase, 'arrived')
                self.assertGreater(minimum, .18)
                self.assertLess(hypot(b.x-INSPECTION.x, b.y-INSPECTION.y), .013)
