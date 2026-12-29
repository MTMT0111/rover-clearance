"""Analytic cases for both sides of the signed distance calculation."""

from math import cos, pi, sin, sqrt
import unittest

from rover_clearance.geometry import Pose, Size, signed_gap

ORIGIN = Pose(0, 0, 0)


class GeometryTests(unittest.TestCase):
    def test_lcosr_static_reference(self):
        a = Pose(1.2, .2, 0)
        self.assertAlmostEqual(signed_gap(a, Pose(1, -.5, 0)), .38)
        self.assertAlmostEqual(signed_gap(a, Pose(1.2, .5, 0)), -.02)
        self.assertAlmostEqual(signed_gap(a, Pose(1.2, 1, 0)), .48)

    def test_diagonal_gap_uses_euclidean_distance(self):
        self.assertAlmostEqual(signed_gap(ORIGIN, Pose(.45+.3, .32+.4, 0)), .5)

    def test_touching_edge_and_corner(self):
        for y in (0, .32):
            self.assertAlmostEqual(signed_gap(ORIGIN, Pose(-.45, y, 0)), 0)

    def test_containment_requires_full_translation_to_contact(self):
        self.assertAlmostEqual(signed_gap(ORIGIN, ORIGIN, Size(4, 3), Size(1, 1)), -2)

    def test_quarter_turn_changes_sign(self):
        self.assertAlmostEqual(signed_gap(ORIGIN, Pose(.4, 0, 0)), -.05)
        self.assertAlmostEqual(signed_gap(ORIGIN, Pose(.4, 0, pi/2)), .015)

    def test_rotated_square_corner_facing_an_edge(self):
        square = Size(2, 2)
        for x in (2.0, 1 + sqrt(2), 3.0):
            b = Pose(x, 0, pi/4)
            self.assertAlmostEqual(signed_gap(ORIGIN, b, square, square), x - 1 - sqrt(2))

    def test_symmetry_and_invariance_to_a_common_rigid_transform(self):
        def transform(p):
            c, s = cos(1.1), sin(1.1)
            return Pose(c*p.x - s*p.y + 4, s*p.x + c*p.y - 2, p.yaw + 1.1)

        a = Pose(.32, .24, .61)
        sa, sb = Size(.77, .38), Size(.31, .49)
        for b in (Pose(.26, .37, -.42), Pose(1.3, 2.7, -1.4)):
            d = signed_gap(a, b, sa, sb)
            self.assertAlmostEqual(d, signed_gap(b, a, sb, sa))
            self.assertAlmostEqual(d, signed_gap(transform(a), transform(b), sa, sb))

    def test_reject_impossible_sizes(self):
        for bad in (0, -1, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                Size(.3, bad)
