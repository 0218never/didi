import math
import unittest

from drone_swarm_sim.motion import (
    MAX_EASING_ACCELERATION, MAX_EASING_SPEED, duration_for_limits,
    eased_position, fleet_segment_separation, minimum_segment_separation,
)


class MotionTests(unittest.TestCase):
    def test_easing_endpoints_midpoint_and_bounds(self):
        a, b = (1, 3, 2), (4, 3, 2)
        self.assertEqual(eased_position(a, b, 0), a)
        self.assertEqual(eased_position(a, b, 1), b)
        self.assertEqual(eased_position(a, b, .5), (2.5, 3, 2))
        previous = 1
        for step in range(101):
            p = eased_position(a, b, step / 100)
            self.assertLessEqual(previous, p[0])
            self.assertLessEqual(p[0], 4)
            self.assertEqual(p[1:], (3, 2))
            previous = p[0]

    def test_rest_to_rest_turn_has_zero_velocity_and_acceleration(self):
        h = 1e-5
        corner = (1, 0, 0)
        left = eased_position((0, 0, 0), corner, 1 - h)
        right = eased_position(corner, (1, 1, 0), h)
        for p in (left, right):
            self.assertLess(math.dist(p, corner) / h, 1e-7)
            self.assertLess(math.dist(p, corner) / h**2, .002)
        self.assertEqual(eased_position(corner, corner, .3), corner)

    def test_corner_headon_and_altitude_separation(self):
        self.assertAlmostEqual(minimum_segment_separation(
            (0, 0, 0), (1, 0, 0), (1, 0, 0), (1, 1, 0)), math.sqrt(.5))
        self.assertEqual(minimum_segment_separation(
            (0, 0, 0), (1, 0, 0), (1, 0, 0), (0, 0, 0)), 0)
        self.assertEqual(minimum_segment_separation(
            (0, 0, 0), (1, 0, 0), (1, 0, 2), (0, 0, 2)), 2)

    def test_stationary_parallel_and_endpoint_minimum(self):
        self.assertEqual(minimum_segment_separation((0,), (0,), (3,), (3,)), 3)
        self.assertEqual(minimum_segment_separation((0,), (1,), (3,), (4,)), 3)
        self.assertEqual(minimum_segment_separation((0,), (1,), (3,), (2,)), 1)

    def test_fleet(self):
        self.assertEqual(fleet_segment_separation([], []), math.inf)
        self.assertEqual(fleet_segment_separation([(0,)], [(1,)]), math.inf)
        self.assertEqual(fleet_segment_separation(
            [(0,), (1,), (5,)], [(1,), (0,), (5,)]), 0)
        with self.assertRaises(ValueError):
            fleet_segment_separation([(0,)], [])

    def test_exact_duration_limits(self):
        self.assertEqual(duration_for_limits(0, 1, 1), 0)
        self.assertAlmostEqual(duration_for_limits(2, 1, 100), 3.75)
        self.assertAlmostEqual(duration_for_limits(2, 100, 1),
                               math.sqrt(2 * MAX_EASING_ACCELERATION))
        duration = duration_for_limits(7, 2, 3)
        self.assertLessEqual(MAX_EASING_SPEED * 7 / duration, 2)
        self.assertLessEqual(MAX_EASING_ACCELERATION * 7 / duration**2, 3)

    def test_bad_coordinates_and_time(self):
        for bad in (math.nan, math.inf, -math.inf, True, "0"):
            with self.assertRaises(ValueError):
                eased_position((bad,), (1,), .5)
            with self.assertRaises(ValueError):
                eased_position((0,), (1,), bad)
        for a, b in (((), ()), ((0,), (1, 2)), (None, (0,))):
            with self.assertRaises(ValueError):
                eased_position(a, b, .5)
        for u in (-.1, 1.1):
            with self.assertRaises(ValueError):
                eased_position((0,), (1,), u)
        with self.assertRaises(ValueError):
            minimum_segment_separation((0,), (1,), (0, 0), (1, 0))
        with self.assertRaises(ValueError):
            fleet_segment_separation([(math.nan,)], [(0,)])

    def test_bad_limits(self):
        for args in ((-1, 1, 1), (1, 0, 1), (1, 1, -1),
                     (math.nan, 1, 1), (1, math.inf, 1), (1, 1, True)):
            with self.assertRaises(ValueError):
                duration_for_limits(*args)


if __name__ == "__main__":
    unittest.main()
