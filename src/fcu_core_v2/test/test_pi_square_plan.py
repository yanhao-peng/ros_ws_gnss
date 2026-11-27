#!/usr/bin/env python3
"""Offline geometric checks for the Pi square route."""

import importlib.util
import math
from pathlib import Path
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'pi_square_plan.py'
SPEC = importlib.util.spec_from_file_location('pi_square_plan', SCRIPT)
PLAN = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(PLAN)


class SquarePlanTest(unittest.TestCase):
    def test_default_square(self):
        points = PLAN.square_waypoints()
        self.assertEqual(points, [
            (0.0, 0.0, 1.0), (1.0, 0.0, 1.0),
            (1.0, 1.0, 1.0), (0.0, 1.0, 1.0),
            (0.0, 0.0, 1.0),
        ])
        self.assertEqual(len(points), 5)
        for start, end in zip(points, points[1:]):
            self.assertAlmostEqual(math.dist(start, end), 1.0)

    def test_rotated_square_preserves_lengths_and_closes(self):
        points = PLAN.square_waypoints(1.0, 1.0, 37.0)
        for start, end in zip(points, points[1:]):
            self.assertAlmostEqual(math.dist(start, end), 1.0)
        self.assertEqual(points[0], points[-1])

    def test_four_meter_square_uses_current_origin(self):
        points = PLAN.square_waypoints(4.0, 1.0, 0.0, 28.2, 5.9)
        self.assertEqual(points, [
            (28.2, 5.9, 1.0), (32.2, 5.9, 1.0),
            (32.2, 9.9, 1.0), (28.2, 9.9, 1.0),
            (28.2, 5.9, 1.0),
        ])
        for start, end in zip(points, points[1:]):
            self.assertAlmostEqual(math.dist(start, end), 4.0)

    def test_rejects_invalid_values(self):
        for values in [(0, 1, 0), (1, -1, 0), (1, 1, math.nan),
                       (1, 1, 0, math.inf, 0)]:
            with self.subTest(values=values), self.assertRaises(ValueError):
                PLAN.square_waypoints(*values)

    def test_five_meter_experiment_closes_at_translated_origin(self):
        points = PLAN.square_waypoints(5., 1.1, 0., 3., -2.)
        self.assertEqual(points, [(3., -2., 1.1), (8., -2., 1.1),
                                  (8., 3., 1.1), (3., 3., 1.1), (3., -2., 1.1)])
        self.assertAlmostEqual(max(math.dist(p[:2], points[0][:2]) for p in points),
                               math.sqrt(50.))
        for start, end in zip(points, points[1:]):
            self.assertAlmostEqual(math.dist(start, end), 5.)

    def test_route_advances_only_after_each_corner_dwell(self):
        route = PLAN.square_waypoints(4.0)
        tracker = PLAN.SquareRouteTracker(route)
        self.assertEqual(tracker.observe(0, 0, 0, 1)['next_index'], 1)
        self.assertEqual(tracker.observe(1, 4, 0, 1)['next_index'], 1)
        self.assertEqual(tracker.observe(2, 3, 0, 1)['next_index'], 1)
        self.assertEqual(tracker.observe(3, 4, 0, 1)['next_index'], 1)
        self.assertEqual(tracker.observe(5, 4, 0, 1)['next_index'], 2)
        self.assertEqual(tracker.observe(6, 4, 4, 1)['next_index'], 2)
        self.assertEqual(tracker.observe(8, 4, 4, 1)['next_index'], 3)
        self.assertEqual(tracker.observe(9, 0, 4, 1)['next_index'], 3)
        self.assertEqual(tracker.observe(11, 0, 4, 1)['next_index'], 4)
        self.assertEqual(tracker.observe(12, 0, 0, 1)['next_index'], 4)
        self.assertEqual(tracker.observe(14, 0, 0, 1)['stage'], 'complete')

    def test_route_aborts_on_altitude_boundary_and_timeout(self):
        route = PLAN.square_waypoints(4.0)
        for point, reason in [((0, 0, 2), 'altitude'),
                              ((7, 0, 1), 'boundary')]:
            with self.subTest(point=point), self.assertRaisesRegex(
                    PLAN.RouteAbort, reason):
                PLAN.SquareRouteTracker(route).observe(0, *point)
        tracker = PLAN.SquareRouteTracker(route)
        tracker.observe(0, 0, 0, 1)
        with self.assertRaisesRegex(PLAN.RouteAbort, 'timeout'):
            tracker.observe(21, 0, 0, 1)


if __name__ == '__main__':
    unittest.main()
