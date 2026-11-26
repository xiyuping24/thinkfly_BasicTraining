#!/usr/bin/env python3
import sys
import unittest
from pathlib import Path

from nav_msgs.msg import OccupancyGrid

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from static_planner import plan


def grid(rows):
    msg = OccupancyGrid()
    msg.info.width = len(rows[0])
    msg.info.height = len(rows)
    msg.info.resolution = 1.0
    msg.info.origin.orientation.w = 1.0
    msg.data = [value for row in rows for value in row]
    return msg


class StaticPlannerTest(unittest.TestCase):
    def test_sealed_wall_has_no_route(self):
        for barrier in (100, -1):
            with self.subTest(barrier=barrier):
                msg = grid([[0, barrier, 0], [0, barrier, 0], [0, barrier, 0]])
                with self.assertRaisesRegex(ValueError, 'No connected free route'):
                    plan(msg, (0.5, 1.5), (2.5, 1.5), 0)

    def test_closed_diagonal_corner_has_no_route(self):
        with self.assertRaisesRegex(ValueError, 'No connected free route'):
            plan(grid([[0, 100], [100, 0]]), (0.5, 0.5), (1.5, 1.5), 0)

    def test_open_diagonal_returns_straight_route(self):
        points = plan(grid([[0, 0], [0, 0]]), (0.5, 0.5), (1.5, 1.5), 0)
        self.assertEqual(points, [(0.5, 0.5), (1.5, 1.5)])

    def test_noncentral_endpoints_are_preserved(self):
        points = plan(grid([[0, 0, 0]]), (0.12, 0.73), (2.74, 0.11), 0)
        self.assertEqual(points[0], (0.12, 0.73))
        self.assertEqual(points[-1], (2.74, 0.11))

    def test_inflation_closes_narrow_corridor(self):
        msg = grid([[0]*7, [0, 0, 0, 100, 0, 0, 0], [0]*7,
                    [0, 0, 0, 100, 0, 0, 0], [0]*7])
        start, goal = (1.5, 2.5), (5.5, 2.5)
        self.assertEqual(plan(msg, start, goal, 0), [start, goal])
        with self.assertRaisesRegex(ValueError, 'No connected free route'):
            plan(msg, start, goal, 1.0)


if __name__ == '__main__':
    unittest.main()
