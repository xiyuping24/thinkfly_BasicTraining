import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from training_position_pid.tracker import Tracker, body_to_map


class TrackerTests(unittest.TestCase):
    def test_diagnostics_show_damping_and_unsaturated_terms(self):
        tracker = Tracker()
        tracker.set_path([(0., 0.)])
        tracker.update(2., 2., (0., 0., 3.), (1., 0., 0.))
        self.assertEqual(tracker.target, (0., 0., 4.2))
        self.assertAlmostEqual(tracker.terms[0][2], 1.44)
        self.assertAlmostEqual(tracker.terms[2][0], -.3)
        tracker.update(3., 2., (0., 0., 3.), (1., 0., 0.))
        self.assertTrue(all(v == 0 for term in tracker.terms for v in term))

    def test_body_twist_rotates_into_fixed_frame(self):
        half = math.sqrt(0.5)
        for actual, expected in zip(body_to_map((0, 0, half, half), (1, 0, 0)), (0, 1, 0)):
            self.assertAlmostEqual(actual, expected)
        with self.assertRaises(ValueError):
            body_to_map((0, 0, 0, 0), (1, 0, 0))

    def test_step_response_climbs_before_traversal_and_settles(self):
        tracker = Tracker(height=1.2)
        tracker.set_path([(2, 0), (2, 1)])
        position = [0., 0., 4.]
        velocity = [0., 0., 0.]
        min_height_while_moving = 100.
        for step in range(1800):
            now = 1.0 + step * 0.05
            status, command = tracker.update(now, now, position, velocity)
            self.assertLessEqual(math.hypot(*command[:2]), 0.8 + 1e-9)
            if abs(command[0]) > 0.03:
                min_height_while_moving = min(min_height_while_moving, position[2])
            for axis in range(3):
                velocity[axis] += 0.25 * (command[axis] - velocity[axis])
                position[axis] += velocity[axis] * 0.05
            if status == "COMPLETE":
                break
        self.assertEqual(status, "COMPLETE")
        self.assertGreater(min_height_while_moving, 5.0)
        self.assertLess(math.dist(position, (2, 1, 5.2)), 0.20)
        self.assertEqual(command, (0., 0., 0.))

    def test_expired_feedback_and_withdrawn_path_stop_motion(self):
        tracker = Tracker()
        tracker.set_path([(2, 0)])
        pos = (0, 0, 0)
        self.assertGreater(tracker.update(2, 2, pos, pos)[1][2], 0.)
        self.assertEqual(tracker.update(3, 2, pos, pos), ("WAITING_ODOM", pos))
        self.assertEqual(tracker.update(3, 4, pos, pos), ("WAITING_ODOM", pos))
        tracker.set_path([])
        self.assertEqual(tracker.update(4, 4, pos, pos), ("WAITING_PATH", pos))


if __name__ == "__main__":
    unittest.main()
