#!/usr/bin/env python3
import math
import unittest

import rospy
import rostest
from nav_msgs.msg import OccupancyGrid, Path


class PlannerTest(unittest.TestCase):
    def test_latched_metric_route_around_box(self):
        grid = rospy.wait_for_message('/training/map_static', OccupancyGrid, timeout=7)
        self.assertEqual(grid.info.width, 70)
        self.assertEqual(grid.info.height, 60)
        # ROS grid rows increase towards +Y.
        self.assertEqual(grid.data[30 * 70 + 35], 100)
        msg = rospy.wait_for_message('/training/path', Path, timeout=5)
        self.assertEqual(msg.header.frame_id, 'map')
        self.assertTrue(all(p.header.frame_id == 'map' for p in msg.poses))
        xy = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.assertEqual(xy[0], (0, 0))
        self.assertEqual(xy[-1], (3, 0))
        self.assertGreater(len(xy), 2)
        for (x0, y0), (x1, y1) in zip(xy, xy[1:]):
            for i in range(101):
                x, y = x0 + i*(x1-x0)/100, y0 + i*(y1-y0)/100
                self.assertGreaterEqual(math.hypot(max(1.2-x, x-1.8, 0),
                                                   max(-0.5-y, y-0.5, 0)), 0.4)


if __name__ == '__main__':
    rospy.init_node('check_planner')
    rostest.rosrun('training_planner_2d', 'planner', PlannerTest)
