#!/usr/bin/env python3
import math
import subprocess
import tempfile
import unittest
from pathlib import Path

import rospy
import rostest
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from PIL import Image
import yaml


class MappingTest(unittest.TestCase):
    def test_stamped_body_cloud_and_saved_grid(self):
        odom = rospy.Publisher('/Odometry', Odometry, queue_size=10)
        clouds = rospy.Publisher('/cloud_registered_body', PointCloud2, queue_size=10)
        deadline = rospy.Time.now() + rospy.Duration(7)
        while not (odom.get_num_connections() and clouds.get_num_connections()):
            self.assertLess(rospy.Time.now(), deadline, 'mapper did not subscribe')
            rospy.sleep(0.04)

        pose = Odometry(child_frame_id='body')
        pose.header.frame_id = 'camera_init'
        pose.pose.pose.position.x = 0.25
        pose.pose.pose.position.y = 0.25
        pose.pose.pose.position.z = 1.0
        pose.pose.pose.orientation.z = math.sqrt(0.5)
        pose.pose.pose.orientation.w = math.sqrt(0.5)
        # Stale pairs, unpaired scans and map-frame clouds must leave no evidence.
        for frame, age, offset in [('body', 2, 0), ('body', 0, -0.5), ('camera_init', 0, 0)]:
            pose.header.stamp = rospy.Time.now() - rospy.Duration(age)
            odom.publish(pose)
            stamp = pose.header.stamp + rospy.Duration(offset)
            clouds.publish(create_cloud_xyz32(Header(stamp=stamp, frame_id=frame), [(0, 1, 0)]))
            rospy.sleep(0.12)
        for _ in range(3):
            pose.header.stamp = rospy.Time.now()
            odom.publish(pose)
            clouds.publish(create_cloud_xyz32(Header(stamp=pose.header.stamp, frame_id='body'),
                                               [(1, 0, 0), (0, -1, -1.15), (0, 1, 4)]))
            rospy.sleep(0.08)
        msg = rospy.wait_for_message('/training/map_live', OccupancyGrid, timeout=4)
        self.assertEqual(msg.header.frame_id, 'map')
        self.assertEqual(msg.header.stamp, pose.header.stamp)

        def index(x, y):
            col = int((x - msg.info.origin.position.x) / msg.info.resolution)
            row = int((y - msg.info.origin.position.y) / msg.info.resolution)
            return row * msg.info.width + col

        self.assertEqual(msg.data[index(0.25, 1.25)], 100)
        self.assertEqual(msg.data[index(0.25, 0.75)], 0)
        self.assertEqual(msg.data[index(-0.75, 0.25)], -1)
        self.assertNotEqual(msg.data[index(1.25, 0.25)], 100)
        with tempfile.TemporaryDirectory() as tmp:
            prefix = str(Path(tmp) / 'survey')
            subprocess.run(['roslaunch', 'training_mapping', 'save_map.launch', 'prefix:=' + prefix],
                           check=True, timeout=12)
            meta = yaml.safe_load(Path(prefix + '.yaml').read_text())
            self.assertAlmostEqual(meta['resolution'], msg.info.resolution)
            with Image.open(Path(tmp) / meta['image']) as image:
                self.assertEqual(image.size, (msg.info.width, msg.info.height))
                i = index(0.25, 1.25)
                self.assertEqual(image.getpixel((i % msg.info.width,
                                                 msg.info.height - 1 - i // msg.info.width)), 0)


if __name__ == '__main__':
    rospy.init_node('check_mapping')
    rostest.rosrun('training_mapping', 'mapping', MappingTest)
