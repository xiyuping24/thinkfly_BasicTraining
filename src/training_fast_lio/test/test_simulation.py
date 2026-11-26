import struct
import time
import unittest

import launch
import launch_testing
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
import pytest
import rclpy
from builtin_interfaces.msg import Time
from launch_ros.actions import SetRemap
from launch_ros.substitutions import FindPackageShare
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2, PointField


@pytest.mark.launch_test
def generate_test_description():
    names = ('/scan_pc2', '/livox/imu_stable', '/Odometry', '/cloud_registered_body',
             '/cloud_registered', '/tf')
    entry = PathJoinSubstitution([FindPackageShare('training_fast_lio'), 'launch',
                                  'fast_lio.launch.py'])
    scope = [SetRemap(src=name, dst='/lio_test' + name) for name in names]
    scope.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(entry)))
    return launch.LaunchDescription([GroupAction(scope), launch_testing.actions.ReadyToTest()])


def stamp(step):
    return Time(sec=step // 100, nanosec=(step % 100) * 10_000_000)


def cloud(step, x):
    # Three fixed planes, seen from a sensor moving along +X in the room.
    room = []
    for i in range(-9, 10):
        for j in range(-9, 10):
            a, b = i * 0.2, j * 0.2
            room.extend(((4 - x, a, b, 1.), (a - x, 3, b, 1.), (a - x, b, -2, 1.)))
    msg = PointCloud2()
    msg.header.stamp = stamp(step)
    msg.header.frame_id = 'lidar'
    msg.height, msg.width = 1, len(room)
    msg.fields = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
    msg.point_step, msg.row_step = 16, 16 * len(room)
    msg.is_dense = True
    msg.data = b''.join(struct.pack('<ffff', *p) for p in room)
    return msg


class TestSimulation(unittest.TestCase):
    def test_lidar_motion_and_body_cloud(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('test_lio_scene')
        self.addCleanup(node.destroy_node)
        lidar = node.create_publisher(PointCloud2, '/lio_test/scan_pc2', qos_profile_sensor_data)
        imu = node.create_publisher(Imu, '/lio_test/livox/imu_stable', qos_profile_sensor_data)
        odometry, clouds = [], []
        node.create_subscription(Odometry, '/lio_test/Odometry', odometry.append, 20)
        node.create_subscription(PointCloud2, '/lio_test/cloud_registered_body', clouds.append, 3)

        def spin_until(predicate, seconds):
            end = time.monotonic() + seconds
            while not predicate() and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.02)
            self.assertTrue(predicate())

        spin_until(lambda: lidar.get_subscription_count() and imu.get_subscription_count(), 15)
        for frame in range(51):
            for step in range(frame * 10 + 1, frame * 10 + 11):
                reading = Imu()
                reading.header.stamp = stamp(step)
                reading.linear_acceleration.z = 9.81
                imu.publish(reading)
            x = max(0, frame - 10) * 0.02
            lidar.publish(cloud(step, x))
            # Allow the two sensor streams to interleave as they do in the simulator.
            until = time.monotonic() + 0.04
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=0.01)

        spin_until(lambda: odometry and clouds and odometry[-1].header.stamp == stamp(510)
                   and clouds[-1].header.stamp == stamp(510), 10)
        last, body_cloud = odometry[-1], clouds[-1]
        self.assertEqual(last.header.frame_id, 'camera_init')
        self.assertEqual(last.child_frame_id, 'body')
        self.assertEqual(body_cloud.header.frame_id, 'body')
        self.assertGreater(len(odometry), 20)
        self.assertAlmostEqual(last.pose.pose.position.x, 0.8, delta=0.08)
        self.assertAlmostEqual(last.twist.twist.linear.x, 0.2, delta=0.06)
        self.assertAlmostEqual(last.pose.pose.position.z, -0.1, delta=0.05)
        z_offset = next(f.offset for f in body_cloud.fields if f.name == 'z')
        first_body_z = struct.unpack_from('<f', body_cloud.data, z_offset)[0]
        self.assertAlmostEqual(first_body_z, -1.7, delta=1e-4)
        print(f'FAST-LIO {len(odometry)} frames: x={last.pose.pose.position.x:.3f} m, '
              f'body vx={last.twist.twist.linear.x:.3f} m/s')
