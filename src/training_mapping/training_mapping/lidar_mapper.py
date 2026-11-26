"""Synchronize FAST-LIO odometry and body clouds and publish a live occupancy grid."""
from itertools import islice

import message_filters
import numpy as np
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from .grid import SurveyGrid


class LidarMapper(Node):
    def __init__(self):
        super().__init__('training_lidar_mapper')
        grid_defaults = {
            'width': 70, 'height': 60, 'resolution': 0.1, 'origin_x': -2.0, 'origin_y': -3.0,
            'ground_z': -0.15, 'min_height': 0.12, 'max_height': 2.0, 'min_range': 0.2,
            'max_range': 15.0, 'ray_origin': [0., 0., 0.],
        }
        self.grid = SurveyGrid(**{name: self.declare_parameter(name, value).value
                                  for name, value in grid_defaults.items()})
        self.odom_frame = self.declare_parameter('odom_frame', 'camera_init').value.lstrip('/')
        self.body_frame = self.declare_parameter('body_frame', 'body').value.lstrip('/')
        self.max_age = self.declare_parameter('max_age', 0.75).value
        self.stride = max(1, self.declare_parameter('stride', 1).value)
        self.last_stamp_ns = 0
        self.grid_msg = OccupancyGrid()
        self.grid_msg.header.frame_id = self.declare_parameter('map_frame', 'map').value
        info = self.grid_msg.info
        info.height, info.width = self.grid.cells.shape
        info.resolution = self.grid.resolution
        info.origin.position.x, info.origin.position.y = self.grid.origin_x, self.grid.origin_y
        info.origin.orientation.w = 1.0
        self.grid_pub = self.create_publisher(
            OccupancyGrid, '/training/map_live',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        odom = message_filters.Subscriber(self, Odometry, '/Odometry',
                                          qos_profile=qos_profile_sensor_data)
        cloud = message_filters.Subscriber(self, PointCloud2, '/cloud_registered_body',
                                           qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [odom, cloud], queue_size=12, slop=self.declare_parameter('sync_slop', 0.035).value)
        self.sync.registerCallback(self.update)

    def update(self, odom, cloud):
        if (odom.header.frame_id.lstrip('/') != self.odom_frame or
                odom.child_frame_id.lstrip('/') != self.body_frame or
                cloud.header.frame_id.lstrip('/') != self.body_frame):
            self.get_logger().warning('Unexpected odometry or cloud frame', throttle_duration_sec=3)
            return
        stamp = cloud.header.stamp
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9
        if stamp_ns <= self.last_stamp_ns or not -0.05 <= age <= self.max_age:
            return
        if not {'x', 'y', 'z'}.issubset(field.name for field in cloud.fields):
            self.get_logger().warning('LiDAR cloud needs x/y/z fields', throttle_duration_sec=3)
            return
        fields = ('x', 'y', 'z')
        points = point_cloud2.read_points(cloud, field_names=fields, skip_nans=True)
        if isinstance(points, np.ndarray) and points.dtype.names:
            body = np.column_stack([points[name].ravel()[::self.stride] for name in fields])
        else:
            body = list(islice(points, 0, None, self.stride))
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        if self.grid.update([p.x, p.y, p.z], [q.x, q.y, q.z, q.w], body):
            if self.last_stamp_ns == 0:
                self.grid_msg.info.map_load_time = stamp
            self.last_stamp_ns = stamp_ns
            self.grid_msg.header.stamp = stamp
            self.grid_msg.data = self.grid.cells.ravel().tolist()
            self.grid_pub.publish(self.grid_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LidarMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
