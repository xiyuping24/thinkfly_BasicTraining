#!/usr/bin/env python3
"""Project synchronized FAST-LIO scans into a static 2-D occupancy grid."""
import itertools
import math

import message_filters
import numpy as np
import rospy
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import read_points
from tf.transformations import quaternion_matrix


def raster_line(x, y, end_x, end_y):
    """Bresenham traversal from radar_exploration/occupancy_grid.py."""
    dx, dy = abs(end_x - x), -abs(end_y - y)
    sx, sy = (1 if x < end_x else -1), (1 if y < end_y else -1)
    error = dx + dy
    while True:
        yield x, y
        if (x, y) == (end_x, end_y):
            return
        twice = 2 * error
        if twice >= dy:
            error += dy
            x += sx
        if twice <= dx:
            error += dx
            y += sy


class LidarMapper:
    def __init__(self):
        self.odom_frame = rospy.get_param('~odom_frame', 'camera_init').lstrip('/')
        self.body_frame = rospy.get_param('~body_frame', 'body').lstrip('/')
        self.ground = rospy.get_param('~ground_z', -0.15)
        self.min_height = rospy.get_param('~min_height', 0.12)
        self.max_height = rospy.get_param('~max_height', 2.0)
        self.min_range = rospy.get_param('~min_range', 0.2)
        self.max_range = rospy.get_param('~max_range', 15.0)
        self.ray_origin = np.asarray(rospy.get_param('~ray_origin', [0, 0, 0]), dtype=float)
        self.stride = max(1, int(rospy.get_param('~stride', 1)))
        self.max_age = rospy.get_param('~max_age', 0.75)
        self.map = OccupancyGrid()
        self.map.header.frame_id = rospy.get_param('~map_frame', 'map')
        info = self.map.info
        info.width, info.height = rospy.get_param('~width', 70), rospy.get_param('~height', 60)
        info.resolution = rospy.get_param('~resolution', 0.1)
        info.origin.position.x = rospy.get_param('~origin_x', -2.0)
        info.origin.position.y = rospy.get_param('~origin_y', -3.0)
        info.origin.orientation.w = 1.0
        self.cells = np.full((info.height, info.width), -1, dtype=np.int8)
        self.pub = rospy.Publisher('/training/map_live', OccupancyGrid, queue_size=1, latch=True)
        odom = message_filters.Subscriber('odom', Odometry, queue_size=20)
        cloud = message_filters.Subscriber('cloud', PointCloud2, queue_size=3, buff_size=2**24)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [odom, cloud], queue_size=12, slop=rospy.get_param('~sync_slop', 0.035))
        self.sync.registerCallback(self.update)

    def cell(self, x, y):
        info = self.map.info
        return (math.floor((x - info.origin.position.x) / info.resolution + 1e-9),
                math.floor((y - info.origin.position.y) / info.resolution + 1e-9))

    def inside(self, x, y):
        return 0 <= x < self.map.info.width and 0 <= y < self.map.info.height

    def update(self, odom, cloud):
        if (odom.header.frame_id.lstrip('/') != self.odom_frame or
                odom.child_frame_id.lstrip('/') != self.body_frame or
                cloud.header.frame_id.lstrip('/') != self.body_frame):
            rospy.logwarn_throttle(3, 'Expected %s -> %s odometry and a %s cloud',
                                   self.odom_frame, self.body_frame, self.body_frame)
            return
        stamp = cloud.header.stamp
        age = (rospy.Time.now() - stamp).to_sec()
        if stamp.is_zero() or not -0.05 <= age <= self.max_age or stamp <= self.map.header.stamp:
            return
        pose = odom.pose.pose
        pos, rot = pose.position, pose.orientation
        position = np.array([pos.x, pos.y, pos.z])
        q = np.array([rot.x, rot.y, rot.z, rot.w])
        if not np.isfinite(np.r_[position, q]).all() or np.linalg.norm(q) < 1e-6:
            return
        rotation = quaternion_matrix(q)[:3, :3]
        origin = position + rotation @ self.ray_origin
        start = self.cell(*origin[:2])
        if not self.inside(*start):
            rospy.logwarn_throttle(3, 'LiDAR origin outside training map')
            return
        if not {'x', 'y', 'z'}.issubset(field.name for field in cloud.fields):
            rospy.logwarn_throttle(3, 'LiDAR cloud needs x/y/z fields')
            return
        points = read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=True)
        body = np.asarray(list(itertools.islice(points, 0, None, self.stride))).reshape(-1, 3)
        body = body[np.isfinite(body).all(axis=1)]
        distances = np.linalg.norm(body - self.ray_origin, axis=1)
        body = body[(distances >= self.min_range) & (distances <= self.max_range)]
        world = body @ rotation.T + position
        height = world[:, 2] - self.ground
        hits = world[(height >= self.min_height) & (height <= self.max_height)]
        floor = world[(height >= -0.08) & (height < self.min_height)]
        # Count each XY endpoint once per scan. A floor return observes only
        # its endpoint. A 3-D ray above a low box can pass over its footprint.
        floor_cells = {self.cell(x, y) for x, y in floor[:, :2]}
        hit_cells = {self.cell(x, y) for x, y in hits[:, :2]}
        for x, y in floor_cells:
            if self.inside(x, y) and self.cells[y, x] < 0:
                self.cells[y, x] = 0
        for x, y in hit_cells:
            if self.inside(x, y):
                self.cells[y, x] = 100
        for end in hit_cells:
            for x, y in raster_line(*start, *end):
                if not self.inside(x, y) or self.cells[y, x] == 100:
                    break
                self.cells[y, x] = 0
        if not hit_cells and not floor_cells:
            return
        if self.map.info.map_load_time.is_zero():
            self.map.info.map_load_time = stamp
        self.map.header.stamp = stamp
        self.map.data = self.cells.ravel().tolist()
        self.pub.publish(self.map)


if __name__ == '__main__':
    rospy.init_node('training_lidar_mapper')
    LidarMapper()
    rospy.spin()
