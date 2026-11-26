"""Small controlled plant for the ROS 2 classroom. Position feedback is ideal."""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Bool, Header, String


class Classroom(Node):
    def __init__(self):
        super().__init__('classroom')
        self.p = [0.0]*3
        self.v = [0.0]*3
        self.target = [0.0]*3
        self.last = self.get_clock().now()
        self.received = None
        self.landing = False
        self.landed = False
        self.counter = 0
        self.odom = self.create_publisher(Odometry, '/Odometry', 10)
        self.cloud = self.create_publisher(PointCloud2, '/cloud_registered_body', 5)
        self.truth = self.create_publisher(Odometry, '/training/truth', 10)
        self.state = self.create_publisher(String, '/training/sim/state', 5)
        self.create_subscription(TwistStamped, '/training/sim/velocity', self.set_velocity, 10)
        self.create_subscription(Bool, '/training/sim/land', self.land, 10)
        self.create_timer(.025, self.step)

    def set_velocity(self, msg):
        v = msg.twist.linear
        if msg.header.frame_id == 'map' and all(math.isfinite(x) for x in (v.x, v.y, v.z)):
            self.target = [v.x, v.y, v.z]
            self.received = self.get_clock().now()

    def land(self, msg):
        self.landing |= msg.data

    def scan(self, stamp):
        # Horizontal rays intersect the four walls and a rectangular box.
        x, y, z = self.p
        segments = [(-2, -3, -2, 3), (5, -3, 5, 3), (-2, -3, 5, -3), (-2, 3, 5, 3),
                    (1.2, -.5, 1.2, .5), (1.8, -.5, 1.8, .5),
                    (1.2, -.5, 1.8, -.5), (1.2, .5, 1.8, .5)]
        points = []
        for i in range(180):
            a = math.radians(2*i)
            dx, dy = math.cos(a), math.sin(a)
            distances = []
            for x0, y0, x1, y1 in segments:
                if x0 == x1 and abs(dx) > 1e-8:
                    t = (x0-x)/dx
                    if t > .01 and y0 <= y+t*dy <= y1:
                        distances.append(t)
                elif y0 == y1 and abs(dy) > 1e-8:
                    t = (y0-y)/dy
                    if t > .01 and x0 <= x+t*dx <= x1:
                        distances.append(t)
            if distances:
                t = min(distances)
                points.append((dx*t, dy*t, .25))
        return create_cloud_xyz32(Header(stamp=stamp, frame_id='body'), points)

    def step(self):
        now = self.get_clock().now()
        dt = min(.1, max(0., (now-self.last).nanoseconds*1e-9))
        self.last = now
        target = self.target if self.received and (now-self.received).nanoseconds < 5e8 else [0., 0., 0.]
        if self.landing:
            target = [0., 0., -.5] if not self.landed else [0.]*3
        for i, u in enumerate(target):
            self.v[i] += min(1., dt/.18)*(u-self.v[i])
            self.p[i] += dt*self.v[i]
        if self.p[2] <= 0.:
            self.p[2] = self.v[2] = 0.
            self.landed |= self.landing
        stamp = now.to_msg()
        odom = Odometry(header=Header(stamp=stamp, frame_id='camera_init'), child_frame_id='body')
        p, v = odom.pose.pose.position, odom.twist.twist.linear
        p.x, p.y, p.z = self.p
        odom.pose.pose.orientation.w = 1.
        v.x, v.y, v.z = self.v
        self.odom.publish(odom)
        odom.header.frame_id = 'map'
        self.truth.publish(odom)
        self.state.publish(String(data='LANDED' if self.landed else 'AIRBORNE' if self.p[2] > .05 else 'READY'))
        if self.counter % 4 == 0:
            self.cloud.publish(self.scan(stamp))
        self.counter += 1


def main():
    rclpy.init()
    node = Classroom()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
