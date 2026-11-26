"""Translate ROS 2 paths and body-frame odometry into fixed-frame PID commands."""

import rclpy
from geometry_msgs.msg import Point, TwistStamped, Vector3
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Int32, String
from training_interfaces.msg import PidSample

from .tracker import Tracker, ZERO, body_to_map


def xyz(message_type, components):
    x, y, z = components
    return message_type(x=x, y=y, z=z)


class PathTracker(Node):
    def __init__(self):
        super().__init__("training_position_pid")
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.odom_frame = self.declare_parameter("odom_frame", "camera_init").value
        odom_topic = self.declare_parameter("odom_topic", "/Odometry").value
        defaults = Tracker()
        settings = {}
        for key in ("height", "kp", "ki", "kd", "max_xy", "max_z", "tolerance"):
            default = getattr(defaults, key)
            if isinstance(default, tuple):
                default = list(default)
            settings[key] = self.declare_parameter(key, default).value
        self.tracker = Tracker(**settings)
        self.feedback = (0., ZERO, ZERO)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.command = self.create_publisher(TwistStamped, "/training/cmd_vel", 1)
        self.status = self.create_publisher(String, "/training/tracker_status", retained)
        self.index = self.create_publisher(Int32, "/training/waypoint_index", retained)
        self.sample = self.create_publisher(PidSample, "/training/pid_sample", 5)
        self.create_subscription(Path, "/training/path", self.path, retained)
        self.create_subscription(Odometry, odom_topic, self.odom, qos_profile_sensor_data)
        self.create_timer(.05, self.step)

    def path(self, msg):
        valid = (msg.header.frame_id == self.map_frame and
                 all(p.header.frame_id in ("", self.map_frame) for p in msg.poses))
        self.tracker.set_path([(p.pose.position.x, p.pose.position.y) for p in msg.poses]
                              if valid else [])

    def odom(self, msg):
        self.feedback = (0., ZERO, ZERO)
        if msg.header.frame_id != self.odom_frame or msg.child_frame_id != "body":
            return
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
        try:
            measured = body_to_map((q.x, q.y, q.z, q.w), (v.x, v.y, v.z))
        except ValueError:
            return
        stamp = msg.header.stamp
        self.feedback = ((stamp.sec * 1_000_000_000 + stamp.nanosec) * 1e-9, (p.x, p.y, p.z), measured)

    def step(self):
        now = self.get_clock().now()
        stamp, position, measured = self.feedback
        status, velocity = self.tracker.update(now.nanoseconds * 1e-9, stamp, position, measured)
        cmd = TwistStamped()
        cmd.header.stamp, cmd.header.frame_id = now.to_msg(), self.map_frame
        cmd.twist.linear = xyz(Vector3, velocity)
        self.command.publish(cmd)
        self.index.publish(Int32(data=self.tracker.index))
        self.status.publish(String(data=status))
        sample = PidSample()
        sample.header = cmd.header
        sample.target = xyz(Point, self.tracker.target)
        sample.position = xyz(Point, position)
        sample.measured_velocity = xyz(Vector3, measured)
        sample.p_term, sample.i_term, sample.d_term = (xyz(Vector3, term) for term in self.tracker.terms)
        sample.command = cmd.twist.linear
        sample.waypoint_index, sample.status = self.tracker.index, status
        self.sample.publish(sample)


def main(args=None):
    rclpy.init(args=args)
    node = PathTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
