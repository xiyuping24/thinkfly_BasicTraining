"""Timestamp, frame and state-topic conventions for the native PX4 simulation bridge."""

import math

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


def seconds(stamp):
    return (stamp.sec * 1_000_000_000 + stamp.nanosec) * 1e-9


def velocity_command(msg, frame):
    if msg is None or msg.header.frame_id != frame:
        return None
    v = msg.twist.linear
    vector = (v.x, v.y, v.z)
    return vector if all(math.isfinite(component) for component in vector) else None


class TrainingBridge(Node):
    def __init__(self, name):
        super().__init__(name)
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.samples = {}
        self.retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, "/training/flight_status", self.retained)
        self.create_subscription(TwistStamped, "/training/cmd_vel",
                                 lambda msg: self.store("cmd", msg), 1)
        self.create_subscription(String, "/training/tracker_status",
                                 lambda msg: self.store("tracker", msg), self.retained)

    def store(self, key, msg):
        if hasattr(msg, "header"):
            stamp = seconds(msg.header.stamp)
        else:
            stamp = self.get_clock().now().nanoseconds * 1e-9
        self.samples[key] = (stamp, msg)

    def fresh(self, key, now, limit=.6):
        stamp, msg = self.samples.get(key, (0., None))
        return msg if stamp > 0 and 0 <= now - stamp <= limit else None

    def setpoint_message(self, time, velocity=None):
        msg = TwistStamped()
        msg.header.stamp, msg.header.frame_id = time.to_msg(), "map"
        if velocity is not None:
            msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = velocity
        return msg

    def report(self, previous, phase):
        if previous != phase:
            self.get_logger().info(f"Flight {previous} -> {phase}")
        self.status.publish(String(data=phase))


def run(node_type, args):
    rclpy.init(args=args)
    node = node_type()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
