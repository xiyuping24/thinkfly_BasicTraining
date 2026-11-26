#!/usr/bin/env python3
"""Open the FAST-LIO IMU stream after the Iris settles on the floor."""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class ImuStabilityGate(Node):
    def __init__(self):
        super().__init__('imu_stability_gate')
        self.stable_since = None
        self.previous_stamp = None
        self.is_open = False
        self.publisher = self.create_publisher(Imu, '/livox/imu_stable', 200)
        self.subscription = self.create_subscription(
            Imu, '/livox/imu', self.measure, qos_profile_sensor_data)

    def measure(self, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if self.previous_stamp is not None and stamp < self.previous_stamp:
            self.stable_since = None
            self.is_open = False
        self.previous_stamp = stamp
        if not self.is_open:
            acc = msg.linear_acceleration
            gyro = msg.angular_velocity
            if (abs(math.hypot(acc.x, acc.y, acc.z) - 9.80665) > 0.35 or
                    math.hypot(gyro.x, gyro.y, gyro.z) > 0.08):
                self.stable_since = None
                return
            if self.stable_since is None:
                self.stable_since = stamp
            if stamp - self.stable_since < 2_000_000_000:
                return
            self.is_open = True
            self.get_logger().info('Two seconds of stationary IMU data; publishing /livox/imu_stable')
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = ImuStabilityGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
