#!/usr/bin/env python3
"""Delay FAST-LIO IMU input until the simulated vehicle has settled.

PX4/Gazebo spawns the aircraft above the ground.  Starting FAST-LIO while the
model is falling or bouncing makes its short IMU initialization window treat
the impact acceleration as gravity.  This node opens a one-way gate only after
the IMU has remained stationary for a continuous interval; after opening it
does not filter or alter messages.
"""

import math

import rospy
from sensor_msgs.msg import Imu


class ImuStabilityGate:
    def __init__(self) -> None:
        self.input_topic = rospy.get_param("~input", "/livox/imu")
        self.output_topic = rospy.get_param("~output", "/livox/imu_stable")
        self.stable_duration = float(rospy.get_param("~stable_duration", 2.0))
        self.gravity = float(rospy.get_param("~gravity", 9.81))
        self.acc_tolerance = float(rospy.get_param("~acc_tolerance", 0.35))
        self.gyro_tolerance = float(rospy.get_param("~gyro_tolerance", 0.08))
        self.stable_since = None
        self.open = False

        self.publisher = rospy.Publisher(self.output_topic, Imu, queue_size=200)
        rospy.Subscriber(self.input_topic, Imu, self._callback, queue_size=200)
        rospy.loginfo(
            "[imu_gate] waiting for %.1fs stable IMU on %s before publishing %s",
            self.stable_duration, self.input_topic, self.output_topic)

    def _callback(self, msg: Imu) -> None:
        if self.open:
            self.publisher.publish(msg)
            return

        acc = msg.linear_acceleration
        gyro = msg.angular_velocity
        acc_norm = math.sqrt(acc.x * acc.x + acc.y * acc.y + acc.z * acc.z)
        gyro_norm = math.sqrt(gyro.x * gyro.x + gyro.y * gyro.y + gyro.z * gyro.z)
        stamp = msg.header.stamp
        if stamp.is_zero():
            stamp = rospy.Time.now()

        stable = (abs(acc_norm - self.gravity) <= self.acc_tolerance and
                  gyro_norm <= self.gyro_tolerance)
        if not stable:
            self.stable_since = None
            rospy.logwarn_throttle(
                2.0, "[imu_gate] vehicle not settled (|a|=%.3f, |w|=%.3f)",
                acc_norm, gyro_norm)
            return

        if self.stable_since is None or stamp < self.stable_since:
            self.stable_since = stamp
            return
        if (stamp - self.stable_since).to_sec() < self.stable_duration:
            return

        self.open = True
        rospy.loginfo(
            "[imu_gate] stable window complete; FAST-LIO IMU stream enabled "
            "(|a|=%.3f, |w|=%.3f)", acc_norm, gyro_norm)
        self.publisher.publish(msg)


if __name__ == "__main__":
    rospy.init_node("imu_stability_gate")
    ImuStabilityGate()
    rospy.spin()
