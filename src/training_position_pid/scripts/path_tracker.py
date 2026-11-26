#!/usr/bin/env python3
"""Convert the latched training path and FAST-LIO odometry into map velocities."""
import threading

import rospy
from geometry_msgs.msg import Point, TwistStamped, Vector3
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String, Int32
from training_position_pid.msg import PidSample

from training_position_pid.tracker import Tracker, ZERO, body_to_map


class PathTracker:
    def __init__(self):
        self.map_frame = rospy.get_param("~map_frame", "map")
        self.odom_frame = rospy.get_param("~odom_frame", "camera_init")
        self.tracker = Tracker(**{key: rospy.get_param("~" + key)
                                  for key in ("height", "kp", "ki", "kd", "max_xy", "max_z",
                                              "tolerance") if rospy.has_param("~" + key)})
        self.feedback = (0., ZERO, ZERO)
        self.lock = threading.Lock()
        self.command = rospy.Publisher("/training/cmd_vel", TwistStamped, queue_size=1)
        self.status = rospy.Publisher("/training/tracker_status", String, queue_size=1, latch=True)
        self.index = rospy.Publisher("/training/waypoint_index", Int32, queue_size=1, latch=True)
        self.sample = rospy.Publisher("/training/pid_sample", PidSample, queue_size=5)
        rospy.Subscriber("/training/path", Path, self.path, queue_size=1)
        rospy.Subscriber(rospy.get_param("~odom_topic", "/Odometry"), Odometry, self.odom,
                         queue_size=1, tcp_nodelay=True)
        self.timer = rospy.Timer(rospy.Duration(.05), self.step)

    def path(self, msg):
        frames_ok = (msg.header.frame_id == self.map_frame and
                     all(p.header.frame_id in ("", self.map_frame) for p in msg.poses))
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses] if frames_ok else []
        with self.lock:
            self.tracker.set_path(points)

    def odom(self, msg):
        sample = (0., ZERO, ZERO)
        if msg.header.frame_id == self.odom_frame and msg.child_frame_id == "body":
            p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
            try:
                velocity = body_to_map((q.x, q.y, q.z, q.w), (v.x, v.y, v.z))
                sample = msg.header.stamp.to_sec(), (p.x, p.y, p.z), velocity
            except ValueError:
                pass
        with self.lock:
            self.feedback = sample

    def step(self, _event):
        with self.lock:
            now = rospy.Time.now()
            stamp, position, measured = self.feedback
            status, velocity = self.tracker.update(now.to_sec(), stamp, position, measured)
            index = self.tracker.index
            target, terms = self.tracker.target, self.tracker.terms
        cmd = TwistStamped()
        cmd.header.stamp, cmd.header.frame_id = now, self.map_frame
        cmd.twist.linear.x, cmd.twist.linear.y, cmd.twist.linear.z = velocity
        self.command.publish(cmd)
        self.index.publish(index)
        self.status.publish(status)
        sample = PidSample()
        sample.header = cmd.header
        sample.target, sample.position = Point(*target), Point(*position)
        sample.measured_velocity = Vector3(*measured)
        sample.p_term, sample.i_term, sample.d_term = (Vector3(*term) for term in terms)
        sample.command = cmd.twist.linear
        sample.waypoint_index, sample.status = index, status
        self.sample.publish(sample)


if __name__ == "__main__":
    rospy.init_node("training_position_pid")
    PathTracker()
    rospy.spin()
