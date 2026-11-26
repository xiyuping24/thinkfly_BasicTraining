#!/usr/bin/env python3
"""Observe a running demo on its private ROS master. Timeouts use wall time."""
import argparse
import json
import math
import os
import sys
import time
from collections import Counter
from threading import Lock

os.environ.setdefault("ROS_MASTER_URI", "http://127.0.0.1:11461")
import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import State
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import String


class Audit:
    def __init__(self):
        self.lock = Lock()
        self.count = Counter()
        self.values = {}
        self.phases = []
        self.airborne = False
        self.goal_distance = math.inf
        self.max_height = 0.0
        self.min_box_gap = math.inf
        self.armed_seen = False
        self.subscribers = []

    def watch(self, name, msg_type, topic, extract):
        def callback(msg):
            with self.lock:
                self.count[name] += 1
                self.values[name] = extract(msg)
        self.subscribers.append(rospy.Subscriber(topic, msg_type, callback, queue_size=1))

    def truth(self, msg):
        if "iris" in msg.name:
            p = msg.pose[msg.name.index("iris")].position
            self.max_height = max(self.max_height, p.z)
            if p.z > 0.65:
                self.airborne = True
                self.goal_distance = min(self.goal_distance, math.hypot(p.x-3.0, p.y))
                gap = math.hypot(max(abs(p.x-1.5)-0.3, 0), max(abs(p.y)-0.5, 0))
                self.min_box_gap = min(self.min_box_gap, gap)
            return [round(v, 3) for v in (p.x, p.y, p.z)]

    def phase(self, msg):
        if not self.phases or self.phases[-1] != msg.data:
            self.phases.append(msg.data)
        return msg.data

    def fcu(self, msg):
        self.armed_seen |= msg.connected and msg.armed
        return [msg.connected, msg.armed, msg.mode]

    @staticmethod
    def mapped_box(grid):
        # Gazebo fixture's west face lies at x=1.2 m. Allow two grid cells
        # around the measured return and require evidence in the box's Y span.
        info = grid.info
        count = 0
        for i, occupancy in enumerate(grid.data):
            if occupancy < 65:
                continue
            x = info.origin.position.x + (i % info.width + .5)*info.resolution
            y = info.origin.position.y + (i // info.width + .5)*info.resolution
            if abs(x-1.2) < .2 and abs(y) <= .55:
                count += 1
        return count

    def start(self):
        def xyz(point):
            return [round(value, 3) for value in (point.x, point.y, point.z)]
        self.watch("truth", ModelStates, "/gazebo/model_states", self.truth)
        self.watch("imu", Imu, "/livox/imu", lambda m: m.header.stamp.to_sec())
        self.watch("scan", PointCloud2, "/scan_pc2", lambda m: m.width*m.height)
        self.watch("odom", Odometry, "/Odometry", lambda m: [m.header.frame_id, xyz(m.pose.pose.position)])
        self.watch("px4_odom", Odometry, "/mavros/local_position/odom", lambda m: xyz(m.pose.pose.position))
        self.watch("cmd", TwistStamped, "/training/cmd_vel", lambda m: xyz(m.twist.linear))
        self.watch("tracker", String, "/training/tracker_status", lambda m: m.data)
        self.watch("cloud", PointCloud2, "/cloud_registered_body", lambda m: [m.header.frame_id, m.width*m.height])
        self.watch("map", OccupancyGrid, "/training/map_live", self.mapped_box)
        self.watch("path", Path, "/training/path", lambda m: [m.header.frame_id, len(m.poses)])
        self.watch("fcu", State, "/mavros/state", self.fcu)
        self.watch("phase", String, "/training/flight_status", self.phase)

    def snapshot(self, flight):
        with self.lock:
            v = self.values.copy()
            last_pose = v.get("truth")
            landing_error = math.hypot(last_pose[0]-3, last_pose[1]) if last_pose else None
            sensor_ok = (self.count["odom"] >= 5 and self.count["imu"] >= 5 and
                         v.get("odom", [""])[0] == "camera_init" and v.get("scan", 0) > 0 and
                         v.get("cloud", ["", 0])[1] > 0 and v.get("map", 0) > 0 and
                         v.get("path", ["", 0])[1] >= 2 and v["path"][0] == "map" and
                         v.get("fcu", [False])[0] and v.get("truth") is not None)
            flight_ok = (self.armed_seen and self.airborne and self.goal_distance <= 0.35 and
                         self.min_box_gap > 0.34 and v.get("phase") == "SUCCEEDED" and
                         v.get("tracker") == "COMPLETE" and "ACTIVE" in self.phases and
                         landing_error is not None and landing_error <= .35 and last_pose[2] < .25 and
                         not v.get("fcu", [False, True])[1])
            evidence = dict(counts=dict(self.count), last=v, phases=self.phases[:],
                            max_world_z=round(self.max_height, 3),
                            final_xy_error=round(landing_error, 3) if landing_error is not None else None,
                            min_goal_distance=round(self.goal_distance, 3) if self.airborne else None,
                            min_box_gap=round(self.min_box_gap, 3) if self.airborne else None)
            return sensor_ok and (flight_ok or not flight), evidence


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--flight", action="store_true")
    parser.add_argument("--timeout", type=float, default=150)
    args = parser.parse_args()
    rospy.init_node("training_audit", anonymous=True)
    audit = Audit()
    audit.start()
    start = time.monotonic()
    quiet = start
    while not rospy.is_shutdown():
        ok, report = audit.snapshot(args.flight)
        now = time.monotonic()
        failed = args.flight and report["last"].get("phase") == "FAILED"
        if ok or failed or now-start >= args.timeout or now >= quiet:
            print(json.dumps(dict(passed=bool(ok), **report)), flush=True)
            quiet = now+3
        if ok or failed or now-start >= args.timeout:
            return 0 if ok else 1
        time.sleep(0.25)
    return 1


if __name__ == "__main__":
    sys.exit(main())
