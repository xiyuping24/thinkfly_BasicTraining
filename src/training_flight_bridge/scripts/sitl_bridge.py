#!/usr/bin/env python3
"""Run a single position-control exercise through the local PX4/Gazebo simulator."""
import math
import threading

import rospy
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import ExtendedState, State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from training_flight_bridge.bridge import Alignment, Flight, local_sitl_url


def pose_sample(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
    if not math.isfinite(norm) or norm < 1e-6 or not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
        return None
    x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
    yaw = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return p.x, p.y, p.z, yaw


def fresh(now, stamp, limit):
    return stamp > 0 and 0 <= now - stamp <= limit


class SitlBridge:
    def __init__(self):
        if not (rospy.get_param("/use_sim_time", False) is True and
                local_sitl_url(rospy.get_param("/mavros/fcu_url", "")) and
                rospy.get_param("/mavros/setpoint_velocity/mav_frame", "LOCAL_NED") == "LOCAL_NED"):
            raise ValueError("training bridge requires simulated time, local UDP SITL and LOCAL_NED MAVROS velocity")
        self.map_frame = rospy.get_param("~map_frame", "map")
        self.odom_frame = rospy.get_param("~odom_frame", "camera_init")
        self.flight = Flight()
        self.alignment = None
        self.samples = {}
        self.lock = threading.Lock()
        self.worker = None
        self.last_request = (None, 0.)
        self.status = rospy.Publisher("/training/flight_status", String, queue_size=1, latch=True)
        self.setpoint = rospy.Publisher("/mavros/setpoint_velocity/cmd_vel", TwistStamped, queue_size=1)
        self.arm = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.set_mode = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        for key, topic, msg_type in (
            ("state", "/mavros/state", State),
            ("extended", "/mavros/extended_state", ExtendedState),
            ("local", "/mavros/local_position/odom", Odometry),
            ("lio", rospy.get_param("~odom_topic", "/Odometry"), Odometry),
            ("cmd", "/training/cmd_vel", TwistStamped),
            ("tracker", "/training/tracker_status", String),
        ):
            rospy.Subscriber(topic, msg_type, self.store, callback_args=key, queue_size=1,
                             tcp_nodelay=True)
        self.timer = rospy.Timer(rospy.Duration(.05), self.step)

    def store(self, msg, key):
        stamp = msg.header.stamp if hasattr(msg, "header") else rospy.Time.now()
        with self.lock:
            self.samples[key] = stamp.to_sec(), msg

    def request(self, action, now):
        if self.worker and self.worker.is_alive():
            return
        previous, when = self.last_request
        if previous == action and now - when < 1.:
            return
        self.last_request = action, now

        def call_service():
            try:
                accepted = (self.arm(True).success if action == "ARM"
                            else self.set_mode(custom_mode=action).mode_sent)
                if not accepted:
                    rospy.logwarn_throttle(3., "PX4 rejected request %s", action)
            except rospy.ServiceException as exc:
                rospy.logwarn_throttle(3., "MAVROS request %s failed: %s", action, exc)
        self.worker = threading.Thread(target=call_service, daemon=True)
        self.worker.start()

    def step(self, _event):
        with self.lock:
            samples = self.samples.copy()
        time = rospy.Time.now()
        now = time.to_sec()

        def get(key, limit=.6):
            stamp, msg = samples.get(key, (0., None))
            return msg if fresh(now, stamp, limit) else None

        state, extended = get("state", 3.), get("extended", 3.)
        mode = state.mode if state and state.connected else None
        armed = bool(state and state.armed)
        grounded = bool(extended and extended.landed_state == ExtendedState.LANDED_STATE_ON_GROUND)
        lio, local = get("lio"), get("local")
        aligned = False
        map_pose, local_pose = None, None
        if (lio and local and lio.header.frame_id == self.odom_frame and lio.child_frame_id == "body"
                and local.header.frame_id == "map"
                and abs((lio.header.stamp - local.header.stamp).to_sec()) <= .35):
            map_pose, local_pose = pose_sample(lio), pose_sample(local)
            if map_pose and local_pose:
                if self.alignment is None and mode and grounded and not armed:
                    self.alignment = Alignment(map_pose, local_pose)
                    rospy.loginfo("Map to local ENU yaw %.3f rad, translation %s m",
                                  self.alignment.yaw, self.alignment.offset)
                aligned = self.alignment is not None and self.alignment.agrees(map_pose, local_pose)

        cmd, tracker = get("cmd"), get("tracker")
        velocity = (0., 0., 0.)
        command_ok = bool(cmd and cmd.header.frame_id == self.map_frame)
        if command_ok:
            v = cmd.twist.linear
            velocity = (v.x, v.y, v.z)
            command_ok = all(math.isfinite(v) for v in velocity)
        ready = bool(aligned and command_ok and mode and self.setpoint.get_num_connections() > 0)
        previous = self.flight.phase
        action = self.flight.tick(now, ready, mode, armed, grounded, tracker.data if tracker else "")
        phase = self.flight.phase
        # The MAVROS LOCAL_NED plugin accepts ROS ENU vectors and handles NED conversion.
        if phase not in ("SUCCEEDED", "FAILED") and mode != "AUTO.LAND":
            msg = TwistStamped()
            msg.header.stamp, msg.header.frame_id = time, "map"
            if phase == "ACTIVE" and ready:
                v = msg.twist.linear
                v.x, v.y, v.z = self.alignment.velocity(velocity)
            self.setpoint.publish(msg)
        if action:
            self.request(action, now)
        if previous != phase:
            rospy.loginfo("Training flight %s -> %s (waypoint tracker %s)",
                          previous, phase, tracker.data if tracker else "unavailable")
            if phase in ("ABORT_LANDING", "FAILED"):
                errors = (self.alignment.errors(map_pose, local_pose)
                          if self.alignment and map_pose and local_pose else None)
                ages = {key: round(now - sample[0], 3) for key, sample in samples.items()}
                rospy.logwarn("Flight stopped: mode=%s armed=%s grounded=%s tracker=%s "
                              "ages_sec=%s map_pose=%s local_pose=%s alignment_error_m_rad=%s "
                              "aligned=%s command_ok=%s setpoint_subscribers=%d",
                              mode, armed, grounded, tracker.data if tracker else None, ages,
                              map_pose, local_pose, errors, aligned, command_ok,
                              self.setpoint.get_num_connections())
        self.status.publish(phase)


if __name__ == "__main__":
    rospy.init_node("training_flight_bridge")
    try:
        SitlBridge()
    except ValueError as exc:
        rospy.logfatal("%s", exc)
        raise SystemExit(1)
    rospy.spin()
