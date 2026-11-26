"""Run the position-control exercise with feedback from a local PX4 SITL instance."""

import math

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from .bridge import Alignment, Flight, decode_state
from .common import TrainingBridge, run, seconds, velocity_command


def pose_sample(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
    if not math.isfinite(norm) or norm < 1e-6 or not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
        return None
    x, y, z, w = (value / norm for value in (q.x, q.y, q.z, q.w))
    return p.x, p.y, p.z, math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))


class Gateway:
    """The local cross-version gateway handles wire conversion and MAVROS service calls."""

    def __init__(self, node):
        self.node = node
        node.create_subscription(String, "/training/sitl/state",
                                 lambda msg: node.store("state", msg), 1)
        node.create_subscription(Odometry, "/training/sitl/local_odom",
                                 lambda msg: node.store("local", msg), qos_profile_sensor_data)
        self.velocity = node.create_publisher(TwistStamped, "/training/sitl/velocity", 1)
        self.requests = node.create_publisher(String, "/training/sitl/request", 1)

    def state(self, now):
        msg = self.node.fresh("state", now, 3.)
        return decode_state(msg.data) if msg else (None, False, False)

    def request(self, action):
        self.requests.publish(String(data=action))


class SitlBridge(TrainingBridge):
    def __init__(self):
        super().__init__("training_sitl_bridge")
        if not self.get_parameter("use_sim_time").value:
            raise ValueError("PX4 training bridge requires use_sim_time:=true and the simulator clock")
        transport = self.declare_parameter("transport", "mavros").value
        if transport == "gateway":
            self.link = Gateway(self)
        elif transport == "mavros":
            from .mavros_transport import Mavros
            self.link = Mavros(self)
        else:
            raise ValueError("transport must be gateway or mavros")
        self.odom_frame = self.declare_parameter("odom_frame", "camera_init").value
        odom_topic = self.declare_parameter("odom_topic", "/Odometry").value
        self.create_subscription(Odometry, odom_topic, lambda msg: self.store("lio", msg),
                                 qos_profile_sensor_data)
        self.flight = Flight()
        self.alignment = None
        self.last_request = (None, 0.)
        self.create_timer(.05, self.step)

    def poses_agree(self, now, initialize):
        lio, local = self.fresh("lio", now), self.fresh("local", now)
        if (not lio or not local or lio.header.frame_id != self.odom_frame
                or lio.child_frame_id != "body" or local.header.frame_id != "map"
                or abs(seconds(lio.header.stamp) - seconds(local.header.stamp)) > .35):
            return False
        map_pose, local_pose = pose_sample(lio), pose_sample(local)
        if map_pose is None or local_pose is None:
            return False
        if self.alignment is None and initialize:
            self.alignment = Alignment(map_pose, local_pose)
            self.get_logger().info(f"Map to local ENU yaw {self.alignment.yaw:.3f} rad, "
                                   f"translation {self.alignment.offset} m")
        return self.alignment is not None and self.alignment.agrees(map_pose, local_pose)

    def step(self):
        time = self.get_clock().now()
        now = time.nanoseconds * 1e-9
        mode, armed, grounded = self.link.state(now)
        aligned = self.poses_agree(now, bool(mode and grounded and not armed))
        velocity = velocity_command(self.fresh("cmd", now), self.map_frame)
        ready = bool(aligned and mode and velocity is not None
                     and self.link.velocity.get_subscription_count() > 0)
        state = self.fresh("tracker", now)
        tracker = state.data if state else ""
        previous = self.flight.phase
        action = self.flight.tick(now, ready, mode, armed, grounded, tracker)
        phase = self.flight.phase
        if phase not in ("SUCCEEDED", "FAILED") and mode != "AUTO.LAND":
            local = self.alignment.velocity(velocity) if phase == "ACTIVE" and ready else None
            self.link.velocity.publish(self.setpoint_message(time, local))
        if action:
            last_action, when = self.last_request
            if action != last_action or now - when >= 1.:
                self.link.request(action)
                self.last_request = (action, now)
        if previous != phase and phase in ("ABORT_LANDING", "FAILED"):
            ages = {key: round(now - stamp, 3) for key, (stamp, _) in self.samples.items()}
            self.get_logger().warn(f"Control stopped: mode={mode} armed={armed} grounded={grounded} "
                                   f"tracker={tracker} aligned={aligned} command_ok={velocity is not None} "
                                   f"sample ages in seconds={ages}")
        self.report(previous, phase)


def main(args=None):
    run(SitlBridge, args)
