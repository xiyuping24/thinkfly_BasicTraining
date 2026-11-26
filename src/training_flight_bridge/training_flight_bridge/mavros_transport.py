"""Direct ROS 2 MAVROS transport for an existing local SITL connection."""

import rclpy
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import ExtendedState, State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data

from .bridge import local_sitl_url


def get_remote_parameter(node, owner, name):
    client = node.create_client(GetParameters, owner + "/get_parameters")
    try:
        if not client.wait_for_service(timeout_sec=30.):
            raise RuntimeError(f"Cannot inspect {owner} parameter {name}")
        future = client.call_async(GetParameters.Request(names=[name]))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
        if not future.done() or not future.result().values:
            raise RuntimeError(f"No response for {owner} parameter {name}")
        return future.result().values[0]
    finally:
        node.destroy_client(client)


class Mavros:
    def __init__(self, node):
        self.node = node
        urls = get_remote_parameter(node, "/mavros_router", "fcu_urls").string_array_value
        frame = get_remote_parameter(node, "/mavros/setpoint_velocity", "mav_frame").string_value
        if len(urls) != 1 or not local_sitl_url(urls[0]) or frame != "LOCAL_NED":
            raise ValueError("Expected a single local UDP SITL endpoint and MAVROS LOCAL_NED velocity")
        node.create_subscription(State, "/mavros/state",
                                 lambda msg: node.store("state", msg), qos_profile_sensor_data)
        node.create_subscription(ExtendedState, "/mavros/extended_state",
                                 lambda msg: node.store("extended", msg), qos_profile_sensor_data)
        node.create_subscription(Odometry, "/mavros/local_position/odom",
                                 lambda msg: node.store("local", msg), qos_profile_sensor_data)
        self.velocity = node.create_publisher(TwistStamped, "/mavros/setpoint_velocity/cmd_vel", 1)
        self.arm = node.create_client(CommandBool, "/mavros/cmd/arming")
        self.mode = node.create_client(SetMode, "/mavros/set_mode")
        self.pending = None

    def state(self, now):
        state = self.node.fresh("state", now, 3.)
        extended = self.node.fresh("extended", now, 3.)
        grounded = bool(extended and extended.landed_state == ExtendedState.LANDED_STATE_ON_GROUND)
        return (state.mode if state and state.connected else None,
                bool(state and state.armed), grounded)

    def request(self, action):
        if self.pending and not self.pending.done():
            return
        if action == "ARM":
            client, request = self.arm, CommandBool.Request(value=True)
        else:
            client, request = self.mode, SetMode.Request(custom_mode=action)
        if client.service_is_ready():
            self.pending = client.call_async(request)
            self.pending.add_done_callback(lambda future: self.response(future, action))

    def response(self, future, action):
        try:
            response = future.result()
            accepted = response.success if action == "ARM" else response.mode_sent
            if not accepted:
                self.node.get_logger().warn(f"PX4 rejected {action}")
        except Exception as exc:
            self.node.get_logger().warn(f"MAVROS service {action} failed: {exc}")
