"""Publish the saved static map and its metric A* route."""
import math
from pathlib import Path as FilePath

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from .planner import load_map, plan


class StaticPlanner(Node):
    def __init__(self):
        super().__init__('training_planner')
        fixture = FilePath(get_package_share_directory('training_planner_2d')) / 'maps/classroom.yaml'
        map_file = self.declare_parameter('map_file', str(fixture)).value
        self.frame = self.declare_parameter('map_frame', 'map').value
        start = (self.declare_parameter('start_x', 0.0).value,
                 self.declare_parameter('start_y', 0.0).value)
        goal = (self.declare_parameter('goal_x', 3.0).value,
                self.declare_parameter('goal_y', 0.0).value)
        inflation = self.declare_parameter('inflation_m', 0.4).value
        cells, resolution, origin = load_map(map_file)
        self.points = plan(cells, resolution, origin, start, goal, inflation)
        self.grid = OccupancyGrid()
        self.grid.header.frame_id = self.frame
        self.grid.info.height, self.grid.info.width = cells.shape
        self.grid.info.resolution = resolution
        x, y, yaw = origin
        self.grid.info.origin.position.x, self.grid.info.origin.position.y = x, y
        self.grid.info.origin.orientation.z = math.sin(yaw/2)
        self.grid.info.origin.orientation.w = math.cos(yaw/2)
        self.grid.data = cells.ravel().tolist()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/training/map_static', qos)
        self.path_pub = self.create_publisher(Path, '/training/path', qos)
        self.timer = self.create_timer(0.05, self.publish_route)

    def publish_route(self):
        self.timer.cancel()
        self.grid.header.stamp = self.get_clock().now().to_msg()
        self.grid.info.map_load_time = self.grid.header.stamp
        self.map_pub.publish(self.grid)
        path = Path()
        path.header = self.grid.header
        for x, y in self.points:
            waypoint = PoseStamped()
            waypoint.header = path.header
            waypoint.pose.position.x = float(x)
            waypoint.pose.position.y = float(y)
            waypoint.pose.orientation.w = 1.0
            path.poses.append(waypoint)
        self.path_pub.publish(path)
        self.get_logger().info(f'Planned {len(path.poses)} waypoints')


def main(args=None):
    rclpy.init(args=args)
    node = StaticPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
