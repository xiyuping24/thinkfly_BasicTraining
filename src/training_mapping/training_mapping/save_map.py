"""Save one retained occupancy grid to a YAML/PGM map pair and exit."""
import math

from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from .grid import save_map


def main(args=None):
    rclpy.init(args=args)
    node = Node('training_map_saver')
    prefix = node.declare_parameter('prefix', '/tmp/training_map').value
    saved = False

    def receive(grid):
        nonlocal saved
        info = grid.info
        p, q = info.origin.position, info.origin.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        cells = np.asarray(grid.data).reshape(info.height, info.width)
        save_map(prefix, cells, info.resolution, [p.x, p.y, yaw])
        node.get_logger().info(f'Saved {prefix}.yaml and {prefix}.pgm')
        saved = True

    node.create_subscription(OccupancyGrid, '/training/map_live', receive,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        while rclpy.ok() and not saved:
            rclpy.spin_once(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
