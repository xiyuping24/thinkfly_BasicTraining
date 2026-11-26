#!/usr/bin/env python3
"""Observe a running native Humble lab. Print JSONL and use a wall-clock deadline."""

import argparse
from collections import Counter
import csv
import json
import math
import sys
import time


def observe(args, csv_file):
    import rclpy
    from mavros_msgs.msg import ExtendedState, State
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu, PointCloud2
    from std_msgs.msg import String
    from training_interfaces.msg import PidSample

    rclpy.init(args=[])
    node = Node('native_sitl_observer')
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    count = Counter()
    last = {}
    phases = []
    max_z = 0.
    min_gap = min_goal = math.inf
    armed_offboard = landing_seen = False
    pid_fields = ('target', 'position', 'measured_velocity', 'p_term', 'i_term', 'd_term', 'command')
    writer = csv.writer(csv_file) if csv_file else None
    if writer:
        writer.writerow(['time_s', 'waypoint', 'tracker'] +
                        [f'{name}_{axis}' for name in pid_fields for axis in 'xyz'])

    def subscribe(key, topic, message_type, extract, qos=qos_profile_sensor_data):
        def callback(msg):
            count[key] += 1
            last[key] = extract(msg)
        node.create_subscription(message_type, topic, callback, qos)

    def truth(msg):
        nonlocal max_z, min_gap, min_goal
        p = msg.pose.pose.position
        max_z = max(max_z, p.z)
        if p.z > .65:
            min_gap = min(min_gap, math.hypot(max(abs(p.x - 1.5) - .3, 0.), max(abs(p.y) - .5, 0.)))
            min_goal = min(min_goal, math.hypot(p.x - 3., p.y))
        return [p.x, p.y, p.z]

    def map_box(msg):
        g = msg.info
        if msg.header.frame_id != 'map' or not g.width:
            return 0
        return sum(1 for i, cell in enumerate(msg.data) if cell >= 65 and
                   abs(g.origin.position.x + ((i % g.width) + .5) * g.resolution - 1.2) < .2 and
                   abs(g.origin.position.y + ((i // g.width) + .5) * g.resolution) <= .55)

    def path(msg):
        if msg.header.frame_id != 'map' or not msg.poses:
            return 0
        goal = msg.poses[-1].pose.position
        return len(msg.poses) if math.hypot(goal.x - 3., goal.y) < .01 else 0

    def fcu(msg):
        nonlocal armed_offboard, landing_seen
        armed_offboard |= msg.connected and msg.armed and msg.mode == 'OFFBOARD'
        landing_seen |= armed_offboard and msg.connected and msg.mode == 'AUTO.LAND'
        return dict(connected=msg.connected, armed=msg.armed, mode=msg.mode)

    def phase(msg):
        if not phases or phases[-1] != msg.data:
            phases.append(msg.data)
        return msg.data

    def pid(msg):
        if writer:
            writer.writerow([msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                             msg.waypoint_index, msg.status] +
                            [getattr(getattr(msg, name), axis) for name in pid_fields for axis in 'xyz'])
        if msg.header.frame_id == 'map' and msg.status == 'TRACKING':
            count['tracking_samples'] += 1
        return msg.status

    def stamp(t):
        return t.sec + t.nanosec * 1e-9

    subscribe('clock', '/clock', Clock, lambda m: stamp(m.clock))
    subscribe('truth', '/training/truth', Odometry, truth)
    subscribe('imu', '/livox/imu', Imu, lambda m: stamp(m.header.stamp))
    subscribe('scan', '/scan_pc2', PointCloud2, lambda m: m.width * m.height)
    subscribe('cloud', '/cloud_registered_body', PointCloud2,
              lambda m: m.width * m.height if m.header.frame_id == 'body' else 0)
    subscribe('lio', '/Odometry', Odometry, lambda m: [m.header.frame_id, m.child_frame_id])
    subscribe('local', '/mavros/local_position/odom', Odometry, lambda m: m.header.frame_id)
    subscribe('box_cells', '/training/map_live', OccupancyGrid, map_box, retained)
    subscribe('path', '/training/path', Path, path, retained)
    subscribe('fcu', '/mavros/state', State, fcu)
    subscribe('grounded', '/mavros/extended_state', ExtendedState,
              lambda m: m.landed_state == ExtendedState.LANDED_STATE_ON_GROUND)
    if args.flight:
        subscribe('phase', '/training/flight_status', String, phase, retained)
        subscribe('tracker', '/training/tracker_status', String, lambda m: m.data, retained)
        subscribe('pid', '/training/pid_sample', PidSample, pid)

    try:
        deadline = time.monotonic() + args.timeout
        next_print = 0.
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
            at = time.monotonic()
            pose = last.get('truth')
            err = math.hypot(pose[0] - 3., pose[1]) if pose else None
            state = last.get('fcu', {})
            checks = {
                'clock': last.get('clock', 0.) > 0,
                'truth': bool(pose),
                'imu': count['imu'] >= 5 and last['imu'] > 0,
                'scan': last.get('scan', 0) > 0,
                'registered_body_cloud': last.get('cloud', 0) > 0,
                'lio': count['lio'] >= 5 and last['lio'] == ['camera_init', 'body'],
                'box_on_live_map': count['box_cells'] >= 3 and last['box_cells'] > 0,
                'path': last.get('path', 0) >= 3,
                'mavros_local_odom': last.get('local') == 'map',
                'px4_connected': state.get('connected') is True,
                'landed_disarmed': last.get('grounded') is True and state.get('armed') is False,
            }
            if args.flight:
                checks.update(
                    armed_offboard=armed_offboard, auto_land=landing_seen, airborne=.65 < max_z < 1.8,
                    obstacle_clearance=math.isfinite(min_gap) and min_gap > .34, goal_while_airborne=min_goal <= .35,
                    pid=count['tracking_samples'] > 10, complete=last.get('tracker') == 'COMPLETE',
                    flight='ACTIVE' in phases and last.get('phase') == 'SUCCEEDED',
                    landed_at_goal=bool(pose and pose[2] < .25 and err <= .35))
            passed = all(checks.values())
            terminal = passed or last.get('phase') == 'FAILED' or at >= deadline
            if terminal or at >= next_print:
                print(json.dumps(dict(
                    passed=passed, checks=checks, counts=dict(count), phases=phases, last=last,
                    max_z=max_z, final_xy_error=err,
                    min_box_gap=min_gap if math.isfinite(min_gap) else None,
                    min_goal_distance=min_goal if math.isfinite(min_goal) else None)), flush=True)
                next_print = at + 3.
                if csv_file:
                    csv_file.flush()
            if terminal:
                return 0 if passed else 1
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--flight', action='store_true', help='Require the complete offboard flight and landing')
    parser.add_argument('--trace-file', type=argparse.FileType('w'), help='Optional PID sample CSV for the flight')
    parser.add_argument('--timeout', type=float, default=180., help='Wall-clock timeout in seconds')
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be finite and positive')
    if args.trace_file and not args.flight:
        parser.error('--trace-file requires --flight')
    try:
        return observe(args, args.trace_file)
    finally:
        if args.trace_file:
            args.trace_file.close()


if __name__ == '__main__':
    sys.exit(main())
