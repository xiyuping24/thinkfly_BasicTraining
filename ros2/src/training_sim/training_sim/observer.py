"""Independent, wall-time limited ROS 2 flight acceptance observer."""
import csv
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from std_msgs.msg import String
from training_interfaces.msg import PidSample


class Observer(Node):
    def __init__(self):
        super().__init__('flight_observer')
        self.sitl = self.declare_parameter('sitl', False).value
        self.phase, self.tracker, self.pose = '', '', None
        self.history = []
        self.path_count = self.maps = self.box_cells = self.samples = 0
        self.max_z = 0.
        self.gap = math.inf
        self.px4, self.armed_seen = {}, False
        trace = self.declare_parameter('trace_file', '').value
        self.trace = open(trace, 'w', newline='') if trace else None
        self.columns = ('target', 'position', 'measured_velocity', 'p_term', 'i_term', 'd_term', 'command')
        if self.trace:
            self.writer = csv.writer(self.trace)
            self.writer.writerow(['time_s','waypoint','tracker'] +
                                 [f'{name}_{axis}' for name in self.columns for axis in 'xyz'])
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/training/flight_status', self.status, retained)
        self.create_subscription(String, '/training/tracker_status', lambda m:setattr(self,'tracker',m.data), retained)
        self.create_subscription(Odometry, '/training/truth', self.truth, qos_profile_sensor_data)
        self.create_subscription(Path, '/training/path', self.path, retained)
        self.create_subscription(OccupancyGrid, '/training/map_live', self.grid, retained)
        self.create_subscription(PidSample, '/training/pid_sample', self.pid, 5)
        if self.sitl:
            self.create_subscription(String, '/training/sitl/state', self.fcu, 5)

    def status(self,m):
        if self.phase != m.data:
            self.history.append(m.data)
        self.phase = m.data

    def truth(self,m):
        p = m.pose.pose.position
        self.pose = [p.x,p.y,p.z]
        self.max_z=max(self.max_z,p.z)
        if p.z > .65:
            self.gap=min(self.gap,math.hypot(max(abs(p.x-1.5)-.3,0.),max(abs(p.y)-.5,0.)))

    def pid(self,m):
        if self.trace:
            self.writer.writerow([m.header.stamp.sec + m.header.stamp.nanosec*1e-9,
                                  m.waypoint_index, m.status] +
                                 [getattr(getattr(m,name),axis) for name in self.columns for axis in 'xyz'])
        if m.header.frame_id=='map' and m.status=='TRACKING':
            self.samples+=1

    def path(self,m):
        if m.poses and m.header.frame_id=='map':
            goal=m.poses[-1].pose.position
            if math.hypot(goal.x-3,goal.y)<.01:
                self.path_count=len(m.poses)

    def grid(self,m):
        self.maps+=1
        g=m.info
        self.box_cells=sum(1 for i,c in enumerate(m.data) if c>=65 and
            abs(g.origin.position.x+((i%g.width)+.5)*g.resolution-1.2)<.2 and
            abs(g.origin.position.y+((i//g.width)+.5)*g.resolution)<.56)

    def fcu(self,m):
        self.px4=json.loads(m.data)
        self.armed_seen |= self.px4['armed'] and self.px4['mode']=='OFFBOARD'

    def result(self):
        err=None if self.pose is None else math.hypot(self.pose[0]-3.,self.pose[1])
        fcu_ok=not self.sitl or (self.armed_seen and self.px4.get('mode')=='AUTO.LAND'
                                 and self.px4.get('grounded') and not self.px4.get('armed',True))
        passed=bool(self.phase=='SUCCEEDED' and self.tracker=='COMPLETE' and self.path_count>2 and
                    self.maps>3 and self.box_cells>0 and self.samples>10 and .65<self.max_z<1.8 and
                    math.isfinite(self.gap) and self.gap>.34 and err is not None and err<.35 and
                    self.pose[2]<.25 and fcu_ok and 'ACTIVE' in self.history)
        return dict(passed=passed, phases=self.history, tracker=self.tracker, path=self.path_count,
                    maps=self.maps, box_cells=self.box_cells, pid_samples=self.samples, fcu=self.px4,
                    pose=self.pose, final_xy_error=err, max_z=self.max_z,
                    min_box_gap=self.gap if math.isfinite(self.gap) else None)


def main():
    rclpy.init()
    node=Observer()
    deadline=time.monotonic()+140.
    log_time=0.
    passed=False
    while time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.1)
        report=node.result()
        passed=report['passed']
        if passed or node.phase=='FAILED' or time.monotonic()>=log_time:
            print(json.dumps(report),flush=True)
            log_time=time.monotonic()+3.
        if passed or node.phase=='FAILED':
            break
    if node.trace:
        node.trace.close()
    node.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(0 if passed else 1)
