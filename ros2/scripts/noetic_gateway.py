#!/usr/bin/env python3
"""Run alongside the Noetic simulator. Relay only this lab's fixed interfaces."""
import os
import re
import sys
import time
from pathlib import Path
import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import ExtendedState, State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/training_sim/training_sim'))
from wire import Wire


def xyz(v):
    return [v.x, v.y, v.z]


def stamp(h):
    return [h.stamp.secs, h.stamp.nsecs]


def packet(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return [stamp(msg.header), msg.header.frame_id, msg.child_frame_id, xyz(p),
            [q.x, q.y, q.z, q.w], xyz(msg.twist.twist.linear), xyz(msg.twist.twist.angular)]


def main():
    rospy.init_node('training_noetic_gateway')
    deadline = time.monotonic()+45
    while not rospy.has_param('/mavros/fcu_url') and time.monotonic()<deadline:
        time.sleep(.1)
    if not (rospy.get_param('/use_sim_time', False) and
            re.fullmatch(r'udp://(?:localhost|127\.0\.0\.1)?:\d+@(?:localhost|127\.0\.0\.1):\d+',
                         rospy.get_param('/mavros/fcu_url','')) and
            rospy.get_param('/mavros/setpoint_velocity/mav_frame', 'LOCAL_NED')=='LOCAL_NED'):
        raise SystemExit('Requires simulated time, local UDP SITL and MAVROS LOCAL_NED')
    wire = Wire(os.environ['TRAINING_LINK'], 'noetic', 'humble')
    latest = {}
    def store(msg, key):
        latest[key] = time.monotonic(), msg
    def cloud(msg):
        fields = [[f.name, f.offset, f.datatype, f.count] for f in msg.fields]
        wire.send('cloud', [stamp(msg.header), msg.header.frame_id, msg.height, msg.width, fields,
                            msg.is_bigendian, msg.point_step, msg.row_step, msg.is_dense], msg.data)
    last_truth = [0.]
    def truth(msg):
        now = rospy.get_time()
        if now-last_truth[0] < .025 or 'iris' not in msg.name:
            return
        last_truth[0] = now
        p = msg.pose[msg.name.index('iris')].position
        wire.send('truth', xyz(p))
    rospy.Subscriber('/gazebo/model_states', ModelStates, truth, queue_size=1)
    rospy.Subscriber('/Odometry', Odometry, lambda m: wire.send('odom', packet(m)), queue_size=2)
    rospy.Subscriber('/mavros/local_position/odom', Odometry, lambda m: wire.send('local', packet(m)), queue_size=2)
    rospy.Subscriber('/cloud_registered_body', PointCloud2, cloud, queue_size=1)
    last_clock = [0.]
    def clock(m):
        t = m.clock.to_sec()
        if t-last_clock[0] >= .012:
            wire.send('clock',[m.clock.secs, m.clock.nsecs])
            last_clock[0] = t
    rospy.Subscriber('/clock', Clock, clock, queue_size=1)
    rospy.Subscriber('/mavros/state', State, store, callback_args='state')
    rospy.Subscriber('/mavros/extended_state', ExtendedState, store, callback_args='extended')
    vel = rospy.Publisher('/mavros/setpoint_velocity/cmd_vel', TwistStamped, queue_size=1)
    arm, mode = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool), rospy.ServiceProxy('/mavros/set_mode', SetMode)
    state_tick = 0.
    while not rospy.is_shutdown():
        now = time.monotonic()
        if now-state_tick > .1 and all(k in latest and now-latest[k][0]<2.5 for k in ('state','extended')):
            s = latest['state'][1]
            wire.send('state',dict(connected=s.connected, armed=s.armed, mode=s.mode,
                                   grounded=latest['extended'][1].landed_state==1))
            state_tick = now
        for kind, data, _ in wire.read():
            sent, payload = data
            if not -.06 <= rospy.get_time()-sent <= .4:
                continue
            if kind == 'velocity':
                msg = TwistStamped()
                msg.header.stamp = rospy.Time.from_sec(sent)
                msg.header.frame_id = 'map'
                msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = payload
                vel.publish(msg)
            if kind == 'request':
                try:
                    if payload == 'ARM':
                        arm(True)
                    elif payload in ('OFFBOARD','AUTO.LAND'):
                        mode(custom_mode=payload)
                except rospy.ServiceException as exc:
                    rospy.logwarn('SITL request failed: %s', exc)
        time.sleep(.003)


if __name__ == '__main__':
    main()
