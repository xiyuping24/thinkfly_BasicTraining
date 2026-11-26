"""ROS 2 side of the optional local Noetic/Gazebo backend."""
import json
import os
from array import array
import rclpy
from rclpy.clock import Clock as SteadyClock, ClockType
from rclpy.node import Node
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from .wire import Wire


def stamp(pair):
    return Time(sec=pair[0], nanosec=pair[1])


class Gateway(Node):
    def __init__(self):
        super().__init__('sitl_gateway')
        self.wire = Wire(os.environ['TRAINING_LINK'], 'humble', 'noetic')
        self.outputs = {key:self.create_publisher(cls, topic, 10) for key,cls,topic in [
            ('clock',Clock,'/clock'), ('cloud',PointCloud2,'/cloud_registered_body'),
            ('odom',Odometry,'/Odometry'), ('truth',Odometry,'/training/truth'),
            ('local',Odometry,'/training/sitl/local_odom'), ('state',String,'/training/sitl/state')]}
        self.create_subscription(TwistStamped, '/training/sitl/velocity', self.velocity, 5)
        self.create_subscription(String, '/training/sitl/request', lambda m:self.send('request',m.data), 5)
        # A wall timer must deliver the initial /clock before any ROS-time timer fires.
        self.create_timer(.003, self.poll, clock=SteadyClock(clock_type=ClockType.STEADY_TIME))

    def send(self, kind, value):
        self.wire.send(kind, [self.get_clock().now().nanoseconds*1e-9, value])

    def velocity(self, m):
        v = m.twist.linear
        if m.header.frame_id == 'map':
            self.wire.send('velocity', [m.header.stamp.sec+m.header.stamp.nanosec*1e-9, [v.x,v.y,v.z]])

    def poll(self):
        for kind, f, raw in self.wire.read():
            if kind == 'clock':
                m = Clock(clock=stamp(f))
            elif kind == 'state':
                m = String(data=json.dumps(f))
            elif kind == 'truth':
                m = Odometry()
                m.header.frame_id='map'
                m.header.stamp=self.get_clock().now().to_msg()
                m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=f
                m.pose.pose.orientation.w=1.
            elif kind in ('local','odom'):
                m = Odometry()
                t,m.header.frame_id,m.child_frame_id,p,q,v,w=f
                m.header.stamp=stamp(t)
                pose,twist=m.pose.pose,m.twist.twist
                pose.position.x,pose.position.y,pose.position.z=p
                pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=q
                twist.linear.x,twist.linear.y,twist.linear.z=v
                twist.angular.x,twist.angular.y,twist.angular.z=w
            elif kind == 'cloud':
                m = PointCloud2()
                t,m.header.frame_id,m.height,m.width,fs,m.is_bigendian,m.point_step,m.row_step,m.is_dense=f
                m.header.stamp=stamp(t)
                m.fields=[PointField(name=n,offset=o,datatype=d,count=c) for n,o,d,c in fs]
                m.data=array('B', raw)
            else:
                continue
            self.outputs[kind].publish(m)


def main():
    rclpy.init()
    node = Gateway()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
