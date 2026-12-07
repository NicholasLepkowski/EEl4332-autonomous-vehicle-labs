#!/usr/bin/env python3
"""Log Gazebo ground truth (evaluation only) and AMCL/filtered pose to CSV for checking arrivals."""
import sys, rclpy, math
from rclpy.node import Node
from nav_msgs.msg import Odometry
rclpy.init(); n=Node('gt_logger', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
f=open(sys.argv[1],'w'); f.write('t,x,y,yaw\n'); last=[-1]
def cb(m):
    t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    if t-last[0]<0.5: return
    last[0]=t; q=m.pose.pose.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    f.write(f'{t:.2f},{m.pose.pose.position.x:.3f},{m.pose.pose.position.y:.3f},{yaw:.3f}\n'); f.flush()
n.create_subscription(Odometry,'/ground_truth/pose',cb,10)
rclpy.spin(n)
