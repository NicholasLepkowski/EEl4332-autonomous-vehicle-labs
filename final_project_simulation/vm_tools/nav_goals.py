#!/usr/bin/env python3
"""Send Nav2 goals in sequence (equivalent to clicking RViz 'Nav2 Goal'), logging results.

usage: nav_goals.py name:x,y,yaw [name:x,y,yaw ...]   (map frame, metres/radians)
Waits 3 simulated seconds at each destination, as the README asks.
"""
import math, sys, time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


def main():
    goals = []
    for g in sys.argv[1:]:
        name, xyz = g.split(':')
        x, y, yaw = map(float, xyz.split(','))
        goals.append((name, x, y, yaw))
    rclpy.init()
    node = Node('ist_goal_sender', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    client.wait_for_server()
    ok_all = True
    for name, x, y, yaw in goals:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        t0 = node.get_clock().now().nanoseconds * 1e-9
        last = [0.0]

        def fb(msg):
            if time.time() - last[0] > 15:
                f = msg.feedback
                print(f'  {name}: distance remaining {f.distance_remaining:.2f} m, recoveries {f.number_of_recoveries}', flush=True)
                last[0] = time.time()
        print(f'GOAL {name}: map ({x:.2f}, {y:.2f}, yaw {yaw:.2f})', flush=True)
        fut = client.send_goal_async(goal, feedback_callback=fb)
        rclpy.spin_until_future_complete(node, fut)
        handle = fut.result()
        if not handle.accepted:
            print(f'RESULT {name}: REJECTED', flush=True)
            ok_all = False
            break
        rf = handle.get_result_async()
        rclpy.spin_until_future_complete(node, rf)
        status = rf.result().status
        t1 = node.get_clock().now().nanoseconds * 1e-9
        label = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
                 GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(status, str(status))
        print(f'RESULT {name}: {label} after {t1 - t0:.1f} s sim time', flush=True)
        if status != GoalStatus.STATUS_SUCCEEDED:
            ok_all = False
            break
        end = node.get_clock().now().nanoseconds * 1e-9 + 3.0
        while node.get_clock().now().nanoseconds * 1e-9 < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        print(f'  waited 3 s at {name}', flush=True)
    print('ALL_GOALS_SUCCEEDED' if ok_all else 'SEQUENCE_STOPPED', flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
