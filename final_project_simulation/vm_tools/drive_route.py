#!/usr/bin/env python3
"""VM helper that stands in for a human at the keyboard during manual driving.

It plans a clearance-respecting route through the supplied world reference grid
(BFS on the instructor geometric map) and publishes /cmd_vel to follow it, using
Gazebo's /ground_truth/pose only to steer (as a person watching Gazebo would).
Nothing here is fed to SLAM, AMCL, the EKFs or the GPS filters.

usage: drive_route.py <reference.yaml> <speed> x1,y1 x2,y2 ...   (world metres)
"""
import math, sys, time
from collections import deque
import numpy as np
import yaml
from pathlib import Path
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def load_grid(yaml_path, clearance):
    meta = yaml.safe_load(open(yaml_path))
    img_path = Path(yaml_path).parent / meta['image']
    from PIL import Image
    img = np.array(Image.open(img_path).convert('L')).astype(float) / 255.0
    occ = (1.0 - img) > meta['occupied_thresh'] if not meta.get('negate') else img > meta['occupied_thresh']
    unknown = ~occ & ((1.0 - img) > meta['free_thresh'])
    blocked = occ | unknown
    res = meta['resolution']
    r = int(math.ceil(clearance / res))
    from scipy.ndimage import binary_dilation
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    inflated = binary_dilation(blocked, structure=(xx ** 2 + yy ** 2) <= r * r)
    return inflated, res, meta['origin'], img.shape


def to_cell(x, y, res, origin, shape):
    return shape[0] - 1 - int((y - origin[1]) / res), int((x - origin[0]) / res)


def to_xy(rc, res, origin, shape):
    r, c = rc
    return origin[0] + (c + .5) * res, origin[1] + (shape[0] - 1 - r + .5) * res


def bfs(grid, a, b):
    prev = {a: None}
    q = deque([a])
    nbrs = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]
    while q:
        u = q.popleft()
        if u == b:
            break
        for dr, dc in nbrs:
            v = (u[0] + dr, u[1] + dc)
            if 0 <= v[0] < grid.shape[0] and 0 <= v[1] < grid.shape[1] and not grid[v] and v not in prev:
                prev[v] = u
                q.append(v)
    if b not in prev:
        raise RuntimeError(f'no route {a}->{b}')
    path = [b]
    while prev[path[-1]] is not None:
        path.append(prev[path[-1]])
    return path[::-1]


def nearest_free(grid, rc):
    if not grid[rc]:
        return rc
    for rad in range(1, 60):
        for dr in range(-rad, rad + 1):
            for dc in range(-rad, rad + 1):
                v = (rc[0] + dr, rc[1] + dc)
                if 0 <= v[0] < grid.shape[0] and 0 <= v[1] < grid.shape[1] and not grid[v]:
                    return v
    raise RuntimeError('no free cell near via point')


class Driver(Node):
    def __init__(self, route, speed):
        super().__init__('route_driver', parameter_overrides=[])
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.route, self.speed, self.i = route, speed, 0
        self.pose = None
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/ground_truth/pose', self.cb, 10)

    def cb(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def step(self):
        if self.pose is None:
            return False
        x, y, th = self.pose
        look = 0.6
        while self.i < len(self.route) - 1 and math.hypot(self.route[self.i][0] - x, self.route[self.i][1] - y) < look:
            self.i += 1
        gx, gy = self.route[self.i]
        d = math.hypot(gx - x, gy - y)
        if self.i == len(self.route) - 1 and d < 0.15:
            self.pub.publish(Twist())
            return True
        err = math.atan2(math.sin(math.atan2(gy - y, gx - x) - th), math.cos(math.atan2(gy - y, gx - x) - th))
        t = Twist()
        t.angular.z = max(-1.2, min(1.2, 2.5 * err))
        t.linear.x = 0.0 if abs(err) > 0.6 else self.speed * max(0.2, math.cos(err)) * min(1.0, d / 0.4 + 0.3)
        self.pub.publish(t)
        return False


def main():
    yaml_path, speed = sys.argv[1], float(sys.argv[2])
    vias = [tuple(map(float, p.split(','))) for p in sys.argv[3:]]
    grid, res, origin, shape = load_grid(yaml_path, 0.35)
    cells = [nearest_free(grid, to_cell(x, y, res, origin, shape)) for x, y in vias]
    path = []
    for a, b in zip(cells, cells[1:]):
        seg = bfs(grid, a, b)
        path += seg if not path else seg[1:]
    route = [to_xy(c, res, origin, shape) for c in path[::4]] + [to_xy(path[-1], res, origin, shape)]
    length = sum(math.dist(p, q) for p, q in zip(route, route[1:]))
    print(f'ROUTE {len(route)} points, {length:.1f} m', flush=True)
    rclpy.init()
    n = Driver(route, speed)
    last_print = 0
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.05)
            if n.step():
                print('ROUTE_DONE', n.pose, flush=True)
                break
            if time.time() - last_print > 20 and n.pose:
                print(f'progress {n.i}/{len(route)} pose=({n.pose[0]:.2f},{n.pose[1]:.2f})', flush=True)
                last_print = time.time()
    finally:
        for _ in range(5):
            n.pub.publish(Twist())
            time.sleep(0.05)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
