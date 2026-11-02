"""fake_nav2: a NavigateToPose action server that plans around obstacles and drives on /cmd_vel.

It mimics what matters about Nav2 for the crossing code: it plans an A* path on the
heightfield (anything over 4 cm is lethal, inflated by the robot radius), follows it on
/cmd_vel while the goal is active, stops within loose goal tolerances (so the dog arrives a bit
off, like real Nav2), and rejects goals that sit on top of an obstacle.

Fault injection for the recovery tests: fail_goals aborts those goals (counted from 1, in the
order they are accepted), hang_goals accepts them and then never finishes (until cancelled).
"""

import heapq

import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
import tf2_ros

from nav2_msgs.action import NavigateToPose

from .fake_lite3 import build_world

GRID = 0.05


def plan_path(world, start, goal, inflate):
    """A* on a coarse occupancy grid built from the heightfield. Returns [(x, y), ...] or None."""
    k = int(round(GRID / world.res))
    h = world.h[:world.nx // k * k, :world.ny // k * k]
    occ = h.reshape(world.nx // k, k, world.ny // k, k).max(axis=(1, 3)) > 0.04
    r = int(math.ceil(inflate / GRID))
    infl = occ.copy()
    for di in range(-r, r + 1):
        for dj in range(-r, r + 1):
            if di * di + dj * dj <= r * r:
                infl |= np.roll(np.roll(occ, di, 0), dj, 1)
    nx, ny = infl.shape

    def cell(p):
        return (int((p[0] - world.xmin) / GRID), int((p[1] - world.ymin) / GRID))

    s, g = cell(start), cell(goal)
    # the start can be inside the inflation (we just stepped off an obstacle): free it
    for di in range(-r, r + 1):
        for dj in range(-r, r + 1):
            i, j = s[0] + di, s[1] + dj
            if 0 <= i < nx and 0 <= j < ny and not occ[i, j]:
                infl[i, j] = False
    if not (0 <= g[0] < nx and 0 <= g[1] < ny) or infl[g]:
        return None
    openq = [(0.0, s)]
    came = {s: None}
    cost = {s: 0.0}
    while openq:
        _, c = heapq.heappop(openq)
        if c == g:
            break
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di == dj == 0:
                    continue
                n = (c[0] + di, c[1] + dj)
                if not (0 <= n[0] < nx and 0 <= n[1] < ny) or infl[n]:
                    continue
                nc = cost[c] + math.hypot(di, dj)
                if nc < cost.get(n, 1e18):
                    cost[n] = nc
                    came[n] = c
                    heapq.heappush(openq, (nc + math.hypot(n[0] - g[0], n[1] - g[1]), n))
    if g not in came:
        return None
    path = []
    c = g
    while c is not None:
        path.append((world.xmin + (c[0] + 0.5) * GRID, world.ymin + (c[1] + 0.5) * GRID))
        c = came[c]
    return path[::-1][::4] + [path[0]]


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class FakeNav2(Node):

    def __init__(self):
        super().__init__('fake_nav2')
        self.declare_parameter('world', '[]')
        self.declare_parameter('xy_tolerance', 0.15)
        self.declare_parameter('yaw_tolerance', 0.15)
        self.declare_parameter('max_vel', 0.4)
        self.declare_parameter('max_wz', 0.6)
        self.declare_parameter('footprint_clearance', 0.40)
        self.declare_parameter('fail_goals', [0])       # 0 = none
        self.declare_parameter('hang_goals', [0])
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.world = build_world(json.loads(gp('world')))
        self.xy_tol, self.yaw_tol = gp('xy_tolerance'), gp('yaw_tolerance')
        self.max_vel, self.max_wz = gp('max_vel'), gp('max_wz')
        self.clear = gp('footprint_clearance')
        self.fail_goals = set(gp('fail_goals')) - {0}
        self.hang_goals = set(gp('hang_goals')) - {0}
        self.executed = 0
        self.buf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.buf, self)
        self.pub = self.create_publisher(Twist, '/cmd_vel',
                                         QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.goals_received = 0
        ActionServer(self, NavigateToPose, 'navigate_to_pose', self.execute,
                     goal_callback=self.on_goal,
                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=ReentrantCallbackGroup())
        # like Nav2's lifecycle manager, so mission_runner's "wait for Nav2 active" passes at once
        from std_srvs.srv import Trigger
        self.create_service(Trigger, '/lifecycle_manager_navigation/is_active',
                            lambda _req, res: (setattr(res, 'success', True), res)[1])

    def blocked(self, x, y):
        r = self.clear
        for dx in (-r, 0, r):
            for dy in (-r, 0, r):
                if self.world.height(x + dx, y + dy) > 0.04:
                    return True
        return False

    def on_goal(self, req):
        p = req.pose.pose.position
        self.goals_received += 1
        if self.blocked(p.x, p.y):
            self.get_logger().warn(f'goal ({p.x:.2f},{p.y:.2f}) is in an obstacle, rejecting')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, gh):
        g = gh.request.pose.pose
        gx, gy, gyaw = g.position.x, g.position.y, yaw_of(g.orientation)
        self.executed += 1
        n = self.executed
        self.get_logger().info(f'goal {n}: navigating to ({gx:.2f},{gy:.2f},'
                               f'{math.degrees(gyaw):.0f})')
        if n in self.fail_goals:
            time.sleep(1.0)
            self.get_logger().warn(f'goal {n}: injected failure, aborting')
            gh.abort()
            return NavigateToPose.Result()
        if n in self.hang_goals:
            self.get_logger().warn(f'goal {n}: injected hang')
            while rclpy.ok() and not gh.is_cancel_requested:
                time.sleep(0.05)
            gh.canceled()
            return NavigateToPose.Result()
        start = time.monotonic()
        path = None
        while rclpy.ok() and path is None:
            try:
                tf = self.buf.lookup_transform('map', 'base_link', Time())
            except Exception:
                time.sleep(0.05)
                continue
            path = plan_path(self.world, (tf.transform.translation.x, tf.transform.translation.y),
                             (gx, gy), self.clear) or []
        if not path:
            self.get_logger().warn('no path')
            gh.abort()
            return NavigateToPose.Result()
        wp = 0
        while rclpy.ok():
            if gh.is_cancel_requested:
                self.pub.publish(Twist())
                gh.canceled()
                return NavigateToPose.Result()
            if time.monotonic() - start > 90:
                gh.abort()
                return NavigateToPose.Result()
            try:
                tf = self.buf.lookup_transform('map', 'base_link', Time())
            except Exception:
                time.sleep(0.05)
                continue
            x, y = tf.transform.translation.x, tf.transform.translation.y
            yaw = yaw_of(tf.transform.rotation)
            while wp < len(path) - 1 and math.hypot(path[wp][0] - x, path[wp][1] - y) < 0.15:
                wp += 1
            last = wp >= len(path) - 1
            tx, ty = (gx, gy) if last else path[wp]
            dx, dy = tx - x, ty - y
            dist = math.hypot(gx - x, gy - y)
            eyaw = math.atan2(math.sin(gyaw - yaw), math.cos(gyaw - yaw))
            if dist < self.xy_tol and abs(eyaw) < self.yaw_tol:
                self.pub.publish(Twist())
                gh.succeed()
                return NavigateToPose.Result()
            c, s = math.cos(yaw), math.sin(yaw)
            ex, ey = c * dx + s * dy, -s * dx + c * dy
            k = min(1.0, self.max_vel / max(math.hypot(dx, dy), 1e-6))
            t = Twist()
            if not last or dist >= self.xy_tol * 0.7:
                t.linear.x, t.linear.y = ex * k, ey * k
            t.angular.z = max(-self.max_wz, min(self.max_wz, 1.5 * eyaw))
            self.pub.publish(t)
            time.sleep(0.05)
        return NavigateToPose.Result()


def main():
    rclpy.init()
    node = FakeNav2()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
