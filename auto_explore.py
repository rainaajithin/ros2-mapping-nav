#!/usr/bin/env python3
"""
Simple frontier explorer for rover_ws.

Reads /map + /scan + TF (map -> base_footprint) and publishes /cmd_vel.
No Nav2 required.

Tune the SPEED/SAFETY values below.
"""
import math
import time
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener

# -------------------- TUNE THESE --------------------
LINEAR_FAST = 0.15        # m/s when path is clear
LINEAR_SLOW = 0.08        # m/s when turning/near obstacles
ANGULAR_FAST = 0.45        # rad/s
ANGULAR_SLOW = 0.25       # rad/s

FRONT_STOP = 0.40         # m, emergency turn if obstacle closer than this
FRONT_SLOW = 0.75         # m, slow/avoid if obstacle closer than this
SIDE_CLEAR = 0.35         # m, side clearance preference

GOAL_REACHED = 0.30       # m
GOAL_TIMEOUT = 25.0       # s, re-pick goal if not reached
STUCK_TIME = 4.0          # s, start recovery if not moving
STUCK_GIVEUP = 8.0        # s, abandon goal
PROGRESS_DIST = 0.05      # m, movement counted as progress

MIN_FRONTIER_CELLS = 4    # ignore tiny frontier clusters
OBSTACLE_RADIUS_CELLS = 3 # keep goals away from occupied cells
# ----------------------------------------------------


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class AutoExplore(Node):
    def __init__(self):
        super().__init__('auto_explore')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.scan = None
        self.map = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, map_qos)
        self.timer = self.create_timer(0.2, self.tick)

        self.goal = None
        self.goal_time = 0.0
        self.last_pose = None
        self.last_progress = time.time()
        self.failed_goals = []  # [(x,y), ...]
        self.done = False

    def scan_cb(self, msg):
        self.scan = msg

    def map_cb(self, msg):
        self.map = msg

    def stop(self):
        try:
            self.pub.publish(Twist())
        except Exception:
            pass

    def get_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except Exception:
            return None
        p = t.transform.translation
        q = t.transform.rotation
        return (p.x, p.y, yaw_from_quat(q))

    def sector_min(self, a0, a1):
        if self.scan is None:
            return float('inf')
        msg = self.scan
        vals = []
        ang = msg.angle_min
        for r in msg.ranges:
            if a0 <= ang <= a1 and math.isfinite(r) and r > 0.0:
                vals.append(r)
            ang += msg.angle_increment
        return min(vals) if vals else float('inf')

    def grid_to_world(self, gx, gy):
        m = self.map
        res = m.info.resolution
        ox = m.info.origin.position.x
        oy = m.info.origin.position.y
        return (ox + (gx + 0.5) * res, oy + (gy + 0.5) * res)

    def too_close_to_obstacle(self, gx, gy):
        m = self.map
        w, h = m.info.width, m.info.height
        r = OBSTACLE_RADIUS_CELLS
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                x = gx + dx
                y = gy + dy
                if x < 0 or y < 0 or x >= w or y >= h:
                    continue
                if m.data[y * w + x] > 50:
                    return True
        return False

    def is_failed_goal(self, wx, wy):
        for gx, gy in self.failed_goals[-30:]:
            if math.hypot(gx - wx, gy - wy) < 0.5:
                return True
        return False

    def find_frontier_goal(self, rx, ry, ryaw):
        m = self.map
        if m is None:
            return None
        w, h = m.info.width, m.info.height
        data = m.data

        frontiers = []
        for gy in range(1, h - 1):
            row = gy * w
            for gx in range(1, w - 1):
                if data[row + gx] != -1:
                    continue
                free_n = False
                occ_n = False
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    v = data[(gy + dy) * w + (gx + dx)]
                    if v == 0:
                        free_n = True
                    elif v > 50:
                        occ_n = True
                        break
                if free_n and not occ_n:
                    frontiers.append((gx, gy))

        if not frontiers:
            return None

        buckets = {}
        for gx, gy in frontiers:
            key = (gx // 5, gy // 5)
            b = buckets.setdefault(key, [0, 0, 0])
            b[0] += gx
            b[1] += gy
            b[2] += 1

        candidates = []
        for _, (sx, sy, n) in buckets.items():
            if n < MIN_FRONTIER_CELLS:
                continue
            gx = int(sx / n)
            gy = int(sy / n)
            wx, wy = self.grid_to_world(gx, gy)
            if self.too_close_to_obstacle(gx, gy) or self.is_failed_goal(wx, wy):
                continue
            d = math.hypot(wx - rx, wy - ry)
            if d < 0.25 or d > 6.0:
                continue
            heading = math.atan2(wy - ry, wx - rx)
            ang = abs(math.atan2(math.sin(heading - ryaw), math.cos(heading - ryaw)))
            # Prefer close-ish, large, and roughly in front
            score = d + (ang * 0.6) - min(n, 60) * 0.01
            candidates.append((score, d, n, wx, wy))

        if not candidates:
            # fallback: nearest raw frontier
            frontiers.sort(key=lambda p: math.hypot(self.grid_to_world(p[0], p[1])[0] - rx,
                                                    self.grid_to_world(p[0], p[1])[1] - ry))
            for gx, gy in frontiers[:300]:
                wx, wy = self.grid_to_world(gx, gy)
                d = math.hypot(wx - rx, wy - ry)
                if d > 0.30 and not self.too_close_to_obstacle(gx, gy) and not self.is_failed_goal(wx, wy):
                    return (wx, wy)
            return None

        candidates.sort(key=lambda t: t[0])
        top = candidates[:5]
        pick = random.choice(top[:2]) if len(top) > 1 else top[0]
        return (pick[3], pick[4])

    def tick(self):
        t = Twist()
        pose = self.get_pose()
        if pose is None or self.scan is None or self.map is None:
            self.pub.publish(t)
            return
        rx, ry, ryaw = pose
        now = time.time()

        # progress tracking
        if self.last_pose is None:
            self.last_pose = pose
            self.last_progress = now
        elif math.hypot(rx - self.last_pose[0], ry - self.last_pose[1]) > PROGRESS_DIST:
            self.last_pose = pose
            self.last_progress = now

        # goal management
        need_new_goal = self.goal is None or (now - self.goal_time > GOAL_TIMEOUT)
        if self.goal is not None and math.hypot(self.goal[0] - rx, self.goal[1] - ry) < GOAL_REACHED:
            self.get_logger().info('Reached frontier goal.')
            need_new_goal = True

        if need_new_goal:
            self.goal = self.find_frontier_goal(rx, ry, ryaw)
            self.goal_time = now
            if self.goal is None:
                self.get_logger().info('No frontiers found - exploration looks complete. Stopping.')
                self.done = True
                self.stop()
                return
            self.get_logger().info(f'New goal: ({self.goal[0]:.2f}, {self.goal[1]:.2f})')

        # obstacle readings (LaserScan frame: angle 0 = forward)
        front = self.sector_min(-0.25, 0.25)
        front_left = self.sector_min(0.05, 0.45)
        front_right = self.sector_min(-0.45, -0.05)
        left = self.sector_min(0.25, 0.80)
        right = self.sector_min(-0.80, -0.25)

        # stuck recovery
        if now - self.last_progress > STUCK_TIME:
            t.linear.x = -0.08
            t.angular.z = ANGULAR_FAST if left >= right else -ANGULAR_FAST
            if now - self.last_progress > STUCK_GIVEUP:
                if self.goal is not None:
                    self.failed_goals.append(self.goal)
                self.goal = None
                self.last_progress = now
            self.pub.publish(t)
            return

        # emergency obstacle avoidance
        if front < FRONT_STOP:
            t.linear.x = 0.0
            t.angular.z = ANGULAR_FAST if (left + front_left) >= (right + front_right) else -ANGULAR_FAST
            self.goal_time = now - (GOAL_TIMEOUT - 5.0)  # force replan soon
            self.pub.publish(t)
            return

        # navigate to goal
        gx, gy = self.goal
        dx = gx - rx
        dy = gy - ry
        target_yaw = math.atan2(dy, dx)
        ang_err = math.atan2(math.sin(target_yaw - ryaw), math.cos(target_yaw - ryaw))

        if front < FRONT_SLOW:
            # steer away from obstacle while still making progress
            t.linear.x = LINEAR_SLOW * 0.4
            if front_left < front_right:
                t.angular.z = -ANGULAR_FAST
            else:
                t.angular.z = ANGULAR_FAST
        elif abs(ang_err) > 0.7:
            t.linear.x = 0.0
            t.angular.z = ANGULAR_FAST if ang_err > 0 else -ANGULAR_FAST
        elif abs(ang_err) > 0.20:
            t.linear.x = LINEAR_SLOW
            t.angular.z = ANGULAR_SLOW if ang_err > 0 else -ANGULAR_SLOW
        else:
            t.linear.x = LINEAR_FAST
            t.angular.z = max(-0.4, min(0.4, 1.0 * ang_err))
            # gentle bias away from close sides
            if left < SIDE_CLEAR and right >= SIDE_CLEAR:
                t.angular.z -= 0.15
            elif right < SIDE_CLEAR and left >= SIDE_CLEAR:
                t.angular.z += 0.15

        self.pub.publish(t)


def main():
    rclpy.init()
    node = AutoExplore()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
