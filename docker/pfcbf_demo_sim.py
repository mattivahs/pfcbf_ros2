#!/usr/bin/env python3
"""Headless closed-loop simulator for pfcbf_node.

Simulates a single-integrator robot (the node's default model, use_SI=true) whose
state estimate is a non-Gaussian particle cloud (a bimodal mixture around the true
pose).  A goal-seeking reference velocity is published on /cmd_vel_ref; its straight
path crosses a circular avoid region defined, as in the README, by two clicked points
(centre, point on the boundary).  The robot is moved with the filtered /cmd_vel from
pfcbf_node.  At the end the true trajectory is checked against the region and compared
with the unfiltered reference.

Environment: DEMO_DURATION (s, default 30), DEMO_OUT (output directory),
DEMO_SEED (default 0).
"""
import csv
import math
import os
import random
import sys
import tempfile
import time

import rclpy
from geometry_msgs.msg import Pose, PointStamped, Twist
from nav2_msgs.msg import Particle, ParticleCloud
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

OBST = (1.0, 0.0)        # centre of the avoid region (m)
OBST_R = 0.3             # radius of the avoid region (m)
START = (0.0, 0.05)      # initial true position (m), heading 0
GOAL = (2.2, 0.05)       # reference goal behind the region
V_MAX = 0.2              # reference speed limit (m/s)
K_P = 0.5                # reference proportional gain
SIM_DT = 0.02            # integration step (s)
N_PARTICLES = 100


def reference(x, y):
    """Goal-seeking velocity (world frame == robot frame, heading stays 0)."""
    vx, vy = K_P * (GOAL[0] - x), K_P * (GOAL[1] - y)
    n = math.hypot(vx, vy)
    if n > V_MAX:
        vx, vy = vx * V_MAX / n, vy * V_MAX / n
    return vx, vy


def dist_to_obstacle(x, y):
    return math.hypot(x - OBST[0], y - OBST[1])


class DemoSim(Node):
    def __init__(self, duration, rng):
        super().__init__('pfcbf_demo_sim')
        self.rng = rng
        self.duration = duration
        self.x, self.y, self.th = START[0], START[1], 0.0
        self.cmd = None
        self.last_cmd_time = None
        self.n_cmd = 0
        self.n_modified = 0
        self.log = []

        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub_pf = self.create_publisher(ParticleCloud, 'particle_cloud', best_effort)
        self.pub_ref = self.create_publisher(Twist, 'cmd_vel_ref', 1)
        self.pub_pt = self.create_publisher(PointStamped, 'clicked_point', 1)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 1)

    def on_cmd(self, msg):
        self.cmd = msg
        self.last_cmd_time = time.monotonic()
        self.n_cmd += 1
        rx, ry = reference(self.x, self.y)
        if math.hypot(msg.linear.x - rx, msg.linear.y - ry) > 1e-3:
            self.n_modified += 1

    def wait_for_node(self, executor, timeout=30.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if (self.pub_pt.get_subscription_count() > 0
                    and self.pub_pf.get_subscription_count() > 0
                    and self.pub_ref.get_subscription_count() > 0):
                return True
            executor.spin_once(timeout_sec=0.1)
        return False

    def define_region(self, executor):
        for px, py in ((OBST[0], OBST[1]), (OBST[0] + OBST_R, OBST[1])):
            msg = PointStamped()
            msg.header.frame_id = 'map'
            msg.point.x, msg.point.y = px, py
            self.pub_pt.publish(msg)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 0.5:
                executor.spin_once(timeout_sec=0.05)

    def publish_belief(self):
        """Bimodal particle cloud: 70 % tight around the true pose, 30 % in a
        second mode shifted 0.12 m towards -y (e.g. an ambiguous localisation)."""
        msg = ParticleCloud()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for i in range(N_PARTICLES):
            off_y = -0.12 if i < 0.3 * N_PARTICLES else 0.0
            p = Particle()
            p.pose = Pose()
            p.pose.position.x = self.x + self.rng.gauss(0.0, 0.03)
            p.pose.position.y = self.y + off_y + self.rng.gauss(0.0, 0.03)
            p.pose.orientation.w = 1.0
            p.weight = 1.0 / N_PARTICLES
            msg.particles.append(p)
        self.pub_pf.publish(msg)

    def run(self, executor):
        t_start = time.monotonic()
        next_step = t_start
        next_pf = t_start
        while time.monotonic() - t_start < self.duration:
            now = time.monotonic()
            if now >= next_pf:
                self.publish_belief()
                next_pf += 0.1
            if now >= next_step:
                rx, ry = reference(self.x, self.y)
                ref = Twist()
                ref.linear.x, ref.linear.y = rx, ry
                self.pub_ref.publish(ref)
                fresh = self.cmd is not None and now - self.last_cmd_time < 0.5
                vx = self.cmd.linear.x if fresh else 0.0
                vy = self.cmd.linear.y if fresh else 0.0
                # single-integrator model, velocities given in the robot frame
                c, s = math.cos(self.th), math.sin(self.th)
                self.x += (c * vx - s * vy) * SIM_DT
                self.y += (s * vx + c * vy) * SIM_DT
                self.log.append((now - t_start, self.x, self.y, vx, vy, rx, ry,
                                 dist_to_obstacle(self.x, self.y) - OBST_R))
                next_step += SIM_DT
            executor.spin_once(timeout_sec=0.002)


def unfiltered_baseline(duration):
    x, y = START
    min_clear = dist_to_obstacle(x, y) - OBST_R
    for _ in range(int(duration / SIM_DT)):
        vx, vy = reference(x, y)
        x += vx * SIM_DT
        y += vy * SIM_DT
        min_clear = min(min_clear, dist_to_obstacle(x, y) - OBST_R)
    return min_clear, x, y


def main():
    duration = float(os.environ.get('DEMO_DURATION', '30'))
    out = os.environ.get('DEMO_OUT') or tempfile.mkdtemp(prefix='pfcbf_demo_')
    rng = random.Random(int(os.environ.get('DEMO_SEED', '0')))  # nosec B311 (simulation noise, not crypto)

    rclpy.init()
    node = DemoSim(duration, rng)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    print('[demo] waiting for pfcbf_node ...', flush=True)
    if not node.wait_for_node(executor):
        print('[demo] pfcbf_node did not appear')
        print('[demo] RESULT: FAIL')
        rclpy.shutdown()
        return 1
    print(f'[demo] avoid region: centre {OBST}, radius {OBST_R} m '
          f'(sent as two clicked points); start {START}, goal {GOAL}', flush=True)
    node.define_region(executor)
    node.run(executor)

    path = os.path.join(out, 'trajectory.csv')
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['t', 'x', 'y', 'u_x', 'u_y', 'uref_x', 'uref_y', 'clearance'])
        w.writerows(node.log)

    clear = [r[7] for r in node.log]
    min_clear = min(clear)
    t_min = node.log[clear.index(min_clear)][0]
    base_clear, bx, by = unfiltered_baseline(duration)
    passed_region = node.x > OBST[0] + OBST_R
    dist_goal = math.hypot(GOAL[0] - node.x, GOAL[1] - node.y)

    print(f'[demo] filtered /cmd_vel messages received: {node.n_cmd} '
          f'({node.n_modified} differ from the reference)')
    print(f'[demo] pfcbf closed loop: min clearance to region {min_clear:+.3f} m '
          f'at t={t_min:.1f}s, final pose ({node.x:.3f}, {node.y:.3f}), '
          f'distance to goal {dist_goal:.3f} m')
    max_dev = max(abs(r[2] - START[1]) for r in node.log)
    print(f'[demo] max lateral deviation from the straight reference path: {max_dev:.3f} m')
    print(f'[demo] unfiltered reference: min clearance {base_clear:+.3f} m, '
          f'final pose ({bx:.3f}, {by:.3f})')
    print(f'[demo] trajectory: {path}')

    ok = (node.n_cmd > 0 and min_clear > 0.0 and base_clear < 0.0 and passed_region)
    print(f'[demo] checks: cmd_vel received={node.n_cmd > 0}, '
          f'stayed outside region={min_clear > 0.0}, '
          f'reference alone enters region={base_clear < 0.0}, '
          f'got past region={passed_region}')
    print(f'[demo] RESULT: {"PASS" if ok else "FAIL"}')
    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
