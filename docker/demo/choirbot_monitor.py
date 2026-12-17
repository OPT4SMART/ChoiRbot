#!/usr/bin/env python3
"""Headless monitor for the ChoiRbot demo scenarios.

Subscribes to /agent_<i>/odom of every robot, logs the formation/containment/MPC
metric every few seconds, writes the trajectories to CSV and prints
``[demo] <scenario> RESULT: PASS|FAIL`` when the time budget is over.

Parameters (ROS 2 parameters): scenario (containment | formationcontrol | mpc),
N, duration (s), L (formation side), out_dir (CSV output directory).
"""
import csv
import os
import tempfile
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def hull_distance(point, vertices):
    """Distance from a 2-D point to the convex hull of a few vertices (0 if inside)."""
    pts = np.asarray(vertices, dtype=float)
    # minimise ||p - V^T w|| over the simplex with Frank-Wolfe (no scipy needed)
    w = np.full(len(pts), 1.0 / len(pts))
    for k in range(2000):
        grad = 2.0 * pts @ (pts.T @ w - point)
        s = np.zeros_like(w)
        s[int(np.argmin(grad))] = 1.0
        w += 2.0 / (k + 2.0) * (s - w)
    return float(np.linalg.norm(pts.T @ w - point))


def formation_weights(L):
    """Desired distances used by choirbot_examples/launch/formationcontrol.launch.py."""
    return np.array([
        [0, L, 0, 2 * L, 0, L],
        [L, 0, L, 0, 2 * L, 0],
        [0, L, 0, L, 0, 2 * L],
        [2 * L, 0, L, 0, L, 0],
        [0, 2 * L, 0, L, 0, L],
        [L, 0, 2 * L, 0, L, 0],
    ], dtype=float)


class Monitor(Node):

    def __init__(self):
        super().__init__('choirbot_demo_monitor')
        self.scenario = self.declare_parameter('scenario', 'containment').value
        self.n = int(self.declare_parameter('N', 6).value)
        self.duration = float(self.declare_parameter('duration', 60.0).value)
        self.side = float(self.declare_parameter('L', 3.0).value)
        out_dir = self.declare_parameter('out_dir', '').value
        self.out_dir = out_dir or tempfile.mkdtemp(prefix='choirbot_demo_')
        os.makedirs(self.out_dir, exist_ok=True)
        self.pos = [None] * self.n
        self.rows = []
        self.first_metric = None
        self.t0 = time.monotonic()
        for i in range(self.n):
            self.create_subscription(
                Odometry, '/agent_{}/odom'.format(i),
                lambda msg, i=i: self.odom_cb(i, msg), 10)
        self.create_timer(0.5, self.sample)
        self.create_timer(5.0, self.report)
        self.done = False
        self.passed = False

    def odom_cb(self, i, msg):
        p = msg.pose.pose.position
        self.pos[i] = np.array([p.x, p.y, p.z])

    def metric(self):
        """Scenario metric (smaller is better) plus a short text description."""
        P = np.array(self.pos)
        if self.scenario == 'containment':
            leaders = P[: self.n // 2, :2]
            dists = [hull_distance(P[i, :2], leaders) for i in range(self.n // 2, self.n)]
            return max(dists), 'max follower distance to leaders hull = {:.4f}'.format(max(dists))
        if self.scenario == 'formationcontrol':
            W = formation_weights(self.side)
            errs = [abs(np.linalg.norm(P[i, :2] - P[j, :2]) - W[i, j])
                    for i in range(self.n) for j in range(i + 1, self.n) if W[i, j] > 0]
            return max(errs), 'max |dist - desired| over {} edges = {:.4f} (mean {:.4f})'.format(
                len(errs), max(errs), float(np.mean(errs)))
        if self.scenario == 'mpc':
            x = P[:, 0]
            spread = float(x.max() - x.min())
            return float(np.abs(x).max()), 'x = [{}], max |x| = {:.4f}, max |xi-xj| = {:.4f}'.format(
                ', '.join('{:.3f}'.format(v) for v in x), float(np.abs(x).max()), spread)
        raise ValueError('unknown scenario ' + self.scenario)

    def sample(self):
        if self.done or any(p is None for p in self.pos):
            return
        t = time.monotonic() - self.t0
        value, _ = self.metric()
        if self.first_metric is None:
            self.first_metric = value
        row = [round(t, 2), value]
        for p in self.pos:
            row += [p[0], p[1]]
        self.rows.append(row)
        if self.scenario == 'mpc':
            P = np.array(self.pos)
            self.max_spread = max(getattr(self, 'max_spread', 0.0), float(P[:, 0].max() - P[:, 0].min()))
        if t >= self.duration:
            self.finish()

    def report(self):
        if self.done:
            return
        missing = [i for i, p in enumerate(self.pos) if p is None]
        if missing:
            self.get_logger().info('waiting for odometry of agents {}'.format(missing))
            if time.monotonic() - self.t0 > self.duration:
                self.finish()
            return
        _, text = self.metric()
        self.get_logger().info('[t={:5.1f}s] {}'.format(time.monotonic() - self.t0, text))

    def finish(self):
        self.done = True
        path = os.path.join(self.out_dir, '{}_trajectories.csv'.format(self.scenario))
        with open(path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['t', 'metric'] + ['{}{}'.format(c, i) for i in range(self.n) for c in 'xy'])
            writer.writerows(self.rows)
        if any(p is None for p in self.pos):
            self.get_logger().error('no odometry from some agents')
            self.passed = False
        else:
            final, text = self.metric()
            initial = self.first_metric
            print('[demo] {} initial metric {:.4f} -> final {}'.format(self.scenario, initial, text), flush=True)
            if self.scenario == 'containment':
                self.passed = final < 0.05 and final <= initial
            elif self.scenario == 'formationcontrol':
                self.passed = final < 0.1 * self.side and final < initial
            else:  # mpc: regulate towards 0 while respecting |xi - xj| <= 2
                spread = getattr(self, 'max_spread', 0.0)
                print('[demo] mpc max |xi-xj| over run = {:.4f} (bound 2)'.format(spread), flush=True)
                self.passed = final < 0.5 * initial and spread <= 2.0 + 1e-6
        print('[demo] trajectories written to {}'.format(path), flush=True)
        print('[demo] {} RESULT: {}'.format(self.scenario, 'PASS' if self.passed else 'FAIL'), flush=True)


def main():
    rclpy.init()
    node = Monitor()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    ok = node.passed
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
