#!/usr/bin/env python3
"""Record the drone's flight, then save a CSV file and four graphs."""

import csv
from datetime import datetime
import os
import signal

from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool

try:
    import matplotlib
    matplotlib.use('Agg')  # draw straight to files, no window needed
    import matplotlib.pyplot as plt
except ImportError:
    plt = None

EXTRA_SECONDS = 3.0  # keep recording this long after the mission is done

PATH_COLOR = '#2a78d6'    # blue: what the drone did
TARGET_COLOR = '#eb6834'  # orange: where it was told to go


def body_to_world(velocity, q):
    """Turn a velocity seen by the drone (body frame) into world x, y, z."""
    v = np.array([velocity.x, velocity.y, velocity.z])
    u = np.array([q.x, q.y, q.z])
    t = 2.0 * np.cross(u, v)
    return v + q.w * t + np.cross(u, t)


def waypoint_list(targets):
    """List each target once, in the order it was given."""
    waypoints = []
    for target in targets:
        if np.isnan(target).any():
            continue  # no target had arrived yet
        if not waypoints or not np.allclose(target, waypoints[-1]):
            waypoints.append(target)
    return np.array(waypoints).reshape(-1, 3)


def mark_start_end(ax, x, y):
    """Put a hollow circle at the start and a black square at the end."""
    ax.plot(x[0], y[0], 'o', ms=15, mfc='white', mec='black', mew=2,
            label='start', zorder=4)
    ax.plot(x[-1], y[-1], 's', ms=7, color='black', label='end', zorder=4)


def finish(fig, ax_for_legend, path):
    """Add one shared legend, save the figure and close it."""
    handles, labels = ax_for_legend.get_legend_handles_labels()
    fig.tight_layout(rect=(0, 0.06, 1, 1))  # leave room at the bottom
    fig.legend(handles, labels, loc='lower center',
               ncol=len(labels), frameon=False)
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_phase(data, waypoints, path):
    """Plot position (across) against velocity (up), one panel per axis."""
    fig, axes = plt.subplots(1, 3, figsize=(15, 5))
    for i, (ax, name) in enumerate(zip(axes, 'xyz')):
        pos, vel = data[:, 1 + i], data[:, 4 + i]
        ax.plot(pos, vel, color=PATH_COLOR, lw=2, label='flight')
        ax.axhline(0, color='gray', lw=0.8)

        # A target is a position we want to reach and stop at (velocity 0).
        # Several waypoints can share a value, so join their numbers.
        numbers = {}
        for n, point in enumerate(waypoints, start=1):
            numbers.setdefault(round(float(point[i]), 3), []).append(str(n))
        for value, names in numbers.items():
            ax.axvline(value, color=TARGET_COLOR, lw=1, ls=':')
            ax.annotate(','.join(names), (value, 0), xytext=(4, 6),
                        textcoords='offset points')
        if numbers:
            ax.plot(list(numbers), [0] * len(numbers), 'X', ms=10,
                    color=TARGET_COLOR, ls='none',
                    label='target (numbered in order)')

        mark_start_end(ax, pos, vel)
        ax.set_title(f'{name} axis')
        ax.set_xlabel(f'{name} position (m)')
        ax.set_ylabel(f'{name} velocity (m/s)')
        ax.grid(alpha=0.3)
    fig.suptitle('Position vs velocity (phase portrait)')
    finish(fig, axes[0], path)


def plot_time(data, path):
    """Plot position and velocity against time, plus the target."""
    fig, axes = plt.subplots(2, 3, figsize=(15, 7), sharex=True)
    t = data[:, 0]
    for i, name in enumerate('xyz'):
        top, bottom = axes[0, i], axes[1, i]
        top.plot(t, data[:, 1 + i], color=PATH_COLOR, lw=2, label='drone')
        top.plot(t, data[:, 7 + i], color=TARGET_COLOR, lw=2, ls='--',
                 label='target')
        bottom.plot(t, data[:, 4 + i], color=PATH_COLOR, lw=2)
        bottom.axhline(0, color='gray', lw=0.8)
        top.set_title(f'{name} axis')
        top.set_ylabel(f'{name} position (m)')
        bottom.set_ylabel(f'{name} velocity (m/s)')
        bottom.set_xlabel('time (s)')
        top.grid(alpha=0.3)
        bottom.grid(alpha=0.3)
    fig.suptitle('Position and velocity over time')
    finish(fig, axes[0, 0], path)


def plot_top_view(data, waypoints, path):
    """Draw the flight seen from above, with the numbered waypoints."""
    fig, ax = plt.subplots(figsize=(8, 8))
    x, y = data[:, 1], data[:, 2]
    ax.plot(x, y, color=PATH_COLOR, lw=2, label='flight path')
    if len(waypoints):
        ax.plot(waypoints[:, 0], waypoints[:, 1], 'X', ms=11, ls='none',
                color=TARGET_COLOR, label='waypoint')
        numbers = {}
        for n, point in enumerate(waypoints, start=1):
            key = (round(float(point[0]), 3), round(float(point[1]), 3))
            numbers.setdefault(key, []).append(str(n))
        for spot, names in numbers.items():
            ax.annotate(','.join(names), spot, xytext=(7, 7),
                        textcoords='offset points', fontsize=12)
    mark_start_end(ax, x, y)
    ax.set_aspect('equal', adjustable='datalim')  # 1 m looks the same both ways
    ax.set_title('Top-down view')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.grid(alpha=0.3)
    finish(fig, ax, path)


def plot_3d(data, waypoints, path):
    """Draw the flight in 3D, so the height changes can be seen."""
    fig = plt.figure(figsize=(9, 8))
    ax = fig.add_subplot(projection='3d')
    x, y, z = data[:, 1], data[:, 2], data[:, 3]
    ax.plot(x, y, z, color=PATH_COLOR, lw=2, label='flight path')
    if len(waypoints):
        ax.plot(*waypoints.T, 'X', ms=10, ls='none', color=TARGET_COLOR,
                label='waypoint')
        numbers = {}
        for n, point in enumerate(waypoints, start=1):
            spot = tuple(round(float(value), 3) for value in point)
            numbers.setdefault(spot, []).append(str(n))
        for (px, py, pz), names in numbers.items():
            # A thin line down to the ground shows how high the point is
            ax.plot([px, px], [py, py], [0, pz], color='gray', lw=0.8, ls=':')
            ax.text(px, py, pz + 0.15, ','.join(names), fontsize=12)
    ax.plot([x[0]], [y[0]], [z[0]], 'o', ms=12, mfc='white', mec='black',
            mew=2, ls='none', label='start')
    ax.plot([x[-1]], [y[-1]], [z[-1]], 's', ms=7, color='black', ls='none',
            label='end')
    ax.set_zlim(bottom=0)
    ax.set_title('Flight path in 3D')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_zlabel('height z (m)')
    ax.view_init(elev=22, azim=-65)
    finish(fig, ax, path)


class Plotter(Node):

    def __init__(self):
        super().__init__('plotter')
        self.declare_parameter('output_dir', '~/drone/results')

        self.rows = []  # one row per odometry message
        self.target = np.full(3, np.nan)  # unknown until a waypoint arrives
        self.start_time = None
        self.done_timer = None
        self.saved = False

        self.create_subscription(
            Odometry, '/model/bebop1/odometry', self.odom_callback, 50)
        self.create_subscription(
            PointStamped, '/bebop1/waypoint', self.waypoint_callback, 10)
        # TRANSIENT_LOCAL: we still get the message if we start late
        latched = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            Bool, '/bebop1/mission_done', self.done_callback, latched)

        if plt is None:
            self.get_logger().error(
                'matplotlib is not installed: only the CSV will be saved. '
                'Install it with: sudo apt install python3-matplotlib')
        self.get_logger().info('Recording the flight...')

    def waypoint_callback(self, msg):
        p = msg.point
        self.target = np.array([p.x, p.y, p.z])

    def odom_callback(self, msg):
        if self.saved:
            return
        stamp = msg.header.stamp
        now = stamp.sec + stamp.nanosec * 1e-9
        if self.start_time is None:
            self.start_time = now
        p = msg.pose.pose.position
        velocity = body_to_world(
            msg.twist.twist.linear, msg.pose.pose.orientation)
        self.rows.append(
            [now - self.start_time, p.x, p.y, p.z, *velocity, *self.target])

    def done_callback(self, msg):
        if msg.data and self.done_timer is None and not self.saved:
            self.get_logger().info(
                f'Mission done, saving in {EXTRA_SECONDS:.0f} seconds')
            # A real-time clock, so it fires even if the simulation is paused
            self.done_timer = self.create_timer(
                EXTRA_SECONDS, self.done_timer_callback,
                clock=Clock(clock_type=ClockType.STEADY_TIME))

    def done_timer_callback(self):
        self.done_timer.cancel()
        self.save()

    def save(self):
        """Write the CSV and the graphs. Only does it once."""
        if self.saved:
            return
        if not self.rows:
            self.get_logger().warning('No odometry received, nothing to save')
            return
        self.saved = True

        folder = os.path.expanduser(self.get_parameter('output_dir').value)
        os.makedirs(folder, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')

        csv_path = os.path.join(folder, f'flight_{stamp}.csv')
        with open(csv_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['t', 'x', 'y', 'z', 'vx', 'vy', 'vz',
                             'target_x', 'target_y', 'target_z'])
            writer.writerows([f'{value:.4f}' for value in row]
                             for row in self.rows)
        self.get_logger().info(f'Saved {csv_path}')

        if plt is None:
            return
        data = np.array(self.rows)
        waypoints = waypoint_list(data[:, 7:10])
        phase = os.path.join(folder, f'phase_{stamp}.png')
        time = os.path.join(folder, f'time_{stamp}.png')
        top = os.path.join(folder, f'topview_{stamp}.png')
        path3d = os.path.join(folder, f'path3d_{stamp}.png')
        plot_phase(data, waypoints, phase)
        plot_time(data, time)
        plot_top_view(data, waypoints, top)
        plot_3d(data, waypoints, path3d)
        for path in (phase, time, top, path3d):
            self.get_logger().info(f'Saved {path}')


def main(args=None):
    # Handle Ctrl+C ourselves, so a second Ctrl+C cannot cut the saving short
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    signal.signal(signal.SIGTERM, lambda *_: stop.append(True))

    node = Plotter()
    try:
        while rclpy.ok() and not stop:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.save()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
