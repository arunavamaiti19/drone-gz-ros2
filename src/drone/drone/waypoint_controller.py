#!/usr/bin/env python3
"""
Flies the drone through a list of 3D points, one after another.

Odometry says where the drone is; this node answers with a velocity command.
Do not run it together with controller_node: both send /bebop1/cmd_vel.
"""
import math
import signal

from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool


class WaypointController(Node):

    def __init__(self):
        super().__init__('waypoint_controller')

        # Settings (values in parameters/waypoints.yaml replace these)
        flat = self.declare_parameter('waypoints', [
            0.0, 0.0, 1.0,
            1.0, 2.0, 2.0,
            3.0, 4.0, 3.0,
            5.0, 4.0, 1.5,
            0.0, 0.0, 1.0]).value
        self.kp = self.declare_parameter('kp', 0.9).value
        self.kd = self.declare_parameter('kd', 0.3).value
        self.kp_yaw = self.declare_parameter('kp_yaw', 1.0).value
        self.max_speed = self.declare_parameter('max_speed', 1.0).value
        self.radius = self.declare_parameter('radius', 0.10).value
        self.reached_speed = self.declare_parameter('reached_speed', 0.10).value
        self.hold_time = self.declare_parameter('hold_time', 1.0).value
        self.max_accel = self.declare_parameter('max_accel', 0.8).value

        if len(flat) == 0 or len(flat) % 3 != 0:
            raise ValueError('waypoints must be a list of x, y, z triples')
        self.waypoints = np.array(flat).reshape(-1, 3)

        # State
        self.pos = None          # unknown until odometry arrives
        self.vel = np.zeros(3)   # in the world frame
        self.yaw = 0.0           # heading, radians
        self.index = 0           # which waypoint we are flying to
        self.arrived_at = None   # time we settled on the current waypoint
        self.done = False
        self.command = np.zeros(3)  # last velocity sent, in the world frame

        self.cmd_pub = self.create_publisher(Twist, '/bebop1/cmd_vel', 10)
        self.waypoint_pub = self.create_publisher(
            PointStamped, '/bebop1/waypoint', 10)
        # "Latched": a node that starts late still receives the message
        latched = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.done_pub = self.create_publisher(
            Bool, '/bebop1/mission_done', latched)

        self.create_subscription(
            Odometry, '/model/bebop1/odometry', self.odom_callback, 10)
        self.create_timer(0.02, self.control_loop)  # 50 Hz

        self.get_logger().info(
            f'Waiting for odometry. {len(self.waypoints)} waypoints to fly.')

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear

        self.pos = np.array([p.x, p.y, p.z])
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        # Odometry velocity is "forward/left/up" of the drone; turn it by
        # the yaw angle to get velocity along the world's x, y, z
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.vel = np.array([c * v.x - s * v.y, s * v.x + c * v.y, v.z])

    def control_loop(self):
        if self.pos is None:
            return  # send nothing until we know where we are

        self.check_reached()
        target = self.waypoints[self.index]
        error = target - self.pos

        # PD control: head towards the target, brake as speed builds up
        wanted = self.kp * error - self.kd * self.vel

        # Limit the speed, keeping the direction
        speed = np.linalg.norm(wanted)
        if speed > self.max_speed:
            wanted = wanted * self.max_speed / speed

        # Ramp: let the command change only a little each step, so the drone
        # does not have to tilt suddenly (0.02 s is one step at 50 Hz)
        change = wanted - self.command
        size = np.linalg.norm(change)
        biggest = self.max_accel * 0.02
        if self.max_accel > 0.0 and size > biggest:
            change = change * biggest / size
        self.command = self.command + change
        wanted = self.command

        # World frame -> drone frame (turn back by the yaw angle)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        cmd = Twist()
        cmd.linear.x = float(c * wanted[0] + s * wanted[1])
        cmd.linear.y = float(-s * wanted[0] + c * wanted[1])
        cmd.linear.z = float(wanted[2])
        cmd.angular.z = float(-self.kp_yaw * self.yaw)  # keep facing yaw = 0
        self.cmd_pub.publish(cmd)

        point = PointStamped()
        point.header.frame_id = 'world'
        point.header.stamp = self.get_clock().now().to_msg()
        point.point.x, point.point.y, point.point.z = map(float, target)
        self.waypoint_pub.publish(point)

    def check_reached(self):
        """Move on once the drone has stayed, slowly, at the waypoint."""
        if self.done:
            return

        distance = np.linalg.norm(self.waypoints[self.index] - self.pos)
        if (distance > self.radius
                or np.linalg.norm(self.vel) > self.reached_speed):
            self.arrived_at = None  # not settled: restart the hold timer
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        if self.arrived_at is None:
            self.arrived_at = now
        if now - self.arrived_at < self.hold_time:
            return

        x, y, z = self.waypoints[self.index]
        self.get_logger().info(
            f'Reached waypoint {self.index + 1}/{len(self.waypoints)}: '
            f'({x:.1f}, {y:.1f}, {z:.1f})')
        self.arrived_at = None

        if self.index + 1 < len(self.waypoints):
            self.index += 1
        else:
            self.done = True  # stay on the last waypoint (hover)
            self.done_pub.publish(Bool(data=True))
            self.get_logger().info('Mission done, hovering.')


def main(args=None):
    # Handle Ctrl+C ourselves, so we can still send a last message. Ctrl+C on a
    # launch can reach us twice; only noting it means neither one can crash us.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    signal.signal(signal.SIGTERM, lambda *_: stop.append(True))

    node = WaypointController()
    try:
        while rclpy.ok() and not stop:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        # Gazebo keeps obeying the last command, so send "stop" before leaving
        if node.pos is not None:
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
