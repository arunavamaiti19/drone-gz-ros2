#!/usr/bin/env python3
"""Keyboard control of the target height: up and down arrows."""
import os
import select
import sys
import termios
import tty

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64

STEP = 0.25  # meters per key press

HELP = """
  Up arrow   : target height +0.25 m
  Down arrow : target height -0.25 m
  X          : exit (the drone keeps holding its height)

  Only works with: ros2 launch drone model.launch.py mode:=altitude
"""


class TeleopNode(Node):
    """Sends height steps and prints the target height."""

    def __init__(self):
        super().__init__('teleop')

        self.step_pub = self.create_publisher(
            Float64, '/bebop1/altitude_step', 10)

        # The controller owns the target; this only displays it
        latched = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            Float64, '/bebop1/target_altitude', self.target_callback, latched)

    def target_callback(self, msg):
        print(f'Target height: {msg.data:.2f} m')

    def step(self, delta):
        self.step_pub.publish(Float64(data=delta))


def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()
    print(HELP)

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    tty.setcbreak(fd)

    try:
        while rclpy.ok():
            if select.select([fd], [], [], 0.02)[0]:
                keys = os.read(fd, 64).decode(errors='ignore')
                if 'x' in keys.lower():
                    break
                # Terminals send arrows as ESC [ A or ESC O A
                keys = keys.replace('\x1bO', '\x1b[')
                for _ in range(keys.count('\x1b[A')):
                    node.step(STEP)
                for _ in range(keys.count('\x1b[B')):
                    node.step(-STEP)
            rclpy.spin_once(node, timeout_sec=0.0)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
