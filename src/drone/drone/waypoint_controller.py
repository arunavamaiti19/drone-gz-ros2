#!/usr/bin/env python3

import rclpy
import numpy as np
from rclpy.node import Node
from ros_gz_interfaces.msg import Actuators
from geometry_msgs.msg import PoseStamped

class WaypointController(Node):
    def __init__(self):
        super().__init__('waypoint_controller')

        # --- Parameters ---
        self.mass = 1.5
        self.kp = 1.2
        self.kd = 0.4
        self.target = np.array([5.0, 0.0, 1.0])

        self.pos = np.zeros(3)
        self.vel = np.zeros(3)

        # --- Subscriptions ---
        self.create_subscription(
            PoseStamped,
            '/model/shafter/pose',
            self.pose_cb,
            10
        )

        # --- Publishers ---
        self.motor_pub = self.create_publisher(
            Actuators,
            '/model/shafter/command/motor_speed',
            10
        )

        self.timer = self.create_timer(0.01, self.control_loop)

    def pose_cb(self, msg):
        self.pos = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z
        ])

    def control_loop(self):
        error = self.target - self.pos
        acc = self.kp * error + np.array([0, 0, 9.81])

        roll  =  acc[1] / 9.81
        pitch = -acc[0] / 9.81
        thrust = self.mass * acc[2]

        k = 8.54858e-06  # must match your SDF thrustConstant

        base_omega = (thrust / (4 * k)) ** 0.5

        motors = [
            base_omega + roll*50 - pitch*50,
            base_omega - roll*50 - pitch*50,
            base_omega - roll*50 + pitch*50,
            base_omega + roll*50 + pitch*50
        ]


        msg = Actuators()
        msg.velocity = [float(m) for m in motors]
        self.motor_pub.publish(msg)

def main():
    rclpy.init()
    node = WaypointController()
    rclpy.spin(node)
    rclpy.shutdown()
