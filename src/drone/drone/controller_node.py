"""Height controller: holds the drone at a target height."""
import signal

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64


class PID:
    """Basic PID: turns a height error into a climb speed."""

    def __init__(self, kp, kd, ki, min_output, max_output,
                 integrator_min, integrator_max, dt):
        self.kp = kp
        self.kd = kd
        self.ki = ki
        self.min_output = min_output
        self.max_output = max_output
        self.integrator_min = integrator_min
        self.integrator_max = integrator_max
        self.previous_error = 0.0
        self.integrator = 0.0
        self.dt = dt

        if self.dt <= 0.0:
            raise ValueError('dt must be positive and non-zero')

    def reset(self):
        self.previous_error = 0.0
        self.integrator = 0.0

    def update(self, current_value, setpoint):
        error = setpoint - current_value
        derivative = (error - self.previous_error) / self.dt if self.dt > 1e-6 else 0.0

        self.integrator += error * self.dt
        self.integrator = np.clip(
            self.integrator, self.integrator_min, self.integrator_max)

        output = (
            self.kp * error +
            self.kd * derivative +
            self.ki * self.integrator
        )
        output = np.clip(output, self.min_output, self.max_output)

        self.previous_error = error
        return output


class ControllerNode(Node):
    """Holds the drone at target_z using odometry feedback."""

    def __init__(self):
        super().__init__('controller_node')

        self.dt = 0.02  # 50 Hz

        # Height (Z axis) controller; output is limited to +/- 2 m/s
        self.pid_z = PID(
            kp=2.0,
            kd=0.5,
            ki=0.1,
            min_output=-2.0,
            max_output=2.0,
            integrator_min=-1.0,
            integrator_max=1.0,
            dt=self.dt
        )

        self.current_z = None  # unknown until odometry arrives
        self.target_z = 1.0  # meters

        self.cmd_pub = self.create_publisher(
            Twist, '/bebop1/cmd_vel', 10)

        self.create_subscription(
            Odometry, '/model/bebop1/odometry', self.odom_callback, 10)

        # Target height: stepped by teleop, latched so late joiners see it
        latched = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.target_pub = self.create_publisher(
            Float64, '/bebop1/target_altitude', latched)
        self.create_subscription(
            Float64, '/bebop1/altitude_step', self.step_callback, 10)
        self.target_pub.publish(Float64(data=self.target_z))

        self.timer = self.create_timer(self.dt, self.control_loop)

        self.get_logger().info('Controller node started')

    def odom_callback(self, msg):
        self.current_z = msg.pose.pose.position.z

    def step_callback(self, msg):
        # Keep the target between the ground and 10 m
        self.target_z = min(max(self.target_z + msg.data, 0.0), 10.0)
        self.target_pub.publish(Float64(data=self.target_z))
        self.get_logger().info(f'Target height: {self.target_z:.2f} m')

    def control_loop(self):
        if self.current_z is None:
            return

        vz = self.pid_z.update(self.current_z, self.target_z)

        msg = Twist()
        msg.linear.z = float(vz)

        self.cmd_pub.publish(msg)


def main():
    # Only note Ctrl+C (a launch can send it twice), then leave the loop
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    signal.signal(signal.SIGTERM, lambda *_: stop.append(True))

    node = ControllerNode()
    try:
        while rclpy.ok() and not stop:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
