#!/usr/bin/env python3
import rclpy
import sys, select, tty, termios, signal
from rclpy.node import Node
from std_msgs.msg import Float64


def clamp(v, lo, hi):
    return max(lo, min(v, hi))


def is_data():
    return select.select([sys.stdin], [], [], 0) == ([sys.stdin], [], [])


class TeleopNode(Node):
    def __init__(self):
        super().__init__("teleop")

        # ================= Thruster Command Publishers (ALL 5) =================
        self.pubs = {
            'rotor_0_joint': self.create_publisher(
                Float64, '/drone/rotor_0_joint/cmd_thrust', 10),
            'rotor_1_joint': self.create_publisher(
                Float64, '/drone/rotor_1_joint/cmd_thrust', 10),
            'rotor_2_joint': self.create_publisher(
                Float64, '/drone/rotor_2_joint/cmd_thrust', 10),
            'rotor_3_joint': self.create_publisher(
                Float64, '/drone/rotor_3_joint/cmd_thrust', 10),
        }


        # ================= Manual Offsets (ALL 5) =================
        self.manual_offsets = {k: 0.0 for k in self.pubs.keys()}

        self.step = 50.0
        self.max_thrust = 1500.0

        self.timer = self.create_timer(0.1, self.publish_all)


    # ================= Publishing =================
    def publish_all(self):
        for name, pub in self.pubs.items():

            # Controller contributes ONLY to these 3
            #ctrl = self.ctrl_values.get(name, 0.0)

            blended = self.manual_offsets[name]
            blended = clamp(blended, -self.max_thrust, self.max_thrust)

            msg = Float64()
            msg.data = float(blended)
            pub.publish(msg)

    def stop_all(self):
        for k in self.manual_offsets:
            self.manual_offsets[k] = 0.0
        self.publish_all()


def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()

    print("""

Controls:
  Arrow Up / Down : Ascend / Descend
  Arrow Left/Right: Yaw
  W / S           : Forward / Backward
  I / K           : Pitch
  J / L           : Roll
  SPACE           : Clear manual offsets
  X               : Exit
""")

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    tty.setcbreak(fd)

    def exit_clean(*_):
        node.stop_all()
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, exit_clean)

    try:
        while rclpy.ok():

            if is_data():
                ch = sys.stdin.read(1)

                # ===== Arrow keys =====
                if ch == '\x1b':
                    seq = sys.stdin.read(2)

                    if seq == '[A':  # ascend
                        node.manual_offsets['rotor_0_joint'] += node.step
                        node.manual_offsets['rotor_1_joint'] += node.step
                        node.manual_offsets['rotor_2_joint'] += node.step
                        node.manual_offsets['rotor_3_joint'] += node.step

                    elif seq == '[B':  # descend
                        node.manual_offsets['rotor_0_joint'] -= node.step
                        node.manual_offsets['rotor_1_joint'] -= node.step
                        node.manual_offsets['rotor_2_joint'] -= node.step
                        node.manual_offsets['rotor_3_joint'] -= node.step


                   

                    elif ch == ' ':
                        node.stop_all()

                    elif ch == 'x':
                        exit_clean()

                # Clamp offsets
                for k in node.manual_offsets:
                    node.manual_offsets[k] = clamp(
                        node.manual_offsets[k],
                        -node.max_thrust,
                        node.max_thrust
                    )

            rclpy.spin_once(node, timeout_sec=0.01)

    finally:
        exit_clean()


if __name__ == "__main__":
    main()