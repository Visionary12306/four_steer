import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__("keyboard_teleop")
        self.declare_parameter("cmd_vel_topic", "cmd_vel")
        self.declare_parameter("publish_rate", 20.0)
        self.declare_parameter("linear_step", 0.05)
        self.declare_parameter("angular_step", 0.10)
        self.declare_parameter("linear_limit", 0.80)
        self.declare_parameter("angular_limit", 2.00)

        topic = self.get_parameter("cmd_vel_topic").value
        self.publisher = self.create_publisher(Twist, topic, 10)

        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self._settings = None
        self._interactive = sys.stdin.isatty()

        if self._interactive:
            self._settings = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
            print(self._help_text())
        else:
            self.get_logger().warning(
                "stdin is not a TTY; keyboard control is disabled. "
                "Run `ros2 run sevenova_bringup keyboard_teleop` in an interactive terminal."
            )
            return

        publish_rate = float(self.get_parameter("publish_rate").value)
        self.timer = self.create_timer(1.0 / publish_rate, self._timer_callback)

    def destroy_node(self):
        self._restore_terminal()
        super().destroy_node()

    def _help_text(self) -> str:
        return """
Swerve keyboard teleop
----------------------
w/s : increase/decrease forward velocity
a/d : increase/decrease left velocity
q/e : increase/decrease yaw velocity
space or x : stop
CTRL-C : quit
"""

    def _restore_terminal(self):
        if self._settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._settings)
            self._settings = None

    def _clamp(self, value: float, limit: float) -> float:
        return max(-limit, min(limit, value))

    def _read_keys(self):
        if not self._interactive:
            return

        while select.select([sys.stdin], [], [], 0.0)[0]:
            key = sys.stdin.read(1).lower()
            self._handle_key(key)

    def _handle_key(self, key: str):
        linear_step = float(self.get_parameter("linear_step").value)
        angular_step = float(self.get_parameter("angular_step").value)
        linear_limit = float(self.get_parameter("linear_limit").value)
        angular_limit = float(self.get_parameter("angular_limit").value)

        if key == "w":
            self.vx = self._clamp(self.vx + linear_step, linear_limit)
        elif key == "s":
            self.vx = self._clamp(self.vx - linear_step, linear_limit)
        elif key == "a":
            self.vy = self._clamp(self.vy + linear_step, linear_limit)
        elif key == "d":
            self.vy = self._clamp(self.vy - linear_step, linear_limit)
        elif key == "q":
            self.wz = self._clamp(self.wz + angular_step, angular_limit)
        elif key == "e":
            self.wz = self._clamp(self.wz - angular_step, angular_limit)
        elif key in (" ", "x"):
            self.vx = 0.0
            self.vy = 0.0
            self.wz = 0.0
        elif key == "\x03":
            self.vx = 0.0
            self.vy = 0.0
            self.wz = 0.0
            self._publish()
            rclpy.shutdown()
            return
        else:
            return

        print(f"\rvx={self.vx:+.2f} m/s  vy={self.vy:+.2f} m/s  wz={self.wz:+.2f} rad/s", end="", flush=True)

    def _publish(self):
        msg = Twist()
        msg.linear.x = self.vx
        msg.linear.y = self.vy
        msg.angular.z = self.wz
        self.publisher.publish(msg)

    def _timer_callback(self):
        self._read_keys()
        self._publish()


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleop()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
