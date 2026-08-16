import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


MOTION_DIRECTIONS = {
    "w": (1.0, 0.0, 0.0),
    "s": (-1.0, 0.0, 0.0),
    "a": (0.0, 1.0, 0.0),
    "d": (0.0, -1.0, 0.0),
    "q": (0.0, 0.0, 1.0),
    "e": (0.0, 0.0, -1.0),
}


def velocity_for_key(key: str, linear_speed: float, angular_speed: float):
    direction = MOTION_DIRECTIONS[key]
    return (
        direction[0] * linear_speed,
        direction[1] * linear_speed,
        direction[2] * angular_speed,
    )


def key_has_expired(
    now: float,
    last_keypress_at: float,
    key_is_repeating: bool,
    initial_timeout: float,
    repeat_timeout: float,
) -> bool:
    timeout = repeat_timeout if key_is_repeating else initial_timeout
    return now - last_keypress_at >= timeout


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__("keyboard_teleop")
        self.declare_parameter("cmd_vel_topic", "cmd_vel")
        self.declare_parameter("publish_rate", 20.0)
        self.declare_parameter("linear_speed", 0.08)
        self.declare_parameter("angular_speed", 0.40)
        self.declare_parameter("initial_key_timeout", 0.75)
        self.declare_parameter("repeat_key_timeout", 0.18)

        topic = self.get_parameter("cmd_vel_topic").value
        self.publisher = self.create_publisher(Twist, topic, 10)

        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self._active_key = None
        self._last_keypress_at = 0.0
        self._key_is_repeating = False
        self._settings = None
        self._interactive = sys.stdin.isatty()

        if self._interactive:
            self._settings = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
            cbreak_settings = termios.tcgetattr(sys.stdin)
            cbreak_settings[3] &= ~termios.ISIG
            termios.tcsetattr(sys.stdin, termios.TCSANOW, cbreak_settings)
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
w/s : hold to move forward/backward (0.08 m/s)
a/d : hold to move left/right (0.08 m/s)
q/e : hold to rotate counterclockwise/clockwise (0.40 rad/s)
release motion key : stop (detected from terminal key repeat)
space or x : stop immediately
one motion key at a time
CTRL-C : quit
"""

    def _restore_terminal(self):
        if self._settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._settings)
            self._settings = None

    def _read_keys(self):
        if not self._interactive:
            return

        while select.select([sys.stdin], [], [], 0.0)[0]:
            key = os.read(sys.stdin.fileno(), 1).decode(errors="ignore").lower()
            self._handle_key(key)

    def _handle_key(self, key: str):
        if key in MOTION_DIRECTIONS:
            now = time.monotonic()
            self._key_is_repeating = self._active_key == key
            self._active_key = key
            self._last_keypress_at = now
            self.vx, self.vy, self.wz = velocity_for_key(
                key,
                float(self.get_parameter("linear_speed").value),
                float(self.get_parameter("angular_speed").value),
            )
        elif key in (" ", "x"):
            self._stop()
        elif key == "\x03":
            self._stop()
            self._publish()
            raise KeyboardInterrupt
        else:
            return

        print(f"\rvx={self.vx:+.2f} m/s  vy={self.vy:+.2f} m/s  wz={self.wz:+.2f} rad/s", end="", flush=True)

    def _stop(self):
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self._active_key = None
        self._key_is_repeating = False

    def _publish(self):
        msg = Twist()
        msg.linear.x = self.vx
        msg.linear.y = self.vy
        msg.angular.z = self.wz
        self.publisher.publish(msg)

    def _timer_callback(self):
        self._read_keys()
        if self._active_key is not None and key_has_expired(
            time.monotonic(),
            self._last_keypress_at,
            self._key_is_repeating,
            float(self.get_parameter("initial_key_timeout").value),
            float(self.get_parameter("repeat_key_timeout").value),
        ):
            self._stop()
            print(
                f"\rvx={self.vx:+.2f} m/s  vy={self.vy:+.2f} m/s  wz={self.wz:+.2f} rad/s",
                end="",
                flush=True,
            )
        self._publish()


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
