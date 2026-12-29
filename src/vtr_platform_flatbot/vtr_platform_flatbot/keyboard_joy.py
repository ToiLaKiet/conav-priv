import os
import select
import sys
import termios
import time
import tty
from contextlib import suppress

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy


KEY_AXES = {
    b"w": (0.0, 1.0),
    b"s": (0.0, -1.0),
    b"a": (1.0, 0.0),
    b"d": (-1.0, 0.0),
}
NEUTRAL_AXES = (0.0, 0.0)
ENABLE_BUTTON = 9  # SDL left shoulder, as used by teach.yaml.
KEY_TIMEOUT_S = 0.2


class KeyboardJoy(Node):
    def __init__(self, terminal_fd):
        super().__init__("keyboard_joy_node")
        self.terminal_fd = terminal_fd
        self.axes = NEUTRAL_AXES
        self.expires_at = 0.0
        self.publisher = self.create_publisher(
            Joy, "joy", QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        )
        self.create_timer(0.05, self.poll_keyboard)

    def poll_keyboard(self):
        now = time.monotonic()
        if select.select([self.terminal_fd], [], [], 0)[0]:
            keys = os.read(self.terminal_fd, 4096)
            if not keys:
                raise EOFError
            self.axes = NEUTRAL_AXES if b" " in keys else KEY_AXES.get(keys[-1:], NEUTRAL_AXES)
            # Terminals report key repeats, so each event only enables a short pulse.
            self.expires_at = now + KEY_TIMEOUT_S
        if now >= self.expires_at:
            self.axes = NEUTRAL_AXES
        self.publish_joy(self.axes)

    def publish_joy(self, axes):
        message = Joy()
        message.header.stamp = self.get_clock().now().to_msg()
        message.axes = list(axes)
        message.buttons = [0] * (ENABLE_BUTTON + 1)
        message.buttons[ENABLE_BUTTON] = int(axes != NEUTRAL_AXES)
        self.publisher.publish(message)


def main():
    if not sys.stdin.isatty():
        raise SystemExit("keyboard_joy_node needs an interactive terminal.")

    terminal_fd = sys.stdin.fileno()
    settings = termios.tcgetattr(terminal_fd)
    rclpy.init()
    node = None
    try:
        node = KeyboardJoy(terminal_fd)
        print("w/s: forward/backward | a/d: turn | Space: stop | Ctrl+C: exit", flush=True)
        tty.setcbreak(terminal_fd)
        with suppress(KeyboardInterrupt, ExternalShutdownException, EOFError):
            rclpy.spin(node)
    finally:
        with suppress(termios.error):
            termios.tcsetattr(terminal_fd, termios.TCSAFLUSH, settings)
        if node is not None:
            if rclpy.ok():
                node.publish_joy(NEUTRAL_AXES)
            node.destroy_node()
        rclpy.try_shutdown()
