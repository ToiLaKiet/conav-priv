import math
from contextlib import suppress

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from vtr_interfaces.msg import MappingStatus, MissionState, PlatformStatus


def stamp_ns(message):
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


class TeachTeleop(Node):
    def __init__(self):
        super().__init__("teach_teleop_node")
        self.linear_axis = self.declare_parameter("linear_axis", 1).value
        self.angular_axis = self.declare_parameter("angular_axis", 0).value
        self.enable_button = self.declare_parameter("enable_button", 9).value
        self.linear_scale = self.declare_parameter("linear_scale", 0.08).value
        self.angular_scale = self.declare_parameter("angular_scale", 0.4).value
        self.neutral = self.declare_parameter("neutral_threshold", 0.12).value
        self.joy_timeout = self.declare_parameter("joy_timeout_s", 0.3).value
        self.state_timeout = self.declare_parameter("state_timeout_s", 1.5).value
        if (
            min(self.linear_axis, self.angular_axis, self.enable_button) < 0
            or not all(math.isfinite(v) for v in (
                self.linear_scale, self.angular_scale, self.neutral,
                self.joy_timeout, self.state_timeout,
            ))
            or not 0 <= self.neutral < 1
            or min(self.joy_timeout, self.state_timeout) <= 0
        ):
            raise ValueError("Invalid joystick mapping, scale or timeout.")

        self.mission = None
        self.mapping = None
        self.platform = None
        self.last_joy_stamp = 0
        self.enable_after = 0
        self.armed = False
        self.moving = False
        self.publisher = self.create_publisher(Twist, "cmd_vel", 1)
        self.create_subscription(
            MissionState, "mission/state", self.on_mission,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(MappingStatus, "mapping/status", self.on_mapping, 1)
        self.create_subscription(PlatformStatus, "platform/status", self.on_platform, 1)
        self.create_subscription(
            Joy, "joy", self.on_joy, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        )
        self.create_timer(0.05, self.check_input)

    def fresh(self, stamp, timeout):
        age_ns = self.get_clock().now().nanoseconds - stamp
        return stamp > 0 and 0 <= age_ns < timeout * 1e9

    def stop(self, disarm=True):
        if disarm:
            self.armed = False
        if self.moving:
            self.publisher.publish(Twist())
            self.moving = False

    def on_mission(self, message):
        if self.mission is None or (message.session_id, message.mode) != (
            self.mission.session_id, self.mission.mode
        ):
            self.enable_after = stamp_ns(message)
            self.stop()
        self.mission = message
        self.check_input()

    def on_mapping(self, message):
        self.mapping = message
        self.check_input()

    def on_platform(self, message):
        self.platform = message
        self.check_input()

    def permitted(self):
        return (
            self.mission is not None and self.mission.mode == MissionState.TEACH
            and bool(self.mission.session_id)
            and self.mapping is not None and self.mapping.status == MappingStatus.RECORDING
            and (self.mapping.session_id, self.mapping.map_id, self.mapping.map_version)
            == (self.mission.session_id, self.mission.map_id, self.mission.map_version)
            and self.platform is not None and self.platform.ready
            and all(self.fresh(stamp_ns(msg), self.state_timeout)
                    for msg in (self.mission, self.mapping, self.platform))
        )

    def check_input(self):
        if not self.permitted() or not self.fresh(self.last_joy_stamp, self.joy_timeout):
            self.stop()

    def on_joy(self, message):
        stamp = stamp_ns(message)
        if (
            not self.permitted() or not self.fresh(stamp, self.joy_timeout)
            or stamp < self.enable_after or stamp <= self.last_joy_stamp
            or max(self.linear_axis, self.angular_axis) >= len(message.axes)
            or self.enable_button >= len(message.buttons)
        ):
            self.stop()
            return
        self.last_joy_stamp = stamp
        linear = message.axes[self.linear_axis]
        angular = message.axes[self.angular_axis]
        if not all(math.isfinite(axis) and -1 <= axis <= 1 for axis in (linear, angular)):
            self.stop()
            return
        neutral = max(abs(linear), abs(angular)) <= self.neutral
        if message.buttons[self.enable_button] != 1:
            self.stop()
            self.armed = neutral
            return
        if not self.armed:
            return
        if neutral:
            self.stop(disarm=False)
            return
        command = Twist()
        command.linear.x = linear * self.linear_scale if abs(linear) > self.neutral else 0.0
        command.angular.z = angular * self.angular_scale if abs(angular) > self.neutral else 0.0
        self.publisher.publish(command)
        self.moving = True


def main():
    rclpy.init()
    node = None
    try:
        node = TeachTeleop()
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            rclpy.spin(node)
    finally:
        if node is not None:
            if rclpy.ok():
                node.stop()
            node.destroy_node()
        rclpy.try_shutdown()
