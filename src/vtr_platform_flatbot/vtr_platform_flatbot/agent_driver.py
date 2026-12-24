import json
import math
import time
from contextlib import suppress
from http.client import HTTPConnection, HTTPException

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from vtr_interfaces.msg import PlatformStatus


class LocalAgent:
    def __init__(self, port, timeout):
        self.port = port
        self.timeout = timeout

    def request(self, method, path, payload=None):
        connection = HTTPConnection("127.0.0.1", self.port, timeout=self.timeout)
        try:
            headers = {"Content-Type": "application/json"} if payload is not None else {}
            body = json.dumps(payload, allow_nan=False) if payload is not None else None
            connection.request(method, path, body=body, headers=headers)
            response = connection.getresponse()
            if response.status != 200:
                raise OSError(f"Flatbot agent returned HTTP {response.status} for {path}.")
            result = json.loads(response.read(64 * 1024))
            if not isinstance(result, dict) or result.get("ok") is not True:
                raise OSError(f"Flatbot agent did not accept {path}.")
            return result
        finally:
            connection.close()


class FlatbotAgentDriver(Node):
    def __init__(self):
        super().__init__("robot_driver_node")
        port = self.declare_parameter("agent_port", 8100).value
        http_timeout = self.declare_parameter("http_timeout_s", 0.12).value
        self.command_timeout = self.declare_parameter("command_timeout_s", 0.35).value
        self.linear_limit = self.declare_parameter("linear_limit", 0.08).value
        self.angular_limit = self.declare_parameter("angular_limit", 0.4).value
        if not 0 < port <= 65535 or not all(
            math.isfinite(value) and value > 0
            for value in (http_timeout, self.command_timeout, self.linear_limit, self.angular_limit)
        ):
            raise ValueError("Invalid Flatbot agent port, timeout or velocity limits.")

        self.agent = LocalAgent(port, http_timeout)
        self.last_command = 0.0
        self.last_ready = float("-inf")
        self.needs_stop = False
        self.publisher = self.create_publisher(PlatformStatus, "platform/status", 1)
        self.create_subscription(Twist, "cmd_vel", self.on_command, 1)
        self.create_timer(0.5, self.poll_status)
        self.create_timer(0.05, self.watchdog)

    def publish_status(self, ready, reason=""):
        msg = PlatformStatus(ready=ready, reason=reason)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(msg)

    def unavailable(self, reason):
        self.last_ready = float("-inf")
        self.publish_status(False, reason)

    def poll_status(self):
        try:
            status = self.agent.request("GET", "/status")
            motor = status.get("motor")
            if not isinstance(motor, dict) or motor.get("ok") is not True:
                raise OSError("Flatbot agent reports the Pico link is unavailable.")
            if self.needs_stop and (
                self.last_ready == float("-inf")
                or time.monotonic() - self.last_command >= self.command_timeout
            ):
                self.stop()
                if self.needs_stop:
                    return
        except (OSError, ValueError, HTTPException) as exc:
            self.unavailable(str(exc))
            self.stop()
            return
        self.last_ready = time.monotonic()
        self.publish_status(True)

    def on_command(self, command):
        linear = command.linear.x
        angular = command.angular.z
        if (
            not math.isfinite(linear) or not math.isfinite(angular)
            or abs(linear) > self.linear_limit or abs(angular) > self.angular_limit
            or any((command.linear.y, command.linear.z, command.angular.x, command.angular.y))
            or not (linear or angular)
            or time.monotonic() - self.last_ready >= 1.0
        ):
            self.stop()
            return
        self.last_command = time.monotonic()
        self.needs_stop = True
        try:
            self.agent.request("POST", "/drive_twist", {"v": linear, "w": angular})
        except (OSError, ValueError, HTTPException) as exc:
            self.unavailable(str(exc))
            self.stop()

    def stop(self):
        if not self.needs_stop:
            return
        try:
            self.agent.request("POST", "/stop", {})
        except (OSError, ValueError, HTTPException) as exc:
            self.unavailable(str(exc))
        else:
            self.needs_stop = False

    def watchdog(self):
        if time.monotonic() - self.last_command >= self.command_timeout:
            self.stop()


def main():
    rclpy.init()
    node = None
    try:
        node = FlatbotAgentDriver()
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            rclpy.spin(node)
    finally:
        if node is not None:
            if rclpy.ok():
                node.stop()
            elif node.needs_stop:
                with suppress(OSError, ValueError, HTTPException):
                    node.agent.request("POST", "/stop", {})
            node.destroy_node()
        rclpy.try_shutdown()
