import math
from contextlib import suppress
from http.client import HTTPException

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, Imu, JointState, LaserScan

from vtr_platform_flatbot.local_agent import LocalAgent


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("Expected a finite number in Flatbot telemetry.")
    return float(value)


class FlatbotSensor(Node):
    def __init__(self, name, message_type, topic, rate, endpoint="/status", section=None):
        super().__init__(name)
        port = self.declare_parameter("agent_port", 8100).value
        timeout = self.positive_parameter("http_timeout_s", 0.12)
        rate = self.positive_parameter("poll_rate_hz", rate)
        if not 0 < port <= 65535:
            raise ValueError("agent_port must be between 1 and 65535.")
        self.agent = LocalAgent(port, timeout)
        self.endpoint = endpoint
        self.section = section
        self.publisher = self.create_publisher(message_type, topic, qos_profile_sensor_data)
        self.create_timer(1 / rate, self.poll)

    def positive_parameter(self, name, default):
        value = number(self.declare_parameter(name, default).value)
        if value <= 0.0:
            raise ValueError(f"{name} must be positive.")
        return value

    def frame_parameter(self, default):
        namespace = self.get_namespace().strip("/")
        frame = "/".join(filter(None, (namespace, default)))
        return self.declare_parameter("frame_id", frame).value

    def poll(self):
        try:
            data = self.agent.request("GET", self.endpoint)
            if self.section is not None:
                motor = data.get("motor")
                if isinstance(motor, dict) and motor.get("ok") is not True:
                    return
                data = data.get(self.section)
                if not isinstance(data, dict):
                    return
            message = self.to_message(data)
        except (HTTPException, OSError, TypeError, ValueError, OverflowError) as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=5.0)
            return
        if message is not None:
            message.header.stamp = self.get_clock().now().to_msg()
            self.publisher.publish(message)


class FlatbotImu(FlatbotSensor):
    def __init__(self):
        super().__init__("imu_node", Imu, "imu/data", 20.0, section="imu")
        self.frame_id = self.frame_parameter("imu_link")
        # The Flatbot MPU yaw is inverted relative to the ROS base yaw.
        self.yaw_sign = self.declare_parameter("yaw_sign", -1).value
        if self.yaw_sign not in (-1, 1):
            raise ValueError("yaw_sign must be -1 or 1.")

    def to_message(self, data):
        yaw = math.radians(self.yaw_sign * number(data.get("heading_deg")))
        rate = math.radians(self.yaw_sign * number(data.get("rate_dps")))
        message = Imu()
        message.header.frame_id = self.frame_id
        message.orientation.z = math.sin(yaw / 2)
        message.orientation.w = math.cos(yaw / 2)
        message.angular_velocity.z = rate
        # The firmware reports relative yaw and gyro Z only.
        message.orientation_covariance = [1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 0.1]
        message.angular_velocity_covariance = [1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 0.01]
        message.linear_acceleration_covariance[0] = -1.0
        return message


class FlatbotWheelEncoders(FlatbotSensor):
    def __init__(self):
        super().__init__("wheel_encoders_node", JointState, "joint_states", 20.0, section="odom")
        self.radians_per_tick = math.tau / self.positive_parameter("counts_per_rev", 2024.0)
        self.wheel_radius = self.positive_parameter("wheel_radius_m", 0.0325)
        self.joint_names = ["left_wheel_joint", "right_wheel_joint"]

    def to_message(self, data):
        return JointState(
            name=self.joint_names,
            position=[number(data.get(key)) * self.radians_per_tick for key in ("l", "r")],
            velocity=[number(data.get(key)) / self.wheel_radius for key in ("vl", "vr")],
        )


class FlatbotBattery(FlatbotSensor):
    def __init__(self):
        super().__init__("battery_node", BatteryState, "battery_state", 1.0, section="battery")

    def to_message(self, data):
        voltage = number(data.get("voltage"))
        percent = number(data.get("percent"))
        if voltage <= 0.0 or not 0.0 <= percent <= 100.0:
            raise ValueError("Invalid voltage or charge percentage in Flatbot battery telemetry.")
        current = data.get("current_a")
        return BatteryState(
            voltage=voltage, percentage=percent / 100.0, present=True,
            current=-number(current) if current is not None else math.nan,
            temperature=math.nan, charge=math.nan, capacity=math.nan, design_capacity=math.nan,
        )


class FlatbotLidar(FlatbotSensor):
    def __init__(self):
        super().__init__("lidar_node", LaserScan, "scan", 10.0, endpoint="/lidar")
        self.frame_id = self.frame_parameter("lidar_link")
        self.range_min = self.positive_parameter("range_min_m", 0.05)
        self.range_max = self.positive_parameter("range_max_m", 12.0)
        if self.range_max <= self.range_min:
            raise ValueError("range_max_m must exceed range_min_m.")
        forward = self.declare_parameter("forward_bin_deg", 0).value
        clockwise = self.declare_parameter("clockwise", True).value
        direction = -1 if clockwise else 1
        self.bins = [(forward + direction * angle) % 360 for angle in range(-180, 180)]
        self.last_timestamp = None

    def to_message(self, data):
        if data.get("present") is not True:
            return None
        timestamp = number(data.get("ts"))
        if timestamp == self.last_timestamp:
            return None
        ranges = data.get("ranges")
        intensities = data.get("inten", [])
        if not isinstance(ranges, list) or len(ranges) != 360:
            raise ValueError("Expected 360 Flatbot lidar ranges.")
        if not isinstance(intensities, list) or len(intensities) not in (0, 360):
            raise ValueError("Expected 360 lidar intensities or an empty list.")
        distances = [number(ranges[index]) / 1000.0 for index in self.bins]
        hz = number(data.get("hz", 0.0))
        message = LaserScan(
            angle_min=-math.pi, angle_max=math.radians(179), angle_increment=math.radians(1),
            scan_time=1.0 / hz if hz > 0.0 else 0.0,
            range_min=self.range_min, range_max=self.range_max,
            ranges=[distance if self.range_min <= distance <= self.range_max else math.nan
                    for distance in distances],
            intensities=[number(intensities[index]) for index in self.bins] if intensities else [],
        )
        message.header.frame_id = self.frame_id
        self.last_timestamp = timestamp
        return message


def spin_sensor(node_type):
    rclpy.init()
    node = None
    try:
        node = node_type()
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def main_imu():
    spin_sensor(FlatbotImu)


def main_wheel_encoders():
    spin_sensor(FlatbotWheelEncoders)


def main_battery():
    spin_sensor(FlatbotBattery)


def main_lidar():
    spin_sensor(FlatbotLidar)
