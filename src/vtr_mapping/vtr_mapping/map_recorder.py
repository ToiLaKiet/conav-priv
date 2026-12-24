import math
import time
from contextlib import suppress

import cv2
import rclpy
import yaml
from cv_bridge import CvBridge, CvBridgeError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vtr_interfaces.msg import MappingStatus, MissionState

from .snapshot import SnapshotWriter


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class MapRecorder(Node):
    def __init__(self):
        super().__init__("map_recorder_node")
        self.map_root = self.declare_parameter("map_root", "~/.local/share/conavpriv/maps").value
        self.platform = self.declare_parameter("capture_platform", "unknown").value
        self.camera_profile = self.declare_parameter("camera_profile", "camera_rgb").value
        interval = self.declare_parameter("sample_interval_s", 2.0).value
        self.quality = self.declare_parameter("jpeg_quality", 95).value
        self.heartbeat_timeout = self.declare_parameter("heartbeat_timeout_s", 3.0).value
        self.camera_timeout = self.declare_parameter("camera_timeout_s", 3.0).value
        if (
            not math.isfinite(interval) or interval <= 0
            or not 1 <= self.quality <= 100
            or not math.isfinite(self.heartbeat_timeout) or self.heartbeat_timeout <= 0
            or not math.isfinite(self.camera_timeout) or self.camera_timeout <= 0
        ):
            raise ValueError("Invalid sampling interval, JPEG quality or heartbeat timeout.")
        self.interval_ns = int(interval * 1e9)
        self.bridge = CvBridge()
        self.writer = None
        self.session = None
        self.status = None
        self.last_heartbeat = None
        self.last_image_time = None
        self.start_stamp = 0
        self.publisher = self.create_publisher(MappingStatus, "mapping/status", 4)
        self.create_subscription(
            MissionState, "mission/state", self.on_mission,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(
            Image, "camera/image_raw", self.on_image,
            QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.create_timer(0.5, self.heartbeat)

    def publish_status(self, code, reason=""):
        session_id, map_id, map_version = self.session
        status = MappingStatus(
            session_id=session_id, map_id=map_id, map_version=map_version,
            status=code, reason=reason, node_count=len(self.writer.rows) if self.writer else 0,
        )
        self.status = status
        self.repeat_status()

    def repeat_status(self):
        if self.status is not None:
            self.status.header.stamp = self.get_clock().now().to_msg()
            self.publisher.publish(self.status)

    def heartbeat(self):
        if self.writer is not None:
            now = time.monotonic()
            if now - self.last_heartbeat >= self.heartbeat_timeout:
                self.fail("Mission heartbeat expired.")
                return
            if now - self.last_image_time >= self.camera_timeout:
                self.fail("No fresh camera frames during Teach.")
                return
            if self.writer.rows:
                self.publish_status(MappingStatus.RECORDING)
        elif self.session is not None:
            self.repeat_status()

    def on_mission(self, message):
        sent_at = stamp_ns(message.header.stamp)
        age_ns = self.get_clock().now().nanoseconds - sent_at
        if sent_at <= 0 or not 0 <= age_ns <= self.heartbeat_timeout * 1e9:
            return
        if message.mode not in (MissionState.TEACH, MissionState.SAVING):
            self.clear_session()
            return
        session = (message.session_id, message.map_id, message.map_version)
        self.last_heartbeat = time.monotonic()
        if session != self.session:
            self.clear_session()
            self.session = session
            if message.mode != MissionState.TEACH:
                self.fail("The recorder has no matching Teach session to save.")
                return
            self.start_stamp = sent_at
            self.last_image_time = self.last_heartbeat
            try:
                self.writer = SnapshotWriter(
                    self.map_root, message.map_id, message.map_version, self.platform,
                    self.camera_profile, self.interval_ns, self.quality,
                )
            except (OSError, ValueError) as exc:
                self.fail(str(exc))
            return
        if message.mode == MissionState.SAVING and self.writer is not None:
            try:
                path = self.writer.commit()
            except (OSError, ValueError, cv2.error, yaml.YAMLError) as exc:
                self.fail(str(exc))
                return
            self.publish_status(MappingStatus.SAVED, f"Saved snapshot to {path}")
            self.writer = None

    def on_image(self, message):
        if self.writer is None or time.monotonic() - self.last_heartbeat >= self.heartbeat_timeout:
            return
        stamp = stamp_ns(message.header.stamp)
        age_ns = self.get_clock().now().nanoseconds - stamp
        if (
            stamp < self.start_stamp or not 0 <= age_ns < self.camera_timeout * 1e9
            or (self.writer.latest is not None and stamp <= self.writer.latest[0])
        ):
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            self.writer.observe(stamp, frame, message.header.frame_id)
        except (OSError, ValueError, TypeError, CvBridgeError, cv2.error) as exc:
            self.fail(str(exc))
            return
        self.last_image_time = time.monotonic()
        if self.writer.rows and self.status is None:
            self.publish_status(MappingStatus.RECORDING)

    def fail(self, reason):
        self.get_logger().error(reason)
        self.publish_status(MappingStatus.FAILED, reason)
        self.clear_writer()

    def clear_writer(self):
        if self.writer is not None:
            self.writer.discard()
            self.writer = None

    def clear_session(self):
        self.clear_writer()
        self.session = None
        self.status = None


def main():
    rclpy.init()
    node = None
    try:
        node = MapRecorder()
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            rclpy.spin(node)
    finally:
        if node is not None:
            node.clear_session()
            node.destroy_node()
        rclpy.try_shutdown()
