import math
from contextlib import suppress
from uuid import uuid4

import cv2
import rclpy
import yaml
from feature_extractor import FeatureExtractor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from vtr_interfaces.msg import LocalizationBelief, LocalizationEstimate, MissionState
from vtr_mapping.snapshot import snapshot_path, validate_snapshot

from vtr_localization.bayesian_filter import DEFAULT_DELTA, DEFAULT_W_L, DEFAULT_W_U, BayesianRouteFilter


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


class Localizer(Node):
    def __init__(self):
        super().__init__("localizer_node")
        self.map_root = self.declare_parameter("map_root", "~/.local/share/conavpriv/maps").value
        map_id = self.declare_parameter("map_id", "").value
        map_version = self.declare_parameter("map_version", 1).value
        self.min_confidence = self.declare_parameter("min_confidence", 0.2).value
        self.motion_w_l = self.declare_parameter("motion_w_l", DEFAULT_W_L).value
        self.motion_w_u = self.declare_parameter("motion_w_u", DEFAULT_W_U).value
        self.measurement_delta = self.declare_parameter("measurement_delta", DEFAULT_DELTA).value
        self.route_filter = None
        self.teacher = None
        self.student = None
        self.map = None
        self.reference_images = []
        if not 0.0 < self.min_confidence <= 1.0:
            raise ValueError("min_confidence must be in (0, 1].")
        
        self.interval_ns = self.duration_parameter("observation_interval_s", 0.25)
        self.camera_timeout_ns = self.duration_parameter("camera_timeout_s", 1.5)
        self.mission_timeout_ns = self.duration_parameter("mission_timeout_s", 1.5)
        self.session = None
        self.last_header = None
        self.started_ns = 0
        self.map_loaded_ns = 0
        self.mission_stamp = 0
        self.preview = bool(map_id)
        self.estimate_pub = self.create_publisher(LocalizationEstimate, "localization/estimate", 4)
        self.belief_pub = self.create_publisher(LocalizationBelief, "localization/belief", 4)
        self.create_subscription(
            Image, "camera/image_raw", self.on_image,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.create_timer(0.5, self.check_timeout)
        if self.preview:
            self.activate((f"preview-{uuid4().hex}", map_id, map_version), self.now_ns())
        else:
            self.create_subscription(
                MissionState, "mission/state", self.on_mission,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )

    def duration_parameter(self, name, default):
        value = self.declare_parameter(name, default).value
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f"{name} must be positive and finite.")
        return int(value * 1e9)

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def on_mission(self, message):
        """Track a fresh REPEAT heartbeat and switch maps when the session changes."""
        stamp = stamp_ns(message.header)
        if stamp <= self.mission_stamp or not 0 <= self.now_ns() - stamp < self.mission_timeout_ns:
            return
        self.mission_stamp = stamp
        if message.mode != MissionState.REPEAT or not message.session_id:
            self.deactivate()
            return
        session = (message.session_id, message.map_id, message.map_version)
        if session != self.session:
            self.deactivate()
            self.activate(session, stamp)

    def activate(self, session, stamp):
        """Load the session's Teach snapshot and initialize its route filter."""
        self.session = session
        self.started_ns = stamp
        self.last_header = None
        self.reference_images = []
        _, map_id, map_version = session
        try:
            path = snapshot_path(self.map_root, map_id, map_version)
            images = validate_snapshot(path, (map_id, map_version))
            print(f"Loaded {len(images)} reference images from map {map_id}/{map_version}.")
            self.route_filter = BayesianRouteFilter(
                len(images), self.motion_w_l, self.motion_w_u, delta=self.measurement_delta,
            )
        except (OSError, ValueError, cv2.error, yaml.YAMLError) as exc:
            self.route_filter = None
            self.get_logger().error(f"Could not load map {map_id}/{map_version}: {exc}")
            self.publish(LocalizationEstimate.LOST)
            return
        self.reference_images = images
        self.map_loaded_ns = self.now_ns()
        self.get_logger().info(
            f"Loaded map {map_id}/{map_version} with {len(self.reference_images)} reference images."
        )
        self.publish(LocalizationEstimate.INITIALIZING)

    def deactivate(self):
        if self.session is not None:
            self.mark_lost()
            self.session = None
            self.reference_images = []
            self.route_filter = None
            self.feature_extractor = None

    def observation_distances(self, message):
        """Compute an L2 embedding distance from the camera image to each map image.

        Return distances in self.reference_images order, which matches node ID
        order. Return None while the place recognition method is unavailable.
        """
        image = message.image
        feature = self.feature_extractor.extract_features(image)
        pass

    def on_image(self, message):
        """Localize a fresh camera frame and publish the estimate and belief.

        Pass the observation distances to the Bayesian filter. Publish the
        most probable node as the current location when its confidence meets
        the threshold. Preserve the camera frame's header in both topics.
        """
        if self.route_filter is None:
            return
        stamp = stamp_ns(message.header)
        if stamp <= 0 or stamp < self.started_ns or not 0 <= self.now_ns() - stamp < self.camera_timeout_ns:
            return
        if self.last_header is not None and stamp - stamp_ns(self.last_header) < self.interval_ns:
            return
        self.last_header = message.header
        distances = self.observation_distances(message)
        if self.check_timeout():
            return
        if distances is None:
            self.publish(LocalizationEstimate.INITIALIZING)
            return
        try:
            probabilities = self.route_filter.update_distances(distances)
        except (TypeError, ValueError) as exc:
            self.get_logger().warning(f"Invalid observation distances: {exc}", throttle_duration_sec=5.0)
            self.mark_lost()
            return
        if probabilities is None:
            self.publish(LocalizationEstimate.INITIALIZING)
            return
        node_id = int(probabilities.argmax())
        confidence = float(probabilities[node_id])
        if confidence >= self.min_confidence:
            self.publish(LocalizationEstimate.VALID, node_id, confidence, probabilities.tolist())
        else:
            self.publish(LocalizationEstimate.LOST, confidence=confidence, probabilities=probabilities.tolist())

    def check_timeout(self):
        """Return whether missing or stale inputs prevent a valid estimate."""
        if self.session is None:
            return True
        now = self.now_ns()
        if not self.preview and not 0 <= now - self.mission_stamp < self.mission_timeout_ns:
            self.deactivate()
            return True
        if self.route_filter is None:
            self.publish(LocalizationEstimate.LOST)
            return True
        # Allow time to load the map before the first frame in the camera queue.
        if self.last_header is None:
            if 0 <= now - self.map_loaded_ns < self.camera_timeout_ns:
                self.publish(LocalizationEstimate.INITIALIZING)
            else:
                self.mark_lost()
            return True
        if not 0 <= now - stamp_ns(self.last_header) < self.camera_timeout_ns:
            self.mark_lost()
            return True
        return False

    def mark_lost(self):
        if self.route_filter is not None:
            self.route_filter.reset()
        self.publish(LocalizationEstimate.LOST)

    def publish(self, status, node_id=-1, confidence=0.0, probabilities=None):
        """Publish the estimate and belief for the current session and frame."""
        session_id, map_id, map_version = self.session
        identity = {
            "header": self.last_header if self.last_header is not None else Header(),
            "session_id": session_id, "map_id": map_id, "map_version": map_version,
        }
        self.estimate_pub.publish(LocalizationEstimate(
            **identity, current_node_id=node_id, confidence=confidence, status=status,
        ))
        probabilities = probabilities if probabilities is not None else []
        self.belief_pub.publish(LocalizationBelief(
            **identity, node_ids=list(range(len(probabilities))), probabilities=probabilities,
        ))


def main():
    rclpy.init()
    node = None
    try:
        node = Localizer()
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
