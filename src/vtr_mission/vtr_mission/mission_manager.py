import time
from contextlib import suppress
from uuid import uuid4

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger
from vtr_interfaces.msg import MappingStatus, MissionState
from vtr_interfaces.srv import StartTeach, StopTeach
from vtr_mapping.snapshot import snapshot_path


class MissionManager(Node):
    def __init__(self):
        super().__init__("mission_manager_node")
        self.map_root = self.declare_parameter("map_root", "~/.local/share/conavpriv/maps").value
        self.recording_timeout = self.declare_parameter("recording_timeout_s", 5.0).value
        self.saving_timeout = self.declare_parameter("saving_timeout_s", 120.0).value
        if min(self.recording_timeout, self.saving_timeout) <= 0:
            raise ValueError("Mission timeouts must be positive.")
        self.state = MissionState(mode=MissionState.IDLE, target_node_id=-1)
        self.last_status_time = time.monotonic()
        self.publisher = self.create_publisher(
            MissionState, "mission/state",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(MappingStatus, "mapping/status", self.on_mapping_status, 4)
        self.create_service(StartTeach, "teach/start", self.start_teach)
        self.create_service(StopTeach, "teach/stop", self.stop_teach)
        self.create_service(Trigger, "mission/stop", self.abort_mission)
        self.create_timer(0.5, self.heartbeat)
        self.publish_state()

    def publish_state(self):
        self.state.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.state)

    def enter_idle(self):
        self.state = MissionState(mode=MissionState.IDLE, target_node_id=-1)
        self.publish_state()

    def heartbeat(self):
        if self.state.mode != MissionState.IDLE:
            timeout = self.saving_timeout if self.state.mode == MissionState.SAVING else self.recording_timeout
            if time.monotonic() - self.last_status_time >= timeout:
                self.get_logger().error(f"Recorder timed out for session {self.state.session_id}.")
                self.enter_idle()
                return
        self.publish_state()

    def start_teach(self, request, response):
        if self.state.mode != MissionState.IDLE:
            response.reason = "A Teach session is already active."
            return response
        try:
            target = snapshot_path(self.map_root, request.map_id, request.map_version)
            if target.exists() or target.is_symlink():
                raise FileExistsError(f"Snapshot already exists: {target}")
        except (OSError, ValueError) as exc:
            response.reason = str(exc)
            return response
        self.state = MissionState(
            mode=MissionState.TEACH, session_id=uuid4().hex, map_id=request.map_id,
            map_version=request.map_version, target_node_id=-1,
        )
        self.last_status_time = time.monotonic()
        self.publish_state()
        response.accepted = True
        response.session_id = self.state.session_id
        response.reason = "Waiting for the recorder to receive its first frame."
        return response

    def stop_teach(self, request, response):
        if self.state.mode != MissionState.TEACH or request.session_id != self.state.session_id:
            response.reason = "No matching active Teach session."
            return response
        self.state.mode = MissionState.SAVING
        self.last_status_time = time.monotonic()
        self.publish_state()
        response.accepted = True
        response.reason = "Saving snapshot. Wait for mapping/status."
        return response

    def abort_mission(self, _request, response):
        self.enter_idle()
        response.success = True
        response.message = "Mission stopped."
        return response

    def on_mapping_status(self, message):
        if self.state.mode == MissionState.IDLE or (
            message.session_id, message.map_id, message.map_version
        ) != (self.state.session_id, self.state.map_id, self.state.map_version):
            return
        if message.status == MappingStatus.RECORDING and self.state.mode == MissionState.TEACH:
            self.last_status_time = time.monotonic()
        if message.status == MappingStatus.FAILED:
            self.get_logger().error(message.reason)
            self.enter_idle()
        if message.status == MappingStatus.SAVED and self.state.mode == MissionState.SAVING:
            self.get_logger().info(message.reason)
            self.enter_idle()


def main():
    rclpy.init()
    node = None
    try:
        node = MissionManager()
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
