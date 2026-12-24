from contextlib import suppress

import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image


class OakCamera(Node):
    def __init__(self):
        super().__init__("camera_node")
        self.width = self.declare_parameter("width", 640).value
        self.height = self.declare_parameter("height", 360).value
        self.fps = self.declare_parameter("fps", 10.0).value
        default_frame = "/".join(filter(None, (self.get_namespace().strip("/"), "oak_rgb_optical_frame")))
        self.frame_id = self.declare_parameter("frame_id", default_frame).value or default_frame
        if min(self.width, self.height, self.fps) <= 0:
            raise ValueError("Camera dimensions and FPS must be positive.")
        self.bridge = CvBridge()
        self.publisher = self.create_publisher(
            Image, "camera/image_raw", QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        )

    def poll(self, queue, depthai):
        frame = queue.tryGet()
        if frame is None:
            return
        now = self.get_clock().now()
        age = depthai.Clock.now() - frame.getTimestamp()
        capture_ns = max(0, now.nanoseconds - max(0, int(age.total_seconds() * 1e9)))
        message = self.bridge.cv2_to_imgmsg(frame.getCvFrame(), encoding="bgr8")
        message.header.frame_id = self.frame_id
        message.header.stamp = Time(nanoseconds=capture_ns, clock_type=now.clock_type).to_msg()
        self.publisher.publish(message)


def main():
    import depthai as dai

    rclpy.init()
    node = None
    try:
        node = OakCamera()
        with dai.Pipeline() as pipeline:
            camera = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
            output = camera.requestOutput(
                (node.width, node.height), type=dai.ImgFrame.Type.BGR888i, fps=node.fps
            )
            queue = output.createOutputQueue(maxSize=1, blocking=False)
            pipeline.start()
            node.get_logger().info(f"OAK-D publishing {node.width}x{node.height} bgr8.")
            timer = node.create_timer(0.5 / node.fps, lambda: node.poll(queue, dai))
            try:
                with suppress(KeyboardInterrupt, ExternalShutdownException):
                    rclpy.spin(node)
            finally:
                timer.cancel()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
