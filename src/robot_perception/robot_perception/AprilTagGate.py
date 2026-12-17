"""Forward fresh AprilTag observations from either camera during a gate request."""

import threading

from apriltag_msgs.msg import AprilTagDetectionArray
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from robot_perception_interfaces.srv import AprilTagGate


class AprilTagGateNode(Node):
    """Serve one detection batch at a time while accepting both camera streams."""

    def __init__(self):
        super().__init__('AprilTagGate')
        self.declare_parameter('send_detections', 100)
        self.condition = threading.Condition()
        self.remaining = 0
        self.results = []
        self.publisher = self.create_publisher(AprilTagDetectionArray, '/detections', 10)
        self.create_subscription(
            AprilTagDetectionArray, '/apriltag/detections', self.on_detection, 10)
        # A waiting service must leave the subscription free to deliver its batch.
        self.services_group = MutuallyExclusiveCallbackGroup()
        self.create_service(
            AprilTagGate, '/AprilTagGate', self.on_request, callback_group=self.services_group)

    def on_detection(self, msg):
        """Forward a complete array, retaining the source camera frame and timestamp."""
        if not msg.detections:
            return
        with self.condition:
            if self.remaining == 0:
                return
            self.publisher.publish(msg)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            for tag in msg.detections:
                corners = ' '.join(
                    f'{i}:({pt.x}, {pt.y})' for i, pt in enumerate(tag.corners, 1))
                self.results.append(
                    f'Family: {tag.family}ID: {tag.id} at {stamp} seconds since startup | '
                    f'position: x: {tag.centre.x}y: {tag.centre.y}| corners: {corners}')
            self.remaining -= 1
            if self.remaining == 0:
                self.condition.notify()

    def on_request(self, request, response):
        """Count only nonempty arrays received while this request is active."""
        with self.condition:
            self.results.clear()
            self.remaining = self.get_parameter('send_detections').value
            if self.remaining <= 0:
                self.remaining = 0
                return response
            while self.remaining and self.context.ok():
                self.condition.wait(timeout=0.25)
            response.success = self.remaining == 0
            response.data = ''.join(self.results)
            return response


def main(args=None):
    """Spin the gate with separate workers for requests and incoming images."""
    rclpy.init(args=args)
    node = AprilTagGateNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
        executor.shutdown()
        node.destroy_node()


if __name__ == '__main__':
    main()
