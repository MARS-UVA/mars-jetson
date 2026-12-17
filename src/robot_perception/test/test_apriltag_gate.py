"""Exercise the gate callbacks without starting a camera or publishing to ROS."""

from concurrent.futures import ThreadPoolExecutor
import threading
from types import SimpleNamespace
from unittest.mock import Mock

from apriltag_msgs.msg import AprilTagDetection, AprilTagDetectionArray
from robot_perception.AprilTagGate import AprilTagGateNode
from robot_perception_interfaces.srv import AprilTagGate


def test_only_new_nonempty_camera_arrays_count():
    """Ignore closed-gate sightings and preserve each camera's original array."""
    ready = threading.Event()
    gate = SimpleNamespace(
        condition=threading.Condition(), remaining=0, results=[], publisher=Mock(),
        context=Mock(), get_parameter=Mock(return_value=SimpleNamespace(value=2)))
    gate.context.ok.side_effect = lambda: ready.set() or True
    orange = AprilTagDetectionArray(detections=[AprilTagDetection(id=7)])
    orange.header.frame_id = 'orange'
    blue = AprilTagDetectionArray(detections=[AprilTagDetection(id=4)])
    blue.header.frame_id = 'blue'
    empty = AprilTagDetectionArray()
    AprilTagGateNode.on_detection(gate, blue)
    with ThreadPoolExecutor(max_workers=1) as pool:
        result = pool.submit(
            AprilTagGateNode.on_request, gate, AprilTagGate.Request(), AprilTagGate.Response())
        try:
            assert ready.wait(2)
            for msg in (orange, empty, blue, orange):
                AprilTagGateNode.on_detection(gate, msg)
            assert result.result(timeout=2).success
        finally:
            gate.context.ok.side_effect = None
            gate.context.ok.return_value = False
    assert [call.args[0] for call in gate.publisher.publish.call_args_list] == [orange, blue]
