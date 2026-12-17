"""Check both AprilTag detector inputs and the mapping gate."""

from pathlib import Path
import runpy

from launch import LaunchContext
from launch_ros.actions import Node
import pytest
import yaml


LAUNCH = Path(__file__).resolve().parents[1] / 'launch'


@pytest.mark.parametrize('backend', ['serial', 'canivore', 'gazebo'])
def test_camera_detectors(backend):
    """Use each camera's own timestamped image and calibration."""
    ctx = LaunchContext()
    ctx.launch_configurations.update(robot_backend=backend, ros_namespace='/')
    actions = runpy.run_path(str(LAUNCH / 'robot.launch.py'))['generate_launch_description']()
    nodes = [node for node in actions.entities if isinstance(node, Node)]
    detectors = [node for node in nodes if node.node_executable == 'apriltag_node']
    assert len(detectors) == 2
    assert sum(node.node_executable == 'AprilTagGate' for node in nodes) == 1
    for node, side in zip(detectors, ('blue', 'orange')):
        node._perform_substitutions(ctx)
        prefix = f'/rgbd_{side}'
        sim = backend == 'gazebo'
        assert dict(node.expanded_remapping_rules) == {
            'image_rect': prefix + ('/color/image_raw' if sim else '/rgb/image_raw'),
            'camera_info': prefix + ('/camera_info' if sim else '/rgb/camera_info'),
            '/detections': '/apriltag/detections',
        }
        filename, _ = node._Node__expanded_parameter_arguments[0]
        params = yaml.safe_load(Path(filename).read_text())['/**']['ros__parameters']
        assert params['family'] == '36h11'
        assert params['size'] == 0.136
    assert detectors[0].node_name != detectors[1].node_name
