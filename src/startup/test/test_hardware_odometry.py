"""Check the hardware odometry launch without connecting to a sensor."""

from pathlib import Path
import runpy

from launch import LaunchContext
from launch_ros.actions import Node
import yaml


def test_adapter_owns_corrected_odometry():
    """Keep raw IMU odometry and TF separate from the shared robot topics."""
    path = Path(__file__).resolve().parents[1] / 'launch' / 'correct_odom_unilidar_l2.launch.py'
    description = runpy.run_path(str(path))['generate_launch_description']()
    context = LaunchContext()
    context.launch_configurations['ros_namespace'] = '/'
    nodes = [action for action in description.entities if isinstance(action, Node)]
    mapping, = [node for node in nodes if node.node_package == 'point_lio']
    adapter, = [node for node in nodes if node.node_package == 'robot_odometry']
    assert adapter.node_executable == 'point_lio_adapter'

    mapping._perform_substitutions(context)
    adapter._perform_substitutions(context)
    assert not adapter.expanded_remapping_rules
    assert dict(mapping.expanded_remapping_rules) == {
        '/odom_corrected': '/point_lio/odom',
        '/tf': '/point_lio/tf',
    }
    filename, _ = mapping._Node__expanded_parameter_arguments[-1]
    params = yaml.safe_load(Path(filename).read_text())['/laserMapping']['ros__parameters']
    assert params['odom_only'] is True
    assert params['odom_header_frame_id'] == 'point_lio_odom'
    assert params['odom_child_frame_id'] == 'unilidar_imu'
