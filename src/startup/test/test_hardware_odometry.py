"""Check the hardware odometry launch without connecting to a sensor."""

from pathlib import Path
import runpy

from launch import LaunchContext
import pytest
import yaml


@pytest.mark.parametrize('source', [None, 'l2'])
def test_adapter_owns_corrected_odometry(source):
    """Keep raw IMU odometry and TF separate from the shared robot topics."""
    path = Path(__file__).resolve().parents[1] / 'launch' / 'correct_odom_unilidar_l2.launch.py'
    launch = runpy.run_path(str(path))
    context = LaunchContext()
    context.launch_configurations['ros_namespace'] = '/'
    if source:
        context.launch_configurations['point_lio_imu'] = source
    nodes = launch['launch_odometry'](context)
    mapping, = [node for node in nodes if node.node_package == 'point_lio']
    adapter, = [node for node in nodes if node.node_executable == 'point_lio_adapter']
    assert sum(node.node_executable == 'oak_imu_ekf' for node in nodes) == (source is None)

    mapping._perform_substitutions(context)
    adapter._perform_substitutions(context)
    assert not adapter.expanded_remapping_rules
    assert dict(mapping.expanded_remapping_rules) == {
        '/odom_corrected': '/point_lio/odom',
        '/tf': '/point_lio/tf',
    }
    params = {}
    for filename, _ in mapping._Node__expanded_parameter_arguments:
        groups = yaml.safe_load(Path(filename).read_text())
        for key in ('/**', '/laserMapping'):
            params.update(groups.get(key, {}).get('ros__parameters', {}))
    assert params['odom_only'] is True
    assert params['odom_header_frame_id'] == 'point_lio_odom'
    assert params['odom_child_frame_id'] == 'unilidar_imu'
    topic = params.get('common.imu_topic', params['common']['imu_topic'])
    assert topic == ('/unilidar/imu' if source == 'l2' else '/imu/oak_fused')
    if source is None:
        assert params['mapping.extrinsic_T'] == pytest.approx([0.007698, 0.014655, -0.00667])
