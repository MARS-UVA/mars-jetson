"""Publish base odometry from stock Point-LIO and the fixed L2 mount."""

from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_odometry(context):
    """Wire one IMU source to Point-LIO and preserve the shared odometry output."""
    source = LaunchConfiguration('point_lio_imu', default='oak_ekf').perform(context)
    if source not in ('oak_ekf', 'l2'):
        raise ValueError(f'Unknown Point-LIO IMU source {source!r}')
    nodes = []
    # Node parameters, including those from the YAML configuration file
    laser_mapping_params = [
        PathJoinSubstitution([
            FindPackageShare('startup'),
            'config', 'point_lio_params.yaml'
        ]),
        {
            'use_imu_as_input': False,  # Change to True to use IMU as input of Point-LIO
            'prop_at_freq_of_imu': True,
            'check_satu': True,
            'init_map_size': 10,
            'point_filter_num': 1,  # Options: 1, 3
            'space_down_sample': True,
            'filter_size_surf': 0.1,  # Options: 0.5, 0.3, 0.2, 0.15, 0.1
            'filter_size_map': 0.1,  # Options: 0.5, 0.3, 0.15, 0.1
            'cube_side_length': 1000.0,  # Option: 1000
            'runtime_pos_log_enable': False,  # Option: True
            'odom_only': True,
            'odom_header_frame_id': 'point_lio_odom',
            'odom_child_frame_id': 'unilidar_imu',
        }
    ]
    if source == 'oak_ekf':
        nodes.append(Node(package='robot_odometry', executable='oak_imu_ekf', output='screen'))
        laser_mapping_params.append(PathJoinSubstitution([
            FindPackageShare('startup'), 'config', 'point_lio_oak_ekf.yaml',
        ]))

    # Point-LIO publishes both odometry and TF. Only the adapter may publish
    # corrected base motion on the shared topics.
    laser_mapping_node = Node(
        package='point_lio',
        executable='pointlio_mapping',
        name='laserMapping',
        output='screen',
        parameters=laser_mapping_params,
        remappings=[
            ('/odom_corrected', '/point_lio/odom'),
            ('/tf', '/point_lio/tf'),
        ],
    )
    adapter = Node(
        package='robot_odometry',
        executable='point_lio_adapter',
        output='screen',
    )
    return nodes + [laser_mapping_node, adapter]


def generate_launch_description():
    """Create the hardware Point-LIO launch."""
    return LaunchDescription([OpaqueFunction(function=launch_odometry)])
