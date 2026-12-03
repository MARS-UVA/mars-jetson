"""Bridge and visualize the robot's blue and orange RGB-D sensors."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bridges = []
    for side in ('blue', 'orange'):
        prefix = f'/rgbd_{side}'
        bridges.extend([
            Node(
                package='ros_gz_bridge', executable='parameter_bridge',
                name=f'rgbd_{side}_points_bridge', output='screen',
                condition=UnlessCondition(LaunchConfiguration(f'disable_{side}')),
                arguments=[f'{prefix}/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked'],
                parameters=[{
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    # Clouds use X-forward, Y-left, Z-up; images retain optical frames.
                    'override_frame_id': f'rgbd_{side}_link',
                }],
            ),
            Node(
                package='ros_gz_bridge', executable='parameter_bridge',
                name=f'rgbd_{side}_bridge', output='screen',
                condition=UnlessCondition(LaunchConfiguration(f'disable_{side}')),
                parameters=[{
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'config_file': PathJoinSubstitution([
                        FindPackageShare('startup'), 'config', f'rgbd_{side}_bridge.yaml',
                    ]),
                }],
            ),
        ])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('disable_blue', default_value='false'),
        DeclareLaunchArgument('disable_orange', default_value='false'),
        DeclareLaunchArgument(
            'enable_rviz', default_value='true',
            description='Show the RGB-D or navigation RViz view',
        ),
        DeclareLaunchArgument(
            'rviz_config', default_value=PathJoinSubstitution([
                FindPackageShare('startup'), 'config', 'RGBDRViz.rviz',
            ]),
        ),
        Node(
            package='rviz2', executable='rviz2', name='rgbd_rviz', output='screen',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            condition=IfCondition(LaunchConfiguration('enable_rviz')),
        ),
        *bridges,
    ])
