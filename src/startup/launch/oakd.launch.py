import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    config_file_blue = os.path.join(
        get_package_share_directory('startup'),
        'config',
        'oakd_params_blue.yaml'
    )

    config_file_orange = os.path.join(
        get_package_share_directory('startup'),
        'config',
        'oakd_params_orange.yaml'
    )

    return LaunchDescription([
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='rgbd_blue_static_tf',
            arguments=[
                '--x',
                '0.0',
                '--y',
                '-0.0',
                '--z',
                '0.0',
                '--roll',
                '-0.251799',
                '--pitch',
                '0.0',
                '--yaw',
                '0.0',
                '--frame-id',
                'front_camera_color_optical_frame',
                '--child-frame-id',
                'rgbd_blue_rgb_camera_optical_frame',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='rgbd_orange_static_tf',
            arguments=[
                '--x',
                '0.0',
                '--y',
                '-0.0',
                '--z',
                '0.0',
                '--roll',
                '-0.251799',
                '--pitch',
                '0.0',
                '--yaw',
                '0.0',
                '--frame-id',
                'rear_camera_color_optical_frame',
                '--child-frame-id',
                'rgbd_orange_rgb_camera_optical_frame',
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('depthai_ros_driver_v3'),
                    'launch',
                    'driver.launch.py',
                ])
            ]),
            launch_arguments={
                'params_file': config_file_blue,
                'name': 'rgbd_blue',
                'model_selection': 'exact'
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('depthai_ros_driver_v3'),
                    'launch',
                    'driver.launch.py',
                ])
            ]),
            launch_arguments={
                'params_file': config_file_orange,
                'name': 'rgbd_orange',
                'model_selection': 'exact'
            }.items(),
        ),
    ])
