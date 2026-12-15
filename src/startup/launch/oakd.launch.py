import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_file_blue = os.path.join(
        get_package_share_directory('startup'),
        'config',
        'oakd_params_blue.yaml',
    )

    config_file_orange = os.path.join(
        get_package_share_directory('startup'),
        'config',
        'oakd_params_orange.yaml',
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('depthai_ros_driver_v3'),
                    'launch',
                    'driver_as_part_of_a_robot.launch.py',
                ])
            ]),
            launch_arguments={
                'params_file': config_file_blue,
                'name': 'rgbd_blue',
                'parent_frame': 'front_camera_color_frame',
                'model_selection': 'exact',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('depthai_ros_driver_v3'),
                    'launch',
                    'driver_as_part_of_a_robot.launch.py',
                ])
            ]),
            launch_arguments={
                'params_file': config_file_orange,
                'name': 'rgbd_orange',
                'parent_frame': 'rear_camera_color_frame',
                'model_selection': 'exact',
            }.items(),
        ),
    ])
