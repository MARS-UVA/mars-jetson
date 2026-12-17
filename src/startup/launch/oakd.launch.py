"""Launch both hardware cameras and their point cloud self-filters."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def camera_filters(camera, arm):
    """Remove the visible drum, arm link and chassis in their own TF frames."""
    prefix = f'/rgbd_{camera}/'

    def crop(name, config, source, destination):
        return ComposableNode(
            package='pcl_ros',
            plugin='pcl_ros::CropBox',
            name=f'rgbd_{name}_crop_box_filter',
            parameters=[PathJoinSubstitution([
                FindPackageShare('startup'), 'config', 'cropboxes', config + '.yaml',
            ])],
            remappings=[('input', prefix + source), ('output', prefix + destination)],
        )

    return [
        crop(arm, f'{arm}_arm_cropbox_rgbd', 'rgbd/points', 'points_no_arm_drum'),
        crop(f'{arm}_arm_link', f'{arm}_arm_link_cropbox',
             'points_no_arm_drum', f'points_no_{arm}_arm'),
        crop(f'{arm}_body', 'main_body_cropbox', f'points_no_{arm}_arm', 'points_filtered'),
    ]


def generate_launch_description():
    """Start independent blue and orange filter chains alongside the OAK-D drivers."""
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
        ComposableNodeContainer(
            name='rgbd_cropbox_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container_mt',
            composable_node_descriptions=[
                *camera_filters('blue', 'front'),
                *camera_filters('orange', 'rear'),
            ],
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
