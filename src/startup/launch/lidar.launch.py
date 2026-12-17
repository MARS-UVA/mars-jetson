from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def lidar_cropbox_container():
    """Remove robot returns from the assembled hardware cloud before mapping."""
    def crop(name, config, source, destination):
        return ComposableNode(
            package='pcl_ros',
            plugin='pcl_ros::CropBox',
            name=name + '_crop_box_filter',
            parameters=[PathJoinSubstitution([
                FindPackageShare('startup'), 'config', 'cropboxes', config + '_cropbox.yaml',
            ])],
            remappings=[('input', '/unilidar/' + source), ('output', '/unilidar/' + destination)],
        )

    return ComposableNodeContainer(
        name='lidar_cropbox_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            crop('front_arm', 'front_arm', 'assembled_cloud', 'cloud_no_front_arm'),
            crop('front_arm_link', 'front_arm_link', 'cloud_no_front_arm',
                 'cloud_no_front_arm_link'),
            crop('rear_arm', 'rear_arm', 'cloud_no_front_arm_link', 'cloud_no_rear_arm'),
            crop('rear_arm_link', 'rear_arm_link', 'cloud_no_rear_arm',
                 'cloud_no_rear_arm_link'),
            crop('body', 'main_body', 'cloud_no_rear_arm_link', 'cloud_no_body'),
            crop('footprint', 'footprint', 'cloud_no_body', 'cloud_no_footprint'),
            crop('side', 'side', 'cloud_no_footprint', 'cloud_no_side'),
            crop('electronics_box', 'electronics_box', 'cloud_no_side',
                 'assembled_cloud_filtered'),
        ],
    )


def generate_launch_description():
    point_lio = FindPackageShare('point_lio')

    # Run unitree lidar
    unitree_lidar = Node(
        package='unitree_lidar_ros2',
        executable='unitree_lidar_ros2_node',
        name='unitree_lidar_ros2_node',
        output='screen',
        # The URDF owns the fixed IMU and cloud frames on the shared TF tree.
        remappings=[('/tf', '/unilidar/driver_tf')],
        parameters= [
                
                {'initialize_type': 2},
                {'work_mode': 0},
                {'use_system_timestamp': True},
                {'range_min': 0.0},
                {'range_max': 100.0},
                {'cloud_scan_num': 18},

                {'serial_port': '/dev/ttyACM0'},
                {'baudrate': 4000000},

                {'lidar_port': 6101},
                {'lidar_ip': '192.168.1.62'},
                {'local_port': 6201},
                {'local_ip': '192.168.1.2'},
                
                {'cloud_frame': "unilidar_lidar"},
                {'cloud_topic': "unilidar/cloud"},
                {'imu_frame': "unilidar_imu"},
                {'imu_topic': "unilidar/imu"},
                ]
    )

    point_cloud_assembler = Node(
        package='rtabmap_util',
        executable='point_cloud_assembler',
        name='point_cloud_assembler',
        output='screen',
        remappings=[
            ('/cloud', '/unilidar/cloud'),
            ('/assembled_cloud', '/unilidar/assembled_cloud'),
        ],
        parameters=[
            {'fixed_frame_id': 'odom'},
            {'frame_id': 'unilidar_lidar'},
            {'circular_buffer': True},
            {'assembling_time': 1.0},
            {'range_max': 30.0},
            {'range_min': 0.05},
        ]
    )

    point_lio_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('startup'), 'launch', 'correct_odom_unilidar_l2.launch.py'])
        ),
        launch_arguments={
            'rviz': 'false',
            'use_sim_time': 'false',
        }.items(),
    )

    return LaunchDescription([
        unitree_lidar,
        point_lio_launch,
        point_cloud_assembler,
        lidar_cropbox_container(),
    ])
