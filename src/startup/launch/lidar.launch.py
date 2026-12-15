from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    point_lio = FindPackageShare('point_lio')

    # Run unitree lidar
    unitree_lidar = Node(
        package='unitree_lidar_ros2',
        executable='unitree_lidar_ros2_node',
        name='unitree_lidar_ros2_node',
        output='screen',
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

    static_transform_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_lidar_tf',
        output='screen',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'unilidar_link',
            '--child-frame-id', 'unilidar_imu_initial',
        ],
    )

    return LaunchDescription([
        unitree_lidar,
        point_lio_launch,
        point_cloud_assembler,
        static_transform_publisher,
    ])
