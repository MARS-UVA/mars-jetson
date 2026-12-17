import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, IfElseSubstitution, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    ros2_control_params_file = os.path.join(
        get_package_share_directory("startup"),
        "config",
        "controllers.yaml"
    )

    teleop = Node(
        package='teleop',
        executable='teleop',
        name='teleop',
        output='screen',
        parameters=[{
            'linear_axis': 'left_y',
            'turn_axis': 'left_x_inverted',
            'full_forward_magnitude': 0.6,
            'turn_speed_scale': 2.0,
            'deadband': 0.05
        }],
        arguments=['--ros-args', '--log-level', 'WARN'],
        respawn=True
    )
    dig = Node(
        package='robot_actions',
        executable='dig_node',
        name='dig_node',
        output='screen',
        parameters=[{
            'actuator_speed_aerial': 1.0,
            'actuator_speed_ground': 0.75,
            'dig_speed': 0.75,
            'dig_time': 3.0,
            'actuator_extend_length_aerial': 0.69,
            'actuator_extend_length_ground': 0.9,
            'actuator_raise_target': 0.6,
        }],
        respawn=True
    )
    dump = Node(
        package='robot_actions',
        executable='dump_node',
        name='dump_node',
        output='screen',
        parameters=[{
            'dump_speed': 1.0,
            'drive_speed': 0.25,
            'dump_time': 6.0,
            'move_time': 6.0,
        }],
        respawn=True
    )
    controller = Node(
        package='robot_controller',
        executable='robot_controller',
        name='robot_controller',
        output='screen',
        arguments=['--ros-args', '--log-level', 'WARN'],
        respawn=True
    )
    control_config = os.path.join(
        get_package_share_directory('robot_super_intelligence'), 'config', 'control.yaml')
    command_mux = Node(
        package='twist_mux',
        executable='twist_mux',
        name='command_mux',
        remappings=[('cmd_vel_out', 'cmd_vel')],
        parameters=[control_config],
        output='screen',
        respawn=True,
    )
    in_gazebo = PythonExpression([
        "'", LaunchConfiguration('robot_backend', default='serial'), "' == 'gazebo'"])
    odom_topic = IfElseSubstitution(
        in_gazebo,
        if_value='/ground_truth/odom',
        else_value='/odom_corrected',
    )
    spin = Node(
        package='robot_actions',
        executable='spin',
        name='robot_spin',
        parameters=[{'odom_topic': ParameterValue(odom_topic, value_type=str)}],
        output='screen',
    )
    drive_straight = Node(
        package='robot_actions',
        executable='drive_straight',
        parameters=[{
            'odom_topic': ParameterValue(odom_topic, value_type=str),
            'use_sim_time': ParameterValue(in_gazebo, value_type=bool),
        }],
        output='screen',
    )
    raise_arms = Node(
        package='robot_actions',
        executable='raise_arms',
        output='screen',
        respawn=True,
    )
    empty_drums = Node(
        package='robot_actions',
        executable='empty_drums',
        output='screen',
        respawn=True,
    )
    with open(control_config, encoding='utf-8') as config_file:
        arm_config = yaml.safe_load(config_file)['/**/arm_drum_mux']['ros__parameters']
    arm_drum_mux = Node(
        package='topic_tools',
        executable='mux',
        name='arm_drum_mux',
        arguments=[arm_config['output_topic'], *arm_config['input_topics']],
        parameters=[control_config],
        output='screen',
        respawn=True,
    )
    state_manager = Node(
        package='robot_super_intelligence',
        executable='state_manager',
        name='robot_super_intelligence',
        parameters=[control_config],
        output='screen',
        respawn=True,
    )
    # Old WebRTC streamers. Cameras now reach the dashboard as H.264 topics over
    # rosbridge; this stays available with legacy_webrtc:=true until it is removed.
    gstreamer = IncludeLaunchDescription(
      PythonLaunchDescriptionSource([os.path.join(
         get_package_share_directory('gstreamer'), 'gstreamer_launch.py')]),
      condition=IfCondition(LaunchConfiguration('legacy_webrtc', default='false')),
    )

    twist_stamper = Node(
        package='twist_stamper',
        executable='twist_stamper',
        name='twist_stamper',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(PythonExpression([
                "'", LaunchConfiguration('robot_backend', default='serial'),
                "' == 'gazebo'",
            ]), value_type=bool),
        }],
        respawn=True,
        remappings=[
            ('/cmd_vel_in', '/cmd_vel'),
            ('/cmd_vel_out', '/base_controller/cmd_vel')
        ]
    )
    
    # front_arm_cropbox_config = os.path.join(
    #     get_package_share_directory('startup'),
    #     'config',
    #     'cropboxes',
    #     'front_arm_cropbox.yaml'
    # )
    
    # rear_arm_cropbox_config = os.path.join(
    #     get_package_share_directory('startup'),
    #     'config',
    #     'cropboxes',
    #     'rear_arm_cropbox.yaml'
    # )

    # front_arm_link_cropbox_config = os.path.join(
    #     get_package_share_directory('startup'),
    #     'config',
    #     'cropboxes',
    #     'front_arm_link_cropbox.yaml'
    # )
    # rear_arm_link_cropbox_config = os.path.join(
    #     get_package_share_directory('startup'),
    #     'config',
    #     'cropboxes',
    #     'rear_arm_link_cropbox.yaml'
    # )

    # main_body_cropbox_config = os.path.join(
    #     get_package_share_directory('startup'),
    #     'config',
    #     'cropboxes',
    #     'main_body_cropbox.yaml'
    # )
    
    # lidar_cropbox = ComposableNodeContainer(
    #     name='lidar_cropbox_container',
    #     namespace='',
    #     package='rclcpp_components',
    #     executable='component_container',
    #     composable_node_descriptions=[
    #         ComposableNode(
    #             package='pcl_ros',
    #             plugin='pcl_ros::CropBox',
    #             name='rear_arm_crop_box_filter',
    #             remappings=[
    #                 ('/input', '/unilidar/cloud_no_front_arm_link'),
    #                 ('/output', '/unilidar/cloud_no_rear_arm')
    #             ],
    #             parameters=[rear_arm_cropbox_config]
    #         ),
    #         ComposableNode(
    #             package='pcl_ros',
    #             plugin='pcl_ros::CropBox',
    #             name='body_crop_box_filter',
    #             remappings=[
    #                 ('/input', '/unilidar/cloud_no_rear_arm_link'),
    #                 ('/output', '/unilidar/assembled_cloud_filtered')
    #             ],
    #             parameters=[main_body_cropbox_config]
    #         ),
    #         ComposableNode(
    #             package='pcl_ros',
    #             plugin='pcl_ros::CropBox',
    #             name='front_arm_link_crop_box_filter',
    #             remappings=[
    #                 ('/input', '/unilidar/cloud_no_front_arm'),
    #                 ('/output', '/unilidar/cloud_no_front_arm_link')
    #             ],
    #             parameters=[front_arm_link_cropbox_config]
    #         ),
    #         ComposableNode(
    #             package='pcl_ros',
    #             plugin='pcl_ros::CropBox',
    #             name='rear_arm_link_crop_box_filter',
    #             remappings=[
    #                 ('/input', '/unilidar/cloud_no_rear_arm'),
    #                 ('/output', '/unilidar/cloud_no_rear_arm_link')
    #             ],
    #             parameters=[rear_arm_link_cropbox_config]
    #         ),
    #         ComposableNode(
    #             package='pcl_ros',
    #             plugin='pcl_ros::CropBox',
    #             name='front_arm_crop_box_filter',
    #             remappings=[
    #                 ('/input', '/unilidar/assembled_cloud'),
    #                 ('/output', '/unilidar/cloud_no_front_arm')
    #             ],
    #             parameters=[front_arm_cropbox_config]
    #         )
    #     ]
    # )
    
    # front_rgbd_cropbox_config = os.path.join(
    #     get_package_share_directory('startup'), 'config', 'cropboxes', 'front_arm_cropbox_rgbd.yaml',
    # )
    # rear_rgbd_cropbox_config = os.path.join(
    #     get_package_share_directory('startup'), 'config', 'cropboxes', 'rear_arm_cropbox_rgbd.yaml',
    # )
    
    # rgbd_cropbox = ComposableNodeContainer(
    #     name='rgbd_cropbox_container',
    #     namespace='',
    #     package='rclcpp_components',
    #     executable='component_container_mt',
    #     composable_node_descriptions=[
    #         ComposableNode(
    #             package='pcl_ros',
    #             plugin='pcl_ros::CropBox',
    #             name='rgbd_rear_crop_box_filter',
    #             remappings=[
    #                 ('/input', '/rgbd_orange/rgbd/points'),
    #                 ('/output', '/rgbd_orange/points_no_arm_drum'),
    #             ],
    #             parameters=[rear_rgbd_cropbox_config]
    #         ),
    #         ComposableNode(
    #             package='pcl_ros',
    #             plugin='pcl_ros::CropBox',
    #             name='rgbd_rear_arm_link_crop_box_filter',
    #             remappings=[
    #                 ('/input', '/rgbd_orange/points_no_arm_drum'),
    #                 ('/output', '/rgbd_orange/points_no_rear_arm'),
    #             ],
    #             parameters=[rear_arm_link_cropbox_config]
    #         ),
    #         ComposableNode(
    #             package='pcl_ros',
    #             plugin='pcl_ros::CropBox',
    #             name='rgbd_rear_body_crop_box_filter',
    #             remappings=[
    #                 ('/input', '/rgbd_orange/points_no_rear_arm'),
    #                 ('/output', '/rgbd_orange/points_filtered'),
    #             ],
    #             parameters=[main_body_cropbox_config]
    #         ),
    #         ComposableNode(
    #             package='pcl_ros',
    #             plugin='pcl_ros::CropBox',
    #             name='rgbd_front_crop_box_filter',
    #             remappings=[
    #                 ('/input', '/rgbd_blue/rgbd/points'),
    #                 ('/output', '/rgbd_blue/points_no_arm_drum'),
    #             ],
    #             parameters=[front_rgbd_cropbox_config]
    #         ),
    #         ComposableNode(
    #             package='pcl_ros',
    #             plugin='pcl_ros::CropBox',
    #             name='rgbd_front_arm_link_crop_box_filter',
    #             remappings=[
    #                 ('/input', '/rgbd_blue/points_no_arm_drum'),
    #                 ('/output', '/rgbd_blue/points_no_front_arm'),
    #             ],
    #             parameters=[front_arm_link_cropbox_config]
    #         ),
    #         ComposableNode(
    #             package='pcl_ros',
    #             plugin='pcl_ros::CropBox',
    #             name='rgbd_front_body_crop_box_filter',
    #             remappings=[
    #                 ('/input', '/rgbd_blue/points_no_front_arm'),
    #                 ('/output', '/rgbd_blue/points_filtered'),
    #             ],
    #             parameters=[main_body_cropbox_config]
    #         ),
    #     ]
    # )
    
    apriltag_config = os.path.join(
        get_package_share_directory('startup'), 'config', 'apriltag.yaml')
    apriltag_blue = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        name='apriltag_node',
        remappings=[
            ('image_rect', IfElseSubstitution(
                in_gazebo, if_value='/rgbd_blue/color/image_raw',
                else_value='/rgbd_blue/rgb/image_raw')),
            ('camera_info', IfElseSubstitution(
                in_gazebo, if_value='/rgbd_blue/camera_info',
                else_value='/rgbd_blue/rgb/camera_info')),
            ('/detections', '/apriltag/detections'),
        ],
        parameters=[
            apriltag_config,
            {'use_sim_time': ParameterValue(in_gazebo, value_type=bool)},
        ],
        output='screen',
    )

    apriltag_orange = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        name='apriltag_orange',
        remappings=[
            ('image_rect', IfElseSubstitution(
                in_gazebo, if_value='/rgbd_orange/color/image_raw',
                else_value='/rgbd_orange/rgb/image_raw')),
            ('camera_info', IfElseSubstitution(
                in_gazebo, if_value='/rgbd_orange/camera_info',
                else_value='/rgbd_orange/rgb/camera_info')),
            ('/detections', '/apriltag/detections'),
        ],
        parameters=[
            apriltag_config,
            {'use_sim_time': ParameterValue(in_gazebo, value_type=bool)},
        ],
        output='screen',
    )

    apriltaggate = Node(
        
        package='robot_perception',
        executable="AprilTagGate",
        name="apriltag_service_node",
        parameters=[{
            "send_detections" : 100,
        }],
        output="screen",
    )
    
    # Lets the control station open the gate for a few seconds (std_msgs only,
    # so rosbridge needs no robot_perception_interfaces).
    apriltaggatetrigger = Node(
        package='startup',
        executable='apriltag_gate_trigger',
        name='apriltag_gate_trigger',
        output='screen',
    )

    apriltaggateclient = Node(
        package='robot_perception',
        executable='AprilTagClient',
        name="apriltag_client_node",
        output="screen"
    )

    controllers = [
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "--controller-manager",
                ["/", "controller_manager"],
                '--param-file',
                ros2_control_params_file,
            ],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "base_controller",
                "--controller-manager",
                ["/", "controller_manager"],
                '--param-file',
                ros2_control_params_file,
            ],
            namespace="/",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "arm_drum_controller",
                "--controller-manager",
                ["/", "controller_manager"],
                '--param-file',
                ros2_control_params_file,
            ],
            namespace="/"
        )
    ]


    return LaunchDescription([
        teleop, 
        dig,
        dump,
        controller,
        command_mux,
        spin,
        drive_straight,
        raise_arms,
        empty_drums,
        arm_drum_mux,
        state_manager,
        gstreamer,
        twist_stamper,
        apriltag_blue,
        apriltag_orange,
        apriltaggate,
        apriltaggateclient,
        apriltaggatetrigger,
        *controllers
    ])
