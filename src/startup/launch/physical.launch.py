from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

from launch_ros.substitutions import FindPackageShare
from launch.actions import OpaqueFunction, GroupAction
from launch.conditions import IfCondition
from launch_ros.actions import SetParameter, SetRemap

def launch_rgbd_sync(context):
    if not IfCondition(LaunchConfiguration('rtabmap_sync')).evaluate(context):
        return []
    if not IfCondition(LaunchConfiguration('enable_rgbd')).evaluate(context):
        raise RuntimeError('rtabmap_sync requires enable_rgbd:=true')

    nodes = []
    for camera in ('blue', 'orange'):
        prefix = f'/rgbd_{camera}'
        nodes.append(Node(
            package='rtabmap_sync', executable='rgbd_sync',
            name=f'rgbd_{camera}_sync', output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time', default='false'),
                'approx_sync': True, 'approx_sync_max_interval': 0.02,
                'qos': 2, 'qos_camera_info': 2,
            }],
            remappings=[
                ('rgb/image', f'{prefix}/rgb/image_raw'),
                ('depth/image', f'{prefix}/stereo/image_raw'),
                ('rgb/camera_info', f'{prefix}/rgb/camera_info'),
                ('rgbd_image', f'{prefix}/rgbd_image'),
            ],
        ))
    nodes.append(Node(
        package='rtabmap_sync', executable='rgbdx_sync',
        name='rgbd_cameras_sync', output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time', default='false'),
            'rgbd_cameras': 2, 'approx_sync': True,
            'approx_sync_max_interval': 0.1, 'qos': 2,
        }],
        remappings=[
            ('rgbd_image0', '/rgbd_blue/rgbd_image'),
            ('rgbd_image1', '/rgbd_orange/rgbd_image'),
            ('rgbd_images', '/rgbd_images'),
        ],
    ))
    return nodes


def launch_rtabmap(context):
    if not IfCondition(LaunchConfiguration('enable_rtabmap')).evaluate(context):
        return []
    enable_rgbd = IfCondition(LaunchConfiguration('enable_rgbd')).evaluate(context)
    enable_lidar = IfCondition(LaunchConfiguration('enable_lidar')).evaluate(context)
    if not (enable_rgbd or enable_lidar):
        raise RuntimeError('enable_rtabmap requires enable_rgbd:=true or enable_lidar:=true')

    sync_rgbd = IfCondition(LaunchConfiguration('rtabmap_sync')).evaluate(context)
    if sync_rgbd and not enable_rgbd:
        raise RuntimeError('rtabmap_sync requires enable_rgbd:=true')
    
    rtabmap_config = (
        # -------------------------------------------------------------
        # Pure SLAM Graph with External Odometry (Point-LIO)
        # -------------------------------------------------------------
        '--Reg/Strategy 0 '                     # 0=Visual features (if camera enabled) or Graph-only
        '--Reg/Force3DoF true '
        '--Optimizer/Slam2D true '
        '--Rtabmap/PublishTf true '
        '--Rtabmap/TfDelay 0.05 '
        '--Rtabmap/DetectionRate 2.0 '
        '--Rtabmap/LoopThr 0.15 '
        '--RGBD/LinearUpdate 0.10 '             # Keyframe every 10cm
        '--RGBD/AngularUpdate 0.10 '            # Keyframe every ~6 deg
        # -------------------------------------------------------------
        # Occupancy Grid & 3D Costmap Generation from L2 LiDAR
        # -------------------------------------------------------------
        '--Grid/Sensor 2 '                      # 2 = Build grid directly from LiDAR scan_cloud
        '--Grid/3D true '
        '--Grid/FromDepth false '
        '--Grid/RangeMin 0.30 '
        '--Grid/RangeMax 8.0 '
        '--Grid/CellSize 0.05 '
        '--Grid/ClusterRadius 0.10 '
        '--Grid/GroundIsObstacle false '
        '--Grid/NormalsSegmentation true '
        '--Grid/MaxGroundAngle 20.0 '
        '--Grid/NormalK 20 '
        '--Grid/MaxGroundHeight 0.12 '
        '--Grid/MaxObstacleHeight 1.50 '
        # -------------------------------------------------------------
        # Footprint Clearing
        # -------------------------------------------------------------
        '--Grid/FootprintLength 1.80 '
        '--Grid/FootprintWidth 1.00 '
        '--Grid/FootprintHeight 0.60 '
        # -------------------------------------------------------------
        # Memory Caps
        # -------------------------------------------------------------
        '--Rtabmap/TimeThr 85.0 '
        '--Rtabmap/MemoryThr 0'
    )

    remappings = [
        ('odom', '/odom_corrected'),
        ('scan_cloud', '/unilidar/assembled_cloud_filtered'),
        ('/map', '/rtabmap/map'),
    ]
    if sync_rgbd:
        remappings.append(('rgbd_images', '/rgbd_images'))

    parameters = [{
        'use_sim_time': LaunchConfiguration('use_sim_time', default='false'),
        'frame_id': 'base_link',
        'map_frame_id': 'map',
        'odom_frame_id': 'odom',
        'publish_tf': True,
        'wait_for_transform': 0.5,

        # --- External Odometry (Point-LIO) + Deskewed LiDAR Cloud ---
        'subscribe_odom': True,
        'subscribe_odom_info': False,
        'subscribe_scan_cloud': enable_lidar,
        'subscribe_depth': False,
        'subscribe_rgb': False,
        'subscribe_rgbd': sync_rgbd,
        'rgbd_cameras': 0 if sync_rgbd else 1,

        # --- QoS Profiles ---
        'qos_odom': 1,
        'qos_scan_cloud': 1,
        'qos_rgbd': 2,

        # --- Synchronization ---
        'approx_sync': True,
        'approx_sync_max_interval': 0.15,
        'topic_queue_size': 1000,
        'sync_queue_size': 100,
    }]

    return [Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        parameters=parameters,
        remappings=remappings,
        arguments=rtabmap_config.split(),
    )]

def launch_nav2(context):
    if not IfCondition(LaunchConfiguration('enable_nav2')).evaluate(context):
        return []
    if not IfCondition(LaunchConfiguration('enable_rtabmap')).evaluate(context):
        raise RuntimeError('enable_nav2 requires enable_rtabmap:=true')
    # Resolve Nav2 packages only inside the enabled navigation launch.
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('robot_navigation'), 'launch', 'navigation.launch.py',
        ])),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time', default='false'),
            'odom_topic': '/odom_corrected',
            'enable_local_lidar': LaunchConfiguration('enable_local_lidar', default='false'),
        }.items(),
    )]


def generate_launch_description():
    # Load the robot description as a parameter, passed in from the parent launch file.
    robot_description = LaunchConfiguration('robot_description')
    color_cameras = LaunchConfiguration('color_cameras')
    controller_config = ParameterFile(
        PathJoinSubstitution([
            FindPackageShare("startup"),
            "config",
            "controllers.yaml"
        ]),
        allow_substs=True
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": ParameterValue(robot_description, value_type=str)},
            controller_config
        ],
        output="screen",
    )

    # Real cameras (v4l2_camera, H.264 via ffmpeg_image_transport). Hardware only:
    # Gazebo publishes the same topics from its image_bridge.
    cameras = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('startup'), 'launch', 'cameras.launch.py'])),
        launch_arguments={
            'robot_description': robot_description,
            'color_cameras': color_cameras,
        }.items()
    )

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('startup'), 'launch', 'lidar.launch.py']))
    )

    oakds = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('startup'), 'launch', 'oakd.launch.py']))
    )

    ld = LaunchDescription([
        controller_manager,
        cameras,
        lidar,
        oakds,
        OpaqueFunction(function=launch_rgbd_sync),
        OpaqueFunction(function=launch_rtabmap),
        OpaqueFunction(function=launch_nav2),
    ])
    return ld
