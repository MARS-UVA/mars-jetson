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

from pathlib import Path
from startup.marker_priors import ARENA_12X12_APRILTAG_PRIORS, ARENA_APRILTAG_PRIORS
import math
import tempfile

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

    # Only the dedicated hardware database is disposable. An explicit path
    # opts into persistence, including when resuming the last hardware run.
    saved_map = LaunchConfiguration('rtabmap_database_path', default='').perform(context).strip()
    ros_home = Path(context.environment.get('ROS_HOME') or '~/.ros').expanduser()
    database = Path(saved_map).expanduser() if saved_map else ros_home / 'rtabmap_hardware.db'

    marker_priors = LaunchConfiguration('rtabmap_marker_priors').perform(context).strip()
    arena_name = LaunchConfiguration('arena_name', default='').perform(context)
    if marker_priors == 'auto' and arena_name == 'ARENA_12X12':
        marker_priors = ARENA_12X12_APRILTAG_PRIORS
    elif marker_priors == 'auto':
        world_name = Path(LaunchConfiguration('choose_sim_map').perform(context)).name
        if world_name not in ARENA_APRILTAG_PRIORS:
            raise RuntimeError('Set rtabmap_marker_priors explicitly for a custom world')
        marker_priors = ARENA_APRILTAG_PRIORS[world_name]
    marker_optimizer = LaunchConfiguration('rtabmap_optimizer_strategy').perform(context)
    marker_config_path = ''
    if marker_priors:
        seen_ids = set()
        for marker_entry in marker_priors.split('|'):
            fields = marker_entry.split()
            if len(fields) != 7:
                raise RuntimeError(
                    'rtabmap_marker_priors entries must be "id x y z roll pitch yaw"'
                )
            try:
                marker_id = int(fields[0])
                pose_values = [float(value) for value in fields[1:]]
            except ValueError as error:
                raise RuntimeError(
                    'rtabmap_marker_priors must contain numeric values'
                ) from error
            if marker_id <= 0 or marker_id in seen_ids or not all(
                    math.isfinite(value) for value in pose_values):
                raise RuntimeError(
                    'rtabmap_marker_priors requires unique positive IDs and finite poses'
                )
            seen_ids.add(marker_id)
        if marker_optimizer not in ('1', '2'):
            raise RuntimeError('rtabmap_optimizer_strategy must be 1 (g2o) or 2 (GTSAM)')
        with tempfile.NamedTemporaryFile(
                mode='w', prefix='startup_rtabmap_marker_priors_', suffix='.ini',
                delete=False) as marker_config:
            marker_config.write(
                '[Core]\n'
                f'Optimizer\\Strategy = {marker_optimizer}\n'
                'Optimizer\\PriorsIgnored = false\n'
                # Keep observations on distinct nodes so repeated tag sightings
                # can trigger graph optimization and apply the surveyed prior.
                # Rehearsal can otherwise merge stationary frames into one node.
                'Mem\\RehearsalSimilarity = 1.0\n'
                'Marker\\PriorsVarianceLinear = 0.0025\n'
                'Marker\\PriorsVarianceAngular = 0.01\n'
                f'Marker\\Priors = {marker_priors}\n'
            )
            marker_config_path = marker_config.name
    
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
        # Level floor is at -0.0762 m in base_link. Allow 4.7 cm above it.
        '--Grid/MapFrameProjection false '
        '--Grid/MaxGroundHeight -0.0292 '
        '--Grid/MaxObstacleHeight 1.50 '
        # -------------------------------------------------------------
        # Footprint Clearing
        # -------------------------------------------------------------
        '--Grid/FootprintLength 1.80 '
        '--Grid/FootprintWidth 1.00 '
        '--Grid/FootprintHeight 0.60 '
        # -------------------------------------------------------------
        # Keep slow updates from evicting nodes that anchor the map to AprilTags.
        # -------------------------------------------------------------
        '--Rtabmap/TimeThr 0 '
        '--Rtabmap/MemoryThr 0 '
        # -------------------------------------------------------------
        # AprilTag Marker Priors
        # -------------------------------------------------------------
        '--Rtabmap/CreateIntermediateNodes false '
        '--RGBD/OptimizeMaxError 10.0 '
    )

    remappings = [
        ('odom', '/odom_corrected'),
        ('scan_cloud', '/unilidar/assembled_cloud_filtered'),
        ('/map', '/rtabmap/map'),
        # Remap the active input so raw camera arrays cannot bypass AprilTagGate.
        ('apriltag/detections', '/detections'),
        ('tag_detections', '~/unused_tag_detections'),
    ]
    if sync_rgbd:
        remappings.append(('rgbd_images', '/rgbd_images'))

    parameters = [{
        'use_sim_time': LaunchConfiguration('use_sim_time', default='false'),
        'database_path': ParameterValue(str(database), value_type=str),
        'delete_db_on_start': not saved_map,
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

        # --- Marker Priors ---
        'config_path': marker_config_path,
        'landmark_linear_variance': 0.0025,
        'landmark_angular_variance': 0.01,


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
            'robot_backend': LaunchConfiguration('robot_backend'),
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
