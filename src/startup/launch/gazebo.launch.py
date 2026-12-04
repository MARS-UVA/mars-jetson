# Copyright 2024 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from launch import LaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, GroupAction, LogInfo
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    AndSubstitution, Command, EnvironmentVariable, FindExecutable, IfElseSubstitution,
    LaunchConfiguration, NotSubstitution, PathJoinSubstitution, PythonExpression,
)

from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node, SetParameter, SetRemap
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
from startup.marker_priors import ARENA_APRILTAG_PRIORS
import os
from pathlib import Path
import math
import tempfile


def enabled_cameras(context):
    if LaunchConfiguration('robot_model', default='software_robot').perform(context) != 'software_robot':
        return []
    return [side for side in ('blue', 'orange')
            if not IfCondition(LaunchConfiguration(f'disable_{side}', default='false')).evaluate(context)]


def launch_rgbd_sync(context):
    if not IfCondition(LaunchConfiguration('enable_rtabmap')).evaluate(context):
        return []

    nodes = []
    cameras = enabled_cameras(context)
    for camera in cameras:
        prefix = f'/rgbd_{camera}'
        nodes.append(Node(
            package='rtabmap_sync', executable='rgbd_sync',
            name=f'rgbd_{camera}_sync', output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'approx_sync': True, 'approx_sync_max_interval': 0.02,
                'qos': 2, 'qos_camera_info': 2,
            }],
            remappings=[
                ('rgb/image', f'{prefix}/color/image_raw'),
                ('depth/image', f'{prefix}/depth/image_raw'),
                ('rgb/camera_info', f'{prefix}/camera_info'),
                ('rgbd_image', f'{prefix}/rgbd_image'),
            ],
        ))
    if len(cameras) < 2:
        return nodes
    nodes.append(Node(
        package='rtabmap_sync', executable='rgbdx_sync',
        name='rgbd_cameras_sync', output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'rgbd_cameras': 2, 'approx_sync': True,
            'approx_sync_max_interval': 0.02, 'qos': 2,
            'qos_camera_info': 2, 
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
    enable_lidar = IfCondition(LaunchConfiguration('enable_lidar')).evaluate(context)
    cameras = enabled_cameras(context)
    if not cameras and not enable_lidar:
        raise RuntimeError('RTAB-Map requires a camera or enable_lidar:=true')

    marker_priors = LaunchConfiguration('rtabmap_marker_priors').perform(context).strip()
    if marker_priors == 'auto':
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
                'Marker\\PriorsVarianceLinear = 0.000001\n'
                'Marker\\PriorsVarianceAngular = 0.000001\n'
                f'Marker\\Priors = {marker_priors}\n'
            )
            marker_config_path = marker_config.name

    rtabmap_args = ''
    if enable_lidar:
        rtabmap_args = (
            '-d '
            # Avoid the RTAB-Map intermediate-node weight error in this LiDAR setup.
            '--Rtabmap/CreateIntermediateNodes false '
            '--Reg/Strategy 1 '
            '--RGBD/ProximityBySpace true --Grid/Sensor 0 '
            # Updated CAD tire radius 0.16894 - axle Z 0.05715 gives
            # ground Z ~-0.112 m in base_link. Allow ~5 cm floor tolerance.
            '--Grid/NormalsSegmentation false --Grid/MaxGroundHeight -0.06 '
            '--Grid/MapFrameProjection false --Grid/GroundIsObstacle false '
            # Remove body returns from occupancy grids in blue-forward base_link axes.
            '--Grid/FootprintLength 1.80 --Grid/FootprintWidth 0.76 '
            '--Grid/FootprintHeight 0.50 '
            '--Icp/VoxelSize 0.05 --Icp/PointToPlane true'
        )
    elif marker_priors:
        rtabmap_args = '-d --Rtabmap/CreateIntermediateNodes false'
    if len(cameras) == 2:
        rtabmap_args += ' --Vis/EstimationType 0'

    # Resolve the optional package only when RTAB-Map is requested.
    rtabmap = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('rtabmap_launch'), 'launch', 'rtabmap.launch.py',
        ])),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'frame_id': 'base_link',
            'visual_odometry': 'false' if enable_lidar else 'true',
            'icp_odometry': 'true' if enable_lidar else 'false',
            'depth': 'false',
            'subscribe_rgb': 'false',
            'subscribe_rgbd': 'true' if cameras else 'false',
            **({'rgbd_topic': f'/rgbd_{cameras[0]}/rgbd_image'} if len(cameras) == 1 else {}),
            'rgbd_sync': 'false',
            'subscribe_scan_cloud': 'true' if enable_lidar else 'false',
            'scan_cloud_topic': '/unilidar/cloud_filtered',
            'publish_tf_odom': 'true',
            'vo_frame_id': 'odom',
            'odom_topic': '/rtabmap/icp_odom' if enable_lidar else '/rtabmap/visual_odom',
            'rtabmap_args': rtabmap_args,
            'cfg': marker_config_path,
            'tag_topic': '/detections', 
            'tag_linear_variance': '0.0025',
            'tag_angular_variance': '0.01',
            'approx_sync': 'true',
            'qos': '2',
            'rtabmap_viz': NotSubstitution(LaunchConfiguration('no_gui', default='false')),
            'rviz': 'false',
        }.items(),
    )
    # Zero selects the aggregated RGBDImages message; one selects RGBDImage.
    # Apply the same input to mapping, visualization and RGB-D odometry.
    input_actions = [
        SetParameter(name='rgbd_cameras', value=0 if len(cameras) == 2 else 1),
    ]
    if len(cameras) == 2:
        input_actions.append(SetRemap(src='rgbd_images', dst='/rgbd_images'))
    return [GroupAction(actions=[*input_actions, rtabmap])]


def generate_launch_description():
    # Launch Arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default=True)
    robot_model = LaunchConfiguration('robot_model', default='software_robot')
    software_model = PythonExpression(["'", robot_model, "' == 'software_robot'"])

    os.environ['GAZEBO_MODEL_PATH'] = f"$GAZEBO_MODEL_PATH:{get_package_share_directory('startup')}/models"
    # Nodes important for running the simulation and controlling the robot
    # Center the robot in the assumed 2 x 2 m starting zone.
    # Spawn height/orientation come from the selected model's CAD bounds.
    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description', '-name',
                   IfElseSubstitution(software_model, if_value='Bruno', else_value=robot_model),
                   '-allow_renaming', 'true',
                    '-x', PythonExpression([
                        "'0.95' if '", LaunchConfiguration('choose_sim_map'),
                        "' == 'arena_ucf.world' else '1.0'"]),
                    '-y', PythonExpression([
                        "'0.735' if '", LaunchConfiguration('choose_sim_map'),
                        "' == 'arena_ucf.world' else '1.0'"]),
                    '-z', PythonExpression([
                        "{'software_robot': 0.16, 'front_loader': 0.201, 'ground_drum': 0.322}['",
                        robot_model, "']"]),
                    '-Y', PythonExpression([
                        "{'software_robot': 0.0, 'front_loader': -1.57079632679, 'ground_drum': 1.57079632679}['",
                        robot_model, "']"])],
    )

    # Bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        output='screen',
    )

    lidar_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='lidar_bridge',
        condition=IfCondition(AndSubstitution(software_model, LaunchConfiguration('enable_lidar'))),
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '/unilidar/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/unilidar/cloud/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked'
        ],
        remappings=[
            ('/unilidar/cloud/points', '/unilidar/cloud')
        ],
        output='screen'
    )

    camera_bridges = []
    for side, camera in (('blue', 'front_camera'), ('orange', 'rear_camera')):
        camera_bridges.extend([
            Node(
                package='ros_gz_image', executable='image_bridge',
                name=f'{camera}_image_bridge',
                arguments=[f'/{camera}/image_raw'],
                condition=IfCondition(AndSubstitution(
                    software_model, NotSubstitution(LaunchConfiguration(f'disable_{side}')))),
                parameters=[{
                    'qos': 'sensor_data', 'use_sim_time': use_sim_time,
                    # Keep dashboard H.264 settings aligned with cameras.launch.py.
                    **{f'{camera}.image_raw.ffmpeg.{key}': value for key, value in {
                        'encoder': 'libx264',
                        'encoder_av_options': 'preset:superfast,tune:zerolatency,profile:baseline',
                        'gop_size': 30, 'bit_rate': 300000, 'qmax': 40,
                    }.items()},
                }],
                output='screen',
            ),
            Node(
                package='ros_gz_bridge', executable='parameter_bridge',
                name=f'{camera}_info_bridge',
                arguments=[f'/{camera}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
                condition=IfCondition(AndSubstitution(
                    software_model, NotSubstitution(LaunchConfiguration(f'disable_{side}')))),
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen',
            ),
        ])

    mock_actuator_feedback = Node(
        package='startup',
        executable='actuator_position_feedback',
        name='actuator_position_feedback',
        condition=IfCondition(software_model),
        parameters=[PathJoinSubstitution([
            FindPackageShare('startup'), 'config',
            'actuator_feedback.yaml']), {'use_sim_time': use_sim_time}],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=[
            '-d', PathJoinSubstitution([FindPackageShare('startup'), 'config', 'robot.rviz']),
            '-f', IfElseSubstitution(software_model, if_value='frame_assembly', else_value='root'),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=UnlessCondition(LaunchConfiguration('no_gui')),
    )

    ld = LaunchDescription([
        DeclareLaunchArgument(
            'robot_model', default_value='software_robot',
            choices=['software_robot', 'front_loader', 'ground_drum'],
            description='Robot to spawn; front_loader and ground_drum are CAD exports awaiting simulation integration',
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'no_gui', default_value='false',
            description='Run simulation without Gazebo, RViz, or RTAB-Map windows',
        ),
        DeclareLaunchArgument(
            'enable_rviz', default_value=NotSubstitution(LaunchConfiguration('no_gui')),
            description='Show the RGB-D or navigation RViz view',
        ),
        DeclareLaunchArgument(
            'rviz_config', default_value=PathJoinSubstitution([
                FindPackageShare('startup'), 'config', 'RGBDRViz.rviz',
            ]),
            description='RViz configuration for mapping or navigation',
        ),
        DeclareLaunchArgument(
            'enable_rtabmap', default_value='false',
            description='Run RTAB-Map with the enabled RGB-D and LiDAR sensors',
        ),
        DeclareLaunchArgument(
            'rtabmap_database_path', default_value='/tmp/rgbd_visual_test.db',
            description='RTAB-Map database to save or resume',
        ),
        DeclareLaunchArgument(
            'rtabmap_marker_priors',
            default_value='auto',
            description='AprilTag poses: auto for bundled world, empty to disable, or id x y z roll pitch yaw separated by |',
        ),
        DeclareLaunchArgument(
            'rtabmap_optimizer_strategy', default_value='1',
            description='RTAB-Map graph optimizer: 1=g2o, 2=GTSAM (required for marker priors)',
        ),
        DeclareLaunchArgument(
            'disable_blue', default_value='false',
            description='Disable the blue/front simulated cameras (also set in robot_description)',
        ),
        DeclareLaunchArgument(
            'disable_orange', default_value='false',
            description='Disable the orange/rear simulated cameras (also set in robot_description)',
        ),
        DeclareLaunchArgument(
            'enable_lidar', default_value=LaunchConfiguration('enable_rtabmap'),
            description='Bridge the optional simulated LiDAR (also enable it in robot_description)',
        ),
        DeclareLaunchArgument(
            'choose_sim_map', default_value='arena_nasa.world',
            description='Choose the Gazebo world to load (arena_nasa.world, arena_nasa_copy.world, arena_nasa_copy2.world, or arena_nasa_copy3.world)',
        ),
        LogInfo(
            msg=['Spawning ', robot_model, ' as a CAD export; sensors and controllers are not integrated yet.'],
            condition=UnlessCondition(software_model),
        ),
        OpaqueFunction(function=launch_rgbd_sync),
        OpaqueFunction(function=launch_rtabmap),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('startup'), 'launch', 'rgbd_sim.launch.py',
            ])),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'rviz_config': LaunchConfiguration('rviz_config'),
                'enable_rviz': LaunchConfiguration('enable_rviz'),
                'disable_blue': LaunchConfiguration('disable_blue'),
                'disable_orange': LaunchConfiguration('disable_orange'),
            }.items(),
            condition=IfCondition(software_model),
        ),
        mock_actuator_feedback,
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=[PathJoinSubstitution([FindPackageShare('startup'), 'models'])]
        ),
        bridge,
        lidar_bridge,
        *camera_bridges,
        # Launch gazebo environment
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [PathJoinSubstitution([FindPackageShare('ros_gz_sim'),
                                       'launch',
                                       'gz_sim.launch.py'])]),
            launch_arguments=[('gz_args', [
                    IfElseSubstitution(
                        LaunchConfiguration('no_gui'),
                        if_value=' -s --headless-rendering -r -v 1 ',
                        else_value=' -r -v 1 ',
                    ),
                    PathJoinSubstitution([
                        FindPackageShare('startup'),
                        'world',
                        LaunchConfiguration('choose_sim_map'),
                    ])
            ])]
        ),
        gz_spawn_entity,
        rviz,
        # Launch Arguments
        DeclareLaunchArgument(
            'use_sim_time',
            default_value=use_sim_time,
            description='If true, use simulated clock'),
    ])
    return ld
