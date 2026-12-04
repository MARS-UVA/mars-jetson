from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command, EnvironmentVariable, IfElseSubstitution, LaunchConfiguration, NotSubstitution,
    PathJoinSubstitution, PythonExpression,
)
from launch.actions import DeclareLaunchArgument
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.conditions import IfCondition


def validate_robot_model(context):
    if LaunchConfiguration('robot_model').perform(context) != 'software_robot':
        if LaunchConfiguration('robot_backend').perform(context) != 'gazebo':
            raise RuntimeError('CAD previews require robot_backend:=gazebo')
        for flag in ('enable_nav2', 'enable_rtabmap', 'enable_lidar'):
            if IfCondition(LaunchConfiguration(flag)).evaluate(context):
                raise RuntimeError(f'CAD previews do not support {flag}')
    return []


def launch_nav2(context):
    if not IfCondition(LaunchConfiguration('enable_nav2')).evaluate(context):
        return []
    if LaunchConfiguration('robot_backend').perform(context) != 'gazebo':
        raise RuntimeError('enable_nav2 currently requires robot_backend:=gazebo')
    for argument in ('enable_rtabmap', 'enable_lidar'):
        if not IfCondition(LaunchConfiguration(argument)).evaluate(context):
            raise RuntimeError(f'enable_nav2 requires {argument}:=true')
    for side in ('blue', 'orange'):
        if IfCondition(LaunchConfiguration(f'disable_{side}', default='false')).evaluate(context):
            raise RuntimeError(f'enable_nav2 requires disable_{side}:=false')
    # Resolve Nav2 packages only inside the enabled navigation launch.
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('robot_navigation'), 'launch', 'navigation.launch.py',
        ])),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time', default='true'),
            'odom_topic': '/rtabmap/icp_odom',
            'arena_name': LaunchConfiguration('arena_name', default='ARENA_NASA'),
            'enable_local_lidar': LaunchConfiguration('enable_local_lidar', default='false'),
            'controller': LaunchConfiguration('controller', default='rpp'),
        }.items(),
    )]


def generate_launch_description():
    backend = LaunchConfiguration("robot_backend")
    robot_model = LaunchConfiguration('robot_model')
    enable_rtabmap = LaunchConfiguration("enable_rtabmap")
    enable_lidar = LaunchConfiguration("enable_lidar")
    color_cameras = LaunchConfiguration("color_cameras")
    control_station_ip = LaunchConfiguration("control_station_ip")
    serial_port = LaunchConfiguration("serial_port")
    choose_sim_map = LaunchConfiguration("choose_sim_map")

    backend_arg = DeclareLaunchArgument(
        "robot_backend",
        default_value="serial",
        description="Backend for the robot hardware interface (serial, gazebo, mock)",
    )
    control_station_ip_arg = DeclareLaunchArgument(
        "control_station_ip",
        default_value=EnvironmentVariable("CONTROL_STATION_IP", default_value="192.168.50.60"),
        description="IP address of the control station for network communication",
    )
    
    args = [backend_arg, control_station_ip_arg, DeclareLaunchArgument(
        'robot_model', default_value='software_robot',
        choices=['software_robot', 'front_loader', 'ground_drum'],
        description='Robot to spawn; front_loader and ground_drum are CAD exports awaiting simulation integration',
    ), DeclareLaunchArgument(
        'no_gui', default_value='false',
        description='Disable Gazebo, RViz, and RTAB-Map windows in simulation',
    ), DeclareLaunchArgument(
        'enable_nav_view', default_value=NotSubstitution(LaunchConfiguration('no_gui')),
        description='Show navigation RViz when Nav2 is enabled; overrides no_gui for this view',
    ), DeclareLaunchArgument(
        'legacy_webrtc', default_value='false',
        description='Also run the old GStreamer/WebRTC camera streamers (fallback until they are removed)',
    ), DeclareLaunchArgument(
        'enable_local_lidar', default_value='false',
        description='Use filtered LiDAR alongside RGB-D in the local navigation costmap',
    ), DeclareLaunchArgument(
        'arena_name', default_value='ARENA_NASA',
        description='Arena markers configuration; empty disables markers, requires enable_nav2',
    ), DeclareLaunchArgument(
        # robot_navigation validates the name, so the list lives in one place.
        'controller', default_value='rpp',
        description='Nav2 FollowPath controller when enable_nav2:=true (mppi, pnt or rpp)',
    ), DeclareLaunchArgument(
        'enable_nav2', default_value='false',
        description='Run optional Nav2 navigation with RTAB-Map and all obstacle sensors in Gazebo',
    ), DeclareLaunchArgument(
        'enable_rtabmap', default_value='false',
        description='Run RTAB-Map with the enabled RGB-D and LiDAR sensors in Gazebo',
    ), DeclareLaunchArgument(
        'rtabmap_database_path', default_value='/tmp/rgbd_visual_test.db',
        description='RTAB-Map database to save or resume',
    ), DeclareLaunchArgument(
        'rtabmap_marker_priors',
        default_value='auto',
        description='AprilTag poses: auto for bundled world, empty to disable, or id x y z roll pitch yaw separated by |',
    ), DeclareLaunchArgument(
        'rtabmap_optimizer_strategy', default_value='1',
        description='RTAB-Map graph optimizer: 1=g2o, 2=GTSAM (required for marker priors)',
    ), DeclareLaunchArgument(
        'disable_blue', default_value='false',
        description='Disable the blue/front simulated camera and RGB-D sensor',
    ), DeclareLaunchArgument(
        'disable_orange', default_value='false',
        description='Disable the orange/rear simulated camera and RGB-D sensor',
    ), DeclareLaunchArgument(
        'enable_lidar', default_value=enable_rtabmap,
        description='Enable the simulated LiDAR when using the Gazebo backend',
    ), DeclareLaunchArgument(
        'serial_port', default_value='/dev/ttyUSB0',
        description='Serial port for the robot hardware interface when using the serial backend',
    ), DeclareLaunchArgument(
        'color_cameras', default_value='false',
        description='Stream the front/rear cameras in color instead of grayscale (Gazebo and real cameras)',
    ), DeclareLaunchArgument(
        'choose_sim_map', default_value='arena_nasa.world',
        description='Choose the Gazebo world to load (arena_nasa.world, arena_nasa_copy.world, arena_nasa_copy2.world, or arena_nasa_copy3.world)',
    )]

    startup_pkg = FindPackageShare("startup")

    nodes = []

    # Zenoh router. Every rmw_zenoh_cpp participant on this host connects through
    # it, so it has to be up before anything else -- starting it here replaces the
    # manual "ros2 run rmw_zenoh_cpp rmw_zenohd" that used to live in
    # setup_terminal.sh (kept there, commented, as a fallback for by-hand starts).
    #
    # Deliberately no parameters=[]: rmw_zenohd is not an rclcpp node (it does not
    # link rclcpp at all), so launch_ros's "--ros-args -p ..." argv is silently
    # ignored. It reads its config only from ZENOH_ROUTER_CONFIG_URI, or from
    # ZENOH_CONFIG_OVERRIDE for individual keys. The packaged default already
    # listens on tcp/[::]:7447, which is what we want, so we pass nothing.
    nodes.append(Node(
        package="rmw_zenoh_cpp",
        executable="rmw_zenohd",
        name="rmw_zenohd",
        output="screen",
        respawn=True,
    ))

    robot_description = Command([
        'xacro ', PathJoinSubstitution([
            startup_pkg, 'urdf', robot_model, 'urdf',
            PythonExpression([
                "{'software_robot': 'software_robot.urdf.xacro', ",
                "'front_loader': 'front_loader_assembly.urdf', 'ground_drum': 'assembly_5.urdf'}['",
                robot_model, "']",
            ]),
        ]),
        ' robot_backend:=', backend,
        ' camera_update_rate:=30',
        ' disable_blue:=', LaunchConfiguration('disable_blue'),
        ' disable_orange:=', LaunchConfiguration('disable_orange'),
        ' enable_lidar:=', enable_lidar,
        ' serial_port:=', serial_port,
        ' color_cameras:=', color_cameras,
    ])


    nodes.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(robot_description, value_type=str),
            'use_sim_time': ParameterValue(
                PythonExpression(["'", backend, "' == 'gazebo'"]), value_type=bool),
        }],
    ))

    nodes.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([startup_pkg, 'launch', 'robot.launch.py'])),
        launch_arguments={
            'robot_backend': backend,
            'legacy_webrtc': LaunchConfiguration('legacy_webrtc'),
        }.items(),
        condition=IfCondition(PythonExpression(["'", robot_model, "' == 'software_robot'"])),
    ))

    nodes.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([startup_pkg, 'launch', 'gazebo.launch.py'])),
        launch_arguments={
            'robot_backend': backend,
            'robot_model': LaunchConfiguration('robot_model'),
            'no_gui': LaunchConfiguration('no_gui'),
            'enable_rviz': IfElseSubstitution(
                LaunchConfiguration('enable_nav2'),
                if_value=LaunchConfiguration('enable_nav_view'),
                else_value=NotSubstitution(LaunchConfiguration('no_gui')),
            ),
            'enable_lidar': enable_lidar,
            'disable_blue': LaunchConfiguration('disable_blue'),
            'disable_orange': LaunchConfiguration('disable_orange'),
            'enable_rtabmap': enable_rtabmap,
            'rtabmap_database_path': LaunchConfiguration('rtabmap_database_path'),
            'rtabmap_marker_priors': LaunchConfiguration('rtabmap_marker_priors'),
            'rtabmap_optimizer_strategy': LaunchConfiguration('rtabmap_optimizer_strategy'),
            'rviz_config': IfElseSubstitution(
                LaunchConfiguration('enable_nav2'),
                if_value=PathJoinSubstitution([
                    FindPackageShare('robot_navigation'), 'rviz', 'navigation.rviz',
                ]),
                else_value=PathJoinSubstitution([
                    startup_pkg, 'config', 'RGBDRViz.rviz',
                ]),
            ),
            'choose_sim_map': choose_sim_map,
        }.items(),
        condition=IfCondition(
            PythonExpression(["'", backend, "' == 'gazebo'"])
        )
    ))

    nodes.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([startup_pkg, 'launch', 'physical.launch.py'])),
        launch_arguments={
            'robot_description': robot_description,
            'color_cameras': color_cameras,
        }.items(),
        condition=IfCondition(
            PythonExpression(["'", backend, "' == 'serial'"])
        )
    ))

    return LaunchDescription([
        *args,
        OpaqueFunction(function=validate_robot_model),
        SetEnvironmentVariable(
            name="CONTROL_STATION_IP",
            value=control_station_ip,
        ),
        *nodes,
        OpaqueFunction(function=launch_nav2),
    ])
