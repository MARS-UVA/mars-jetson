"""Navigation servers using an externally supplied map, TF, and odometry."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import ReplaceString, RewrittenYaml


# Each file holds only the FollowPath plugin block and is loaded after
# controller.yaml, so every controller shares the server and checker settings.
CONTROLLER_CONFIGS = {
    'mppi': 'controller_mppi.yaml',
    'pnt': 'controller_pnt.yaml',
    'rpp': 'controller_rpp.yaml',
}
# startup/launch/launch.py declares the same default; a startup test checks it.
DEFAULT_CONTROLLER = 'rpp'
DEFAULT_PLANNER = 'smac'


def launch_navigation(context):
    backend = LaunchConfiguration('robot_backend', default='gazebo').perform(context)
    local_lidar = IfCondition(
        LaunchConfiguration('enable_local_lidar', default='false')).evaluate(context)
    planner_choices = {
        'smac': 'SmacPlanner',
        'theta_star': 'ThetaStar',
        'smoothed_lazy_theta_star': 'LazyThetaStar',
    }
    planner_choice = LaunchConfiguration(
        'global_planner', default=DEFAULT_PLANNER).perform(context)
    if planner_choice not in planner_choices:
        raise RuntimeError(
            'global_planner must be one of: smac, theta_star, smoothed_lazy_theta_star')
    planner_id = planner_choices[planner_choice]
    controller = LaunchConfiguration('controller', default=DEFAULT_CONTROLLER).perform(context)
    if controller not in CONTROLLER_CONFIGS:
        raise RuntimeError(
            f'controller must be one of {sorted(CONTROLLER_CONFIGS)}, got {controller!r}')
    controller_file = CONTROLLER_CONFIGS[controller]

    def parameters(filename):
        rewrites = {
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'odom_topic': LaunchConfiguration('odom_topic'),
        }
        if filename == 'local_costmap.yaml':
            if backend in ('serial', 'canivore'):
                # Level hardware odom starts at base_link, 0.0762 m above the floor.
                # Rewrite the voxel layer and every source's height filter together.
                rewrites['min_obstacle_height'] = '-0.0292'
                rewrites['min_height_in_base'] = '-0.0292'
                rewrites['origin_z'] = '-0.0992'
                voxel = 'local_costmap.local_costmap.ros__parameters.voxel_layer'
                rewrites[f'{voxel}.rgbd_blue.topic'] = '/rgbd_blue/points_filtered'
                rewrites[f'{voxel}.rgbd_orange.topic'] = '/rgbd_orange/points_filtered'
            rewrites[
                'local_costmap.local_costmap.ros__parameters.voxel_layer.observation_sources'
            ] = 'rgbd_blue rgbd_orange lidar' if local_lidar else 'rgbd_blue rgbd_orange'
        return ParameterFile(RewrittenYaml(
            source_file=PathJoinSubstitution([
                LaunchConfiguration('config_dir'), filename,
            ]),
            param_rewrites=rewrites,
            convert_types=True,
        ))

    configured_params = {
        filename: parameters(filename) for filename in (
            'planner.yaml', 'controller.yaml', controller_file, 'global_costmap.yaml',
            'local_costmap.yaml', 'bt_navigator.yaml', 'behaviors.yaml',
            'smoothers.yaml',
        )
    }
    # Costmaps are created by their owning servers and need their own namespaces.
    servers = [
        ('nav2_controller', 'controller_server',
         ['controller.yaml', controller_file, 'local_costmap.yaml']),
        ('nav2_smoother', 'smoother_server', ['smoothers.yaml']),
        ('nav2_planner', 'planner_server', ['planner.yaml', 'global_costmap.yaml']),
        ('nav2_behaviors', 'behavior_server', ['behaviors.yaml']),
        ('nav2_bt_navigator', 'bt_navigator', ['bt_navigator.yaml']),
        ('nav2_velocity_smoother', 'velocity_smoother', ['smoothers.yaml']),
    ]
    nodes = [Node(
        package='robot_navigation', executable='navigate_to_region',
        name='navigate_to_region', output='screen',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )]
    arena_name = LaunchConfiguration('arena_name', default='').perform(context)
    if arena_name:
        nodes.append(Node(
            package='robot_navigation', executable='arena_markers_node',
            name='arena_markers_node', output='screen',
            parameters=[{
                'arena_name': arena_name,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ))
        nodes.append(Node(
            package='robot_navigation', executable='berm_danger',
            name='berm_danger', output='screen',
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        ))
    if local_lidar:
        nodes.append(Node(
            package='robot_navigation', executable='navigation_cloud_filter',
            name='navigation_cloud_filter', output='screen',
            parameters=[configured_params['local_costmap.yaml']],
        ))
    for package, executable, filenames in servers:
        remappings = []
        server_parameters = [configured_params[filename] for filename in filenames]
        if executable == 'planner_server':
            # RewrittenYaml rewrites scalar strings and does not parse YAML lists.
            # A Python list keeps planner_plugins typed as a ROS string_array.
            server_parameters.append({'planner_plugins': [planner_id]})
        if executable == 'bt_navigator':
            server_parameters.append({
                'default_nav_to_pose_bt_xml': ReplaceString(
                    source_file=PathJoinSubstitution([
                        FindPackageShare('robot_navigation'), 'behavior_trees',
                        'navigate_to_pose_with_replanning_and_recovery.xml',
                    ]),
                    replacements={'__DEFAULT_PLANNER__': planner_id},
                ),
            })
        if executable in ('controller_server', 'behavior_server'):
            remappings = [('cmd_vel', '/cmd_vel/navigation_raw')]
        elif executable == 'velocity_smoother':
            remappings = [
                ('cmd_vel', '/cmd_vel/navigation_raw'),
                ('cmd_vel_smoothed', '/cmd_vel/navigation'),
            ]
        nodes.append(Node(
            package=package, executable=executable, name=executable,
            output='screen',
            parameters=server_parameters,
            remappings=remappings,
        ))
    nodes.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'autostart': LaunchConfiguration('autostart'),
            'node_names': [executable for _, executable, _ in servers],
        }],
    ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_backend', default_value='gazebo',
                              description='Select the local costmap floor reference'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('arena_name', default_value='ARENA_NASA'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('enable_local_lidar', default_value='false'),
        DeclareLaunchArgument('odom_topic', default_value='/ground_truth/odom'),
        DeclareLaunchArgument(
            'global_planner', default_value=DEFAULT_PLANNER,
            description=(
                'Global planner: smac, theta_star, or smoothed_lazy_theta_star'),
        ),
        DeclareLaunchArgument(
            'controller', default_value=DEFAULT_CONTROLLER, choices=list(CONTROLLER_CONFIGS),
            description='FollowPath controller plugin configuration to load',
        ),
        DeclareLaunchArgument(
            'config_dir', default_value=PathJoinSubstitution([
                FindPackageShare('robot_navigation'), 'config',
            ]),
            description='Directory containing the Nav2 parameter files',
        ),
        OpaqueFunction(function=launch_navigation),
    ])
