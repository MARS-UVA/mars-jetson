"""Check split parameter loading, launch overrides, and the command path."""

from pathlib import Path
import runpy
import shutil
from xml.etree import ElementTree

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]
LAUNCH = runpy.run_path(str(ROOT / 'launch/navigation.launch.py'))
SERVERS = {
    'controller_server', 'planner_server', 'smoother_server',
    'behavior_server', 'bt_navigator', 'velocity_smoother',
}


def expanded_nodes(**settings):
    context = LaunchContext()
    context.launch_configurations.update({
        'ros_namespace': '/',
        'config_dir': str(ROOT / 'config'),
        'use_sim_time': 'false',
        'odom_topic': '/rtabmap/icp_odom',
        'autostart': 'true',
        **settings,
    })
    nodes = LAUNCH['launch_navigation'](context)
    for node in nodes:
        # Resolve the real ROS launch substitutions without starting processes.
        node._perform_substitutions(context)
    return {node.node_name.lstrip('/'): node for node in nodes}


def merge(base, overlay):
    # ROS applies parameter files in order, one leaf parameter at a time.
    for key, value in overlay.items():
        base[key] = merge(base.get(key, {}), value) if isinstance(value, dict) else value
    return base


def parameters(node):
    result = {}
    for filename, _ in node._Node__expanded_parameter_arguments:
        # launch_ros serializes normalized string arrays as YAML tuples.
        merge(result, yaml.full_load(Path(filename).read_text()))
    return result


def launch_overrides(node):
    node_key = f'/{node.node_name.lstrip("/")}'
    result = {}
    for filename, _ in node._Node__expanded_parameter_arguments:
        settings = yaml.full_load(Path(filename).read_text())
        if node_key in settings:
            result.update(settings[node_key]['ros__parameters'])
    return result


@pytest.mark.parametrize('backend', ['serial', 'canivore', 'gazebo', 'mock'])
def test_camera_cloud_sources(backend):
    nodes = expanded_nodes(robot_backend=backend)
    local = parameters(nodes['controller_server'])['local_costmap']['local_costmap']
    voxel = local['ros__parameters']['voxel_layer']
    suffix = 'points_filtered' if backend in ('serial', 'canivore') else 'rgbd/points'
    for camera in ('rgbd_blue', 'rgbd_orange'):
        assert voxel[camera]['topic'] == f'/{camera}/{suffix}'


@pytest.mark.parametrize('backend,origin,minimum', [
    ('canivore', -0.0992, -0.0292),
    ('serial', -0.0992, -0.0292),
    ('gazebo', -0.10, 0.05),
    ('mock', -0.10, 0.05),
])
@pytest.mark.parametrize('lidar', ['true', 'false'])
def test_obstacle_heights(backend, origin, minimum, lidar):
    nodes = expanded_nodes(robot_backend=backend, enable_local_lidar=lidar)
    local = parameters(nodes['controller_server'])['local_costmap']['local_costmap']
    voxel = local['ros__parameters']['voxel_layer']
    assert voxel['origin_z'] == origin
    assert voxel['min_obstacle_height'] == minimum
    for source in ('rgbd_blue', 'rgbd_orange', 'lidar'):
        assert voxel[source]['min_obstacle_height'] == minimum
    if lidar == 'true':
        cloud = parameters(nodes['navigation_cloud_filter'])['navigation_cloud_filter']
        assert cloud['ros__parameters']['min_height_in_base'] == (
            minimum if backend in ('canivore', 'serial') else -0.08)


@pytest.mark.parametrize('planner_choice,planner_id,plugin_type', [
    ('smac', 'SmacPlanner', 'nav2_smac_planner::SmacPlannerHybrid'),
    ('theta_star', 'ThetaStar', 'nav2_theta_star_planner::ThetaStarPlanner'),
    (
        'smoothed_lazy_theta_star', 'LazyThetaStar',
        'nav2_lazy_theta_star_planner::LazyThetaStarPlanner',
    ),
])
@pytest.mark.parametrize('sim_time,odom_topic,autostart', [
    ('true', '/rtabmap/icp_odom', 'true'),
    ('false', '/test/odometry', 'false'),
])
@pytest.mark.parametrize('local_lidar', ['false', 'true'])
def test_split_parameters_and_command_path(
    sim_time, odom_topic, autostart, local_lidar,
    planner_choice, planner_id, plugin_type,
):
    nodes = expanded_nodes(
        use_sim_time=sim_time, odom_topic=odom_topic,
        autostart=autostart, enable_local_lidar=local_lidar,
        global_planner=planner_choice,
    )
    expected = SERVERS | {'lifecycle_manager_navigation', 'navigate_to_region'}
    if local_lidar == 'true':
        expected.add('navigation_cloud_filter')
    assert set(nodes) == expected
    region = launch_overrides(nodes['navigate_to_region'])
    assert region['use_sim_time'] is (sim_time == 'true')

    for name in SERVERS:
        server = parameters(nodes[name])[name]['ros__parameters']
        assert server['use_sim_time'] is (sim_time == 'true')
        if name in ('controller_server', 'bt_navigator', 'velocity_smoother'):
            assert server['odom_topic'] == odom_topic

    controller = parameters(nodes['controller_server'])
    planner = parameters(nodes['planner_server'])
    planner_params = planner['planner_server']['ros__parameters']
    assert 'planner_plugins' not in planner_params
    assert list(launch_overrides(nodes['planner_server'])['planner_plugins']) == [
        planner_id]
    assert planner_params[planner_id]['plugin'] == plugin_type
    if planner_id == 'SmacPlanner':
        assert planner_params[planner_id]['motion_model_for_search'] == 'REEDS_SHEPP'
        assert planner_params[planner_id]['reverse_penalty'] == 1.0
        assert planner_params[planner_id]['cost_penalty'] == 4.0
    if planner_id == 'LazyThetaStar':
        lazy_theta_star = planner_params[planner_id]
        assert lazy_theta_star['interpolation_step'] == 0.05
        assert lazy_theta_star['smoothing_radius'] > 0.0
        assert lazy_theta_star['turn_penalty_weight'] >= 0.0

    bt_navigator_overrides = launch_overrides(nodes['bt_navigator'])
    behavior_tree = ElementTree.parse(
        bt_navigator_overrides['default_nav_to_pose_bt_xml'])
    planner_selector = behavior_tree.find('.//PlannerSelector')
    assert planner_selector is not None
    assert planner_selector.attrib['default_planner'] == planner_id
    local = controller['local_costmap']['local_costmap']['ros__parameters']
    global_map = planner['global_costmap']['global_costmap']['ros__parameters']
    assert local['use_sim_time'] is (sim_time == 'true')
    assert global_map['use_sim_time'] is (sim_time == 'true')
    assert local['global_frame'] == 'odom'
    assert global_map['global_frame'] == 'map'
    for costmap, source in ((global_map, 'static_layer'), (local, 'voxel_layer')):
        assert costmap['plugins'] == [source, 'keepout_filter', 'inflation_layer']
        assert 'keepout_filter' not in costmap.get('filters', [])
        assert costmap['keepout_filter']['plugin'] == 'nav2_costmap_2d::KeepoutFilter'
        assert costmap['inflation_layer']['inflation_radius'] == 1.0
    assert global_map['inflation_layer']['cost_scaling_factor'] == 2.0
    assert local['inflation_layer']['cost_scaling_factor'] == 9.5
    assert global_map['static_layer']['map_topic'] == '/rtabmap/map'
    expected_sources = 'rgbd_blue rgbd_orange'
    if local_lidar == 'true':
        expected_sources += ' lidar'
        cloud_filter = parameters(nodes['navigation_cloud_filter'])[
            'navigation_cloud_filter']['ros__parameters']
        assert cloud_filter['use_sim_time'] is (sim_time == 'true')
        assert cloud_filter['output_topic'] == local['voxel_layer']['lidar']['topic']
        assert nodes['navigation_cloud_filter'].node_package == 'robot_navigation'
    assert local['voxel_layer']['observation_sources'] == expected_sources

    for name in ('controller_server', 'behavior_server'):
        assert nodes[name].expanded_remapping_rules == [
            ('cmd_vel', '/cmd_vel/navigation_raw')]
    assert nodes['velocity_smoother'].expanded_remapping_rules == [
        ('cmd_vel', '/cmd_vel/navigation_raw'),
        ('cmd_vel_smoothed', '/cmd_vel/navigation'),
    ]
    manager = parameters(nodes['lifecycle_manager_navigation'])[
        '/lifecycle_manager_navigation']['ros__parameters']
    assert manager['use_sim_time'] is (sim_time == 'true')
    assert manager['autostart'] is (autostart == 'true')
    assert set(manager['node_names']) == SERVERS


def test_reuse_valid_path_and_replan_before_controller_retry():
    navigator = expanded_nodes()['bt_navigator']
    tree = ElementTree.parse(launch_overrides(navigator)['default_nav_to_pose_bt_xml'])
    retry = tree.find(".//RecoveryNode[@name='ControllerRecovery']")
    start, recover = retry
    reset, pipeline = start
    assert reset.attrib['code'] == 'path_ready := false'
    assert pipeline.tag == 'PipelineSequence'
    rate = pipeline.find('RateController')
    assert float(rate.attrib['hz']) == 1.0
    reuse, plan = rate.find('Fallback')
    assert reuse.find('Inverter/GlobalUpdatedGoal') is not None
    assert reuse.find('ScriptCondition').attrib['code'] == 'path_ready'
    compute = plan.find('ComputePathToPose')
    assert compute.attrib['_onSuccess'] == 'path_ready = true'
    assert compute.attrib['path'] == reuse.find('IsPathValid').attrib['path'] == '{path}'
    assert pipeline.find('FollowPath').attrib['path'] == '{path}'
    assert recover.find('WouldAControllerRecoveryHelp') is not None
    assert recover.find('ClearEntireCostmap').attrib['service_name'].startswith('local_costmap/')


PLUGINS = {
    'mppi': 'nav2_mppi_controller::MPPIController',
    'pnt': 'point_and_turn_controller::PointAndTurnController',
    'rpp': 'nav2_rotation_shim_controller::RotationShimController',
}


def test_default_controller_is_rpp():
    # Team requirement. The startup test checks both launch files agree.
    assert LAUNCH['DEFAULT_CONTROLLER'] == 'rpp'


@pytest.mark.parametrize('controller', [None, *PLUGINS])
def test_controller_selection_keeps_plugin_name_and_shared_checkers(controller):
    settings = {} if controller is None else {'controller': controller}
    plugin = PLUGINS[controller or LAUNCH['DEFAULT_CONTROLLER']]
    nodes = expanded_nodes(use_sim_time='true', **settings)
    server = parameters(nodes['controller_server'])['controller_server']['ros__parameters']
    # The behavior tree calls FollowPath by name, so the name must not change.
    assert server['controller_plugins'] == ['FollowPath']
    assert server['FollowPath']['plugin'] == plugin
    assert server['controller_frequency'] == (30.0 if plugin == PLUGINS['rpp'] else 20.0)
    assert server['goal_checker']['xy_goal_tolerance'] == 0.20
    assert server['progress_checker']['movement_time_allowance'] == 20.0
    assert server['use_sim_time'] is True
    local = parameters(nodes['controller_server'])['local_costmap']['local_costmap']
    if plugin == PLUGINS['rpp']:
        # RPP reads obstacle distance back out of the inflation curve.
        assert (server['FollowPath']['inflation_cost_scaling_factor']
                == local['ros__parameters']['inflation_layer']['cost_scaling_factor'])
        # RPP's own heading rotation is disabled so it can follow reverse segments.
        assert server['FollowPath']['allow_reversing'] is True
        assert server['FollowPath']['use_rotate_to_heading'] is False
        follow = server['FollowPath']
        assert follow['desired_linear_vel'] == 0.80
        smoother = parameters(nodes['velocity_smoother'])['velocity_smoother']['ros__parameters']
        assert smoother['max_velocity'][0] == follow['desired_linear_vel']
        assert smoother['min_velocity'][0] == -follow['desired_linear_vel']
        assert follow['use_velocity_scaled_lookahead_dist'] is False
        assert follow['lookahead_dist'] == 0.25
        assert follow['use_collision_detection'] is True
        assert follow['primary_controller'] == (
            'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController')
        assert follow['rotate_to_goal_heading'] is True
        assert follow['closed_loop'] is False
        assert follow['use_path_orientations'] is True
    if plugin == PLUGINS['pnt']:
        follow = server['FollowPath']
        checker = server['goal_checker']
        # Stopping outside the goal checker's tolerance would leave the robot
        # parked short of a goal the checker never accepts.
        assert follow['goal_arrival_tolerance'] < checker['xy_goal_tolerance']
        assert follow['final_align_tolerance'] < checker['yaw_goal_tolerance']
        # The plugin rejects this at configure; catch it before launch.
        assert follow['align_tolerance'] < follow['realign_tolerance']
        # Follows the planner's reverse segments instead of pivoting.
        assert follow['allow_reversing'] is True


@pytest.mark.parametrize('controller', ['dwb', 'rpp_rotate'])
def test_unknown_controller_is_rejected(controller):
    with pytest.raises(RuntimeError, match='controller must be one of'):
        expanded_nodes(controller=controller)


def test_launch_defaults_resolve_installed_configuration():
    context = LaunchContext()
    for action in LAUNCH['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    config = Path(context.launch_configurations['config_dir'])
    assert config.is_dir()
    assert context.launch_configurations['arena_name'] == 'ARENA_NASA'
    assert context.launch_configurations['use_sim_time'] == 'false'
    assert context.launch_configurations['enable_local_lidar'] == 'false'
    assert context.launch_configurations['autostart'] == 'true'
    assert context.launch_configurations['odom_topic'] == '/ground_truth/odom'
    assert context.launch_configurations['controller'] == LAUNCH['DEFAULT_CONTROLLER']
    assert context.launch_configurations['global_planner'] == 'smac'
    nodes = expanded_nodes(config_dir=str(config))
    assert list(launch_overrides(nodes['planner_server'])['planner_plugins']) == ['SmacPlanner']
    assert set(nodes) == SERVERS | {'lifecycle_manager_navigation', 'navigate_to_region'}


def test_custom_configuration_directory(tmp_path):
    config = tmp_path / 'config'
    shutil.copytree(ROOT / 'config', config)
    planner_file = config / 'planner.yaml'
    custom = yaml.safe_load(planner_file.read_text())
    custom['planner_server']['ros__parameters']['LazyThetaStar']['smoothing_radius'] = 0.35
    planner_file.write_text(yaml.safe_dump(custom))
    nodes = expanded_nodes(config_dir=str(config))
    planner = parameters(nodes['planner_server'])['planner_server']['ros__parameters']
    assert planner['LazyThetaStar']['smoothing_radius'] == 0.35


@pytest.mark.parametrize('sim_time', ['false', 'true'])
def test_arena_override(sim_time):
    nodes = expanded_nodes(arena_name='another_arena', use_sim_time=sim_time)
    arena = launch_overrides(nodes['arena_markers_node'])
    assert arena['arena_name'] == 'another_arena'
    assert arena['use_sim_time'] is (sim_time == 'true')
    assert set(nodes) == SERVERS | {
        'lifecycle_manager_navigation', 'navigate_to_region', 'arena_markers_node', 'berm_danger'}


def test_practice_arena():
    configs = runpy.run_path(str(ROOT / 'scripts/arena_configs.py'))['ARENA_CONFIGS']
    nodes = expanded_nodes(arena_name='ARENA_12X12', robot_backend='canivore')
    name = launch_overrides(nodes['arena_markers_node'])['arena_name']
    assert name == 'ARENA_12X12'
    arena = configs[name]
    for axis in (0, 1):
        coords = [p[axis] for zone in arena['zones'].values() for p in zone]
        assert (min(coords), max(coords)) == pytest.approx((0, 3.6576))
        bounds = [p[axis] for p in arena['zones']['Construction zone']]
        center = arena['berm']['center'][axis]
        half = arena['berm']['dimensions'][axis] / 2
        assert min(bounds) < center - half < center + half < max(bounds)
    for key in ('excavation_approach', 'start_approach'):
        x, y, yaw = configs['ARENA_NASA'][key]
        assert arena[key] == pytest.approx((x * 3.6576 / 6.88, y * 3.6576 / 5, yaw))


def test_empty_arena_omits_markers():
    assert 'arena_markers_node' not in expanded_nodes(arena_name='')
