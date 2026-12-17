"""Check optional Nav2 integration, prerequisites, and RViz selection."""
from pathlib import Path
import runpy

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.utilities import perform_substitutions
from launch_ros.substitutions import FindPackageShare


ROOT = Path(__file__).resolve().parents[1]


def context(**settings):
    result = LaunchContext()
    result.launch_configurations['ros_namespace'] = '/'
    result.launch_configurations.update(settings)
    return result


def test_nav2_is_disabled_by_default_and_skips_enabled_requirements():
    launch = runpy.run_path(str(ROOT / 'launch/launch.py'))
    description = launch['generate_launch_description']()
    ctx = context()
    argument = next(action for action in description.entities
                    if isinstance(action, DeclareLaunchArgument)
                    and action.name == 'enable_nav2')
    argument.execute(ctx)
    assert ctx.launch_configurations['enable_nav2'] == 'false'
    assert launch['launch_nav2'](ctx) == []


@pytest.mark.parametrize('missing', ['enable_rtabmap', 'enable_rgbd', 'enable_lidar'])
def test_enabled_navigation_requires_mapping_and_sensors(missing):
    launch = runpy.run_path(str(ROOT / 'launch/launch.py'))
    settings = dict(enable_nav2='true', robot_backend='gazebo',
                    enable_rtabmap='true', enable_rgbd='true', enable_lidar='true')
    settings[missing] = 'false'
    with pytest.raises(RuntimeError, match=missing):
        launch['launch_nav2'](context(**settings))


@pytest.mark.parametrize('backend', ['serial', 'canivore'])
def test_physical_navigation_forwards_costmap_backend(backend):
    launch = runpy.run_path(str(ROOT / 'launch/launch.py'))
    ctx = context(enable_nav2='true', enable_rtabmap='true', robot_backend=backend)
    assert launch['launch_nav2'](ctx) == []
    physical = runpy.run_path(str(ROOT / 'launch/physical.launch.py'))
    include, = physical['launch_nav2'](ctx)
    arguments = dict(include.launch_arguments)
    assert perform_substitutions(ctx, [arguments['robot_backend']]) == backend
    assert arguments['odom_topic'] == '/odom_corrected'


def test_deploy_arguments_supply_sensor_defaults_and_simulation_clock():
    launch = runpy.run_path(str(ROOT / 'launch/launch.py'))
    ctx = context(robot_backend='gazebo', enable_rtabmap='true', enable_nav2='true')
    for action in launch['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(ctx)
    assert ctx.launch_configurations['enable_rgbd'] == 'true'
    assert ctx.launch_configurations['enable_lidar'] == 'true'
    navigation = launch['launch_nav2'](ctx)
    arguments = dict(navigation[0].launch_arguments)
    assert perform_substitutions(ctx, [arguments['use_sim_time']]) == 'true'
    assert perform_substitutions(ctx, [arguments['enable_local_lidar']]) == 'false'
    assert perform_substitutions(ctx, [arguments['global_planner']]) == 'smac'
    assert perform_substitutions(ctx, [arguments['controller']]) == navigation_default()


def navigation_default():
    share = Path(FindPackageShare('robot_navigation').find('robot_navigation'))
    return runpy.run_path(str(share / 'launch/navigation.launch.py'))['DEFAULT_CONTROLLER']


def test_controller_default_matches_navigation_launch():
    # Consistency only; robot_navigation's tests check the required value.
    launch = runpy.run_path(str(ROOT / 'launch/launch.py'))
    ctx = context()
    argument = next(action for action in launch['generate_launch_description']().entities
                    if isinstance(action, DeclareLaunchArgument)
                    and action.name == 'controller')
    argument.execute(ctx)
    assert ctx.launch_configurations['controller'] == navigation_default()
    # The fallback used when launch_nav2 runs without the declaration.
    ctx = context(enable_nav2='true', robot_backend='gazebo', enable_rtabmap='true',
                  enable_rgbd='true', enable_lidar='true')
    arguments = dict(launch['launch_nav2'](ctx)[0].launch_arguments)
    assert perform_substitutions(ctx, [arguments['controller']]) == navigation_default()


@pytest.mark.parametrize('controller', ['rpp', 'mppi', 'pnt'])
def test_controller_choice_reaches_navigation_launch(controller):
    launch = runpy.run_path(str(ROOT / 'launch/launch.py'))
    ctx = context(enable_nav2='true', robot_backend='gazebo', enable_rtabmap='true',
                  enable_rgbd='true', enable_lidar='true', controller=controller)
    arguments = dict(launch['launch_nav2'](ctx)[0].launch_arguments)
    assert perform_substitutions(ctx, [arguments['controller']]) == controller


@pytest.mark.parametrize('sim_time', ['true', 'false'])
@pytest.mark.parametrize('local_lidar', ['true', 'false'])
def test_enabled_navigation_includes_new_package_and_matching_arguments(sim_time, local_lidar):
    launch = runpy.run_path(str(ROOT / 'launch/launch.py'))
    ctx = context(enable_nav2='true', robot_backend='gazebo',
                  enable_rtabmap='true', enable_rgbd='true', enable_lidar='true',
                  use_sim_time=sim_time, enable_local_lidar=local_lidar)
    actions = launch['launch_nav2'](ctx)
    assert len(actions) == 1
    arguments = dict(actions[0].launch_arguments)
    assert arguments['odom_topic'] == '/ground_truth/odom'
    assert perform_substitutions(ctx, [arguments['use_sim_time']]) == sim_time
    assert perform_substitutions(ctx, [arguments['enable_local_lidar']]) == local_lidar
    source = actions[0].launch_description_source
    source.get_launch_description(ctx)
    path = Path(source.location)
    package_share = Path(FindPackageShare('robot_navigation').perform(ctx))
    assert path == package_share / 'launch/navigation.launch.py'
    assert path.is_file()


@pytest.mark.parametrize('enabled', ['true', '1', 'false', '0'])
def test_rviz_selection_only_resolves_navigation_package_when_enabled(enabled, monkeypatch):
    launch = runpy.run_path(str(ROOT / 'launch/launch.py'))
    description = launch['generate_launch_description']()
    ctx = context(enable_nav2=enabled)
    gazebo = next(action for action in description.entities
                  if isinstance(action, IncludeLaunchDescription)
                  and 'rviz_config' in dict(action.launch_arguments))
    original_find = FindPackageShare.find

    def find_package(self, package_name):
        if enabled in ('false', '0') and package_name == 'robot_navigation':
            raise AssertionError('Nav2 package resolved while navigation is disabled')
        return original_find(self, package_name)

    monkeypatch.setattr(FindPackageShare, 'find', find_package)
    rviz = dict(gazebo.launch_arguments)['rviz_config'].perform(ctx)
    if enabled in ('true', '1'):
        package_share = Path(FindPackageShare('robot_navigation').perform(ctx))
        expected = package_share / 'rviz/navigation.rviz'
    else:
        expected = Path(FindPackageShare('startup').perform(ctx)) / 'config/RGBDRViz.rviz'
    assert Path(rviz) == expected
    assert expected.is_file()


@pytest.mark.parametrize('arena_name', ['', 'ARENA_NASA'])
def test_arena_selection_is_forwarded_only_with_navigation(arena_name):
    launch = runpy.run_path(str(ROOT / 'launch/launch.py'))
    ctx = context(enable_nav2='false', arena_name=arena_name)
    assert launch['launch_nav2'](ctx) == []
    ctx.launch_configurations.update(
        enable_nav2='true', robot_backend='gazebo', enable_rtabmap='true',
        enable_rgbd='true', enable_lidar='true')
    actions = launch['launch_nav2'](ctx)
    assert len(actions) == 1
    arguments = dict(actions[0].launch_arguments)
    assert perform_substitutions(ctx, [arguments['arena_name']]) == arena_name


def test_arena_argument_defaults_to_nasa():
    launch = runpy.run_path(str(ROOT / 'launch/launch.py'))
    argument = next(action for action in launch['generate_launch_description']().entities
                    if isinstance(action, DeclareLaunchArgument)
                    and action.name == 'arena_name')
    ctx = context()
    argument.execute(ctx)
    assert ctx.launch_configurations['arena_name'] == 'ARENA_NASA'


@pytest.mark.parametrize('relative_path', [
    'startup/config/RGBDRViz.rviz', 'robot_navigation/rviz/navigation.rviz',
])
def test_arena_rviz_display(relative_path):
    import yaml

    config = yaml.safe_load((ROOT.parent / relative_path).read_text())
    displays = config['Visualization Manager']['Displays']
    arena = next(display for display in displays if display['Name'] == 'Arena regions')
    assert arena['Class'] == 'rviz_default_plugins/MarkerArray'
    assert arena['Enabled'] is True
    assert arena['Topic']['Value'] == '/arena/markers'
    assert arena['Topic']['Durability Policy'] == 'Volatile'
    assert arena['Topic']['Reliability Policy'] == 'Reliable'
