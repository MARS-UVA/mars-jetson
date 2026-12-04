"""Check GUI controls across startup, Gazebo, RTAB-Map, and RGB-D launches."""

from pathlib import Path
import runpy
import xml.etree.ElementTree as ET

from launch import LaunchContext, LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node, SetParameter, SetRemap
import pytest
import xacro


ROOT = Path(__file__).resolve().parents[1]


def load(filename, settings):
    module = runpy.run_path(str(ROOT / 'launch' / filename))
    description = module['generate_launch_description']()
    context = LaunchContext()
    context.launch_configurations.update(settings)
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    if 'validate_robot_model' in module:
        module['validate_robot_model'](context)
    return module, description, context


def included(description, argument):
    entities = (description.entities if isinstance(description, LaunchDescription)
                else description.get_sub_entities())
    return next(action for action in entities
                if isinstance(action, IncludeLaunchDescription)
                and argument in dict(action.launch_arguments))


def arguments(action, context):
    return {
        name: perform_substitutions(context, normalize_to_list_of_substitutions(value))
        for name, value in action.launch_arguments
    }


@pytest.mark.parametrize('no_gui', [None, 'false', 'true'])
@pytest.mark.parametrize('nav_view', [None, 'false', 'true'])
@pytest.mark.parametrize('nav2', ['false', 'true'])
def test_gui_controls_and_navigation_override(no_gui, nav_view, nav2):
    settings = dict(robot_backend='gazebo', enable_rtabmap='true', enable_nav2=nav2)
    if no_gui is not None:
        settings['no_gui'] = no_gui
    if nav_view is not None:
        settings['enable_nav_view'] = nav_view
    startup, description, context = load('launch.py', settings)
    headless = no_gui == 'true'
    expected_view = not headless
    if nav2 == 'true' and nav_view is not None:
        expected_view = nav_view == 'true'

    gazebo_arguments = arguments(included(description, 'rviz_config'), context)
    assert gazebo_arguments['no_gui'] == ('true' if headless else 'false')
    assert gazebo_arguments['enable_rviz'] == ('true' if expected_view else 'false')
    # Navigation servers still launch when their windows are disabled.
    assert len(startup['launch_nav2'](context)) == (1 if nav2 == 'true' else 0)

    gazebo, description, context = load('gazebo.launch.py', gazebo_arguments)
    robot_rviz = next(action for action in description.entities
                      if isinstance(action, Node) and action.node_package == 'rviz2')
    assert robot_rviz.condition.evaluate(context) is (not headless)

    gz_args = arguments(included(description, 'gz_args'), context)['gz_args'].split()
    assert ('-s' in gz_args) is headless
    assert ('--headless-rendering' in gz_args) is headless
    assert '-r' in gz_args
    assert Path(gz_args[-1]).is_file()

    mapping = gazebo['launch_rtabmap'](context)
    mapping_arguments = arguments(included(mapping[0], 'subscribe_rgbd'), context)
    assert mapping_arguments['rtabmap_viz'] == ('false' if headless else 'true')
    assert mapping_arguments['icp_odometry'] == 'true'
    assert mapping_arguments['subscribe_scan_cloud'] == 'true'

    rgbd = included(description, 'enable_rviz')
    assert rgbd.condition.evaluate(context)
    _, description, context = load('rgbd_sim.launch.py', arguments(rgbd, context))
    nodes = [action for action in description.entities if isinstance(action, Node)]
    sensor_view = next(node for node in nodes if node.node_package == 'rviz2')
    assert sensor_view.condition.evaluate(context) is expected_view
    bridges = [node for node in nodes if node.node_package == 'ros_gz_bridge']
    assert len(bridges) == 4
    assert all(node.condition.evaluate(context) for node in bridges)


@pytest.mark.parametrize('no_gui', ['false', 'true'])
def test_direct_gazebo_launch_respects_no_gui(no_gui):
    _, description, context = load('gazebo.launch.py', {'no_gui': no_gui})
    rgbd_arguments = arguments(included(description, 'enable_rviz'), context)
    assert rgbd_arguments['enable_rviz'] == ('false' if no_gui == 'true' else 'true')


@pytest.mark.parametrize('world', sorted((ROOT / 'world').glob('arena*.world')),
                         ids=lambda p: p.stem)
def test_world_selects_matching_prior_and_shifted_robot_spawn(world):
    from startup.marker_priors import ARENA_APRILTAG_PRIORS

    gazebo, description, context = load('gazebo.launch.py', {
        'choose_sim_map': world.name, 'enable_rtabmap': 'true',
    })
    mapping = arguments(included(gazebo['launch_rtabmap'](context)[0], 'subscribe_rgbd'), context)
    config_path = Path(mapping['cfg'])
    try:
        assert f'Marker\\Priors = {ARENA_APRILTAG_PRIORS[world.name]}' in config_path.read_text()
        assert 'Mem\\RehearsalSimilarity = 1.0' in config_path.read_text()
    finally:
        config_path.unlink()
    spawn = next(action for action in description.entities
                 if isinstance(action, Node) and action.node_package == 'ros_gz_sim')
    command = [perform_substitutions(context, normalize_to_list_of_substitutions(part))
               for part in spawn.cmd]
    x, y = [float(command[command.index(flag) + 1]) for flag in ('-x', '-y')]
    assert (x, y) == ((0.95, 0.735) if world.stem == 'arena_ucf' else (1, 1))


@pytest.mark.parametrize('prior', ['', '1 1 2 0.25 0 0 0'])
def test_explicit_prior_override_is_preserved(prior):
    gazebo, _, context = load('gazebo.launch.py', {
        'enable_rtabmap': 'true', 'rtabmap_marker_priors': prior,
    })
    mapping = arguments(included(gazebo['launch_rtabmap'](context)[0], 'subscribe_rgbd'), context)
    if prior:
        path = Path(mapping['cfg'])
        try:
            assert f'Marker\\Priors = {prior}' in path.read_text()
        finally:
            path.unlink()
    else:
        assert mapping['cfg'] == ''


@pytest.mark.parametrize('lidar', ['false', 'true'])
@pytest.mark.parametrize('color', ['false', 'true'])
def test_simulation_always_spawns_both_camera_pairs(lidar, color):
    document = xacro.process_file(str(ROOT / 'urdf/software_robot/urdf/software_robot.urdf.xacro'), mappings={
        'robot_backend': 'gazebo', 'serial_port': '/dev/ttyUSB0',
        'camera_update_rate': '30', 'enable_lidar': lidar, 'color_cameras': color,
    })
    robot = ET.fromstring(document.toxml())
    sensors = {sensor.get('name'): sensor for sensor in robot.findall('gazebo/sensor')}
    assert {name for name, sensor in sensors.items()
            if sensor.get('type') in ('camera', 'rgbd_camera')} == {
        'front_camera', 'rear_camera', 'rgbd_blue_rgbd', 'rgbd_orange_rgbd',
    }
    for name in ('front_camera', 'rear_camera', 'rgbd_blue_rgbd', 'rgbd_orange_rgbd'):
        assert sensors[name].findtext('always_on') == 'true'
    assert sensors['front_camera'].findtext('topic') == '/front_camera/image_raw'
    assert sensors['rear_camera'].findtext('topic') == '/rear_camera/image_raw'
    assert sensors['rgbd_blue_rgbd'].findtext('topic') == '/rgbd_blue'
    assert sensors['rgbd_orange_rgbd'].findtext('topic') == '/rgbd_orange'


@pytest.mark.parametrize('mapping_enabled', ['false', 'true'])
@pytest.mark.parametrize('lidar', ['false', 'true'])
@pytest.mark.parametrize('disable_blue,disable_orange', [
    ('false', 'false'), ('true', 'false'), ('false', 'true'), ('true', 'true'),
])
def test_disabled_sides_are_excluded_from_bridges_and_mapping(
        mapping_enabled, lidar, disable_blue, disable_orange):
    gazebo, description, context = load('gazebo.launch.py', {
        'enable_rtabmap': mapping_enabled, 'enable_lidar': lidar,
        'rtabmap_marker_priors': '',
        'disable_blue': disable_blue, 'disable_orange': disable_orange,
    })
    rgbd = included(description, 'enable_rviz')
    assert rgbd.condition.evaluate(context)
    _, child, child_context = load('rgbd_sim.launch.py', arguments(rgbd, context))
    active = sum(value == 'false' for value in (disable_blue, disable_orange))
    bridges = [action for action in child.entities
               if isinstance(action, Node) and action.node_package == 'ros_gz_bridge']
    assert sum(node.condition.evaluate(child_context) for node in bridges) == active * 2
    image_bridges = [action for action in description.entities
                     if isinstance(action, Node) and action.node_package == 'ros_gz_image']
    assert sum(node.condition.evaluate(context) for node in image_bridges) == active
    sync = gazebo['launch_rgbd_sync'](context)
    if mapping_enabled == 'true' and active == 0 and lidar == 'false':
        with pytest.raises(RuntimeError, match='requires a camera'):
            gazebo['launch_rtabmap'](context)
        return
    mapping = gazebo['launch_rtabmap'](context)
    if mapping_enabled == 'false':
        assert sync == []
        assert mapping == []
        return
    assert len(sync) == (3 if active == 2 else active)
    settings = arguments(included(mapping[0], 'subscribe_rgbd'), context)
    assert settings['subscribe_rgbd'] == ('true' if active else 'false')
    assert settings['depth'] == settings['subscribe_rgb'] == 'false'
    assert settings['visual_odometry'] == ('true' if lidar == 'false' else 'false')
    assert settings['icp_odometry'] == lidar
    for action in mapping[0].get_sub_entities():
        if isinstance(action, (SetParameter, SetRemap)):
            action.execute(context)
    assert ('rgbd_cameras', 0 if active == 2 else 1) in context.launch_configurations['global_params']
    if active == 1:
        side = 'orange' if disable_blue == 'true' else 'blue'
        assert settings['rgbd_topic'] == f'/rgbd_{side}/rgbd_image'
    elif active == 2:
        assert ('rgbd_images', '/rgbd_images') in context.launch_configurations['ros_remaps']


@pytest.mark.parametrize('disable_blue,disable_orange', [
    ('true', 'false'), ('false', 'true'), ('true', 'true'),
])
def test_disabled_sides_are_absent_from_spawned_sensors(disable_blue, disable_orange):
    document = xacro.process_file(str(ROOT / 'urdf/software_robot/urdf/software_robot.urdf.xacro'), mappings={
        'robot_backend': 'gazebo', 'serial_port': '/dev/ttyUSB0', 'camera_update_rate': '30',
        'disable_blue': disable_blue, 'disable_orange': disable_orange,
    })
    robot = ET.fromstring(document.toxml())
    sensors = {sensor.get('name') for sensor in robot.findall('gazebo/sensor')}
    assert ('front_camera' in sensors) is (disable_blue == 'false')
    assert ('rgbd_blue_rgbd' in sensors) is (disable_blue == 'false')
    assert ('rear_camera' in sensors) is (disable_orange == 'false')
    assert ('rgbd_orange_rgbd' in sensors) is (disable_orange == 'false')


def test_camera_defaults_and_removed_switches():
    for filename in ('launch.py', 'gazebo.launch.py', 'rgbd_sim.launch.py'):
        _, description, context = load(filename, {})
        names = {action.name for action in description.entities
                 if isinstance(action, DeclareLaunchArgument)}
        assert 'enable_rgbd' not in names
        assert 'rtabmap_sync' not in names
        assert context.launch_configurations['disable_blue'] == 'false'
        assert context.launch_configurations['disable_orange'] == 'false'


@pytest.mark.parametrize('model', ['software_robot', 'front_loader', 'ground_drum'])
def test_robot_selection_reaches_description_and_gazebo(model):
    _, description, context = load('launch.py', {'robot_backend': 'gazebo', 'robot_model': model})
    robot = ET.fromstring(arguments(included(description, 'robot_description'), context)['robot_description'])
    assert robot.get('name') == {
        'software_robot': 'software_robot',
        'front_loader': 'front_loader_assembly', 'ground_drum': 'assembly_5',
    }[model]
    control = included(description, 'legacy_webrtc')
    assert control.condition.evaluate(context) is (model == 'software_robot')
    gazebo_arguments = arguments(included(description, 'choose_sim_map'), context)
    assert gazebo_arguments['robot_model'] == model
    _, gazebo, gazebo_context = load('gazebo.launch.py', gazebo_arguments)
    spawn = next(action for action in gazebo.entities
                 if isinstance(action, Node) and action.node_package == 'ros_gz_sim')
    command = [perform_substitutions(gazebo_context, normalize_to_list_of_substitutions(part))
               for part in spawn.cmd]
    assert command[command.index('-name')+1] == ('Bruno' if model == 'software_robot' else model)
    assert float(command[command.index('-z')+1]) > 0
    if model == 'software_robot':
        assert len(robot.findall('ros2_control/joint')) == 8
        return
    filename = 'front_loader_assembly.urdf' if model == 'front_loader' else 'assembly_5.urdf'
    original = ET.parse(ROOT / 'urdf' / model / 'urdf' / filename).getroot()
    assert [(joint.attrib, [(child.tag, child.attrib) for child in joint])
            for joint in robot.findall('joint')] == [
        (joint.attrib, [(child.tag, child.attrib) for child in joint])
        for joint in original.findall('joint')]
    assert [mesh.attrib for mesh in robot.findall('.//mesh')] == [
        mesh.attrib for mesh in original.findall('.//mesh')]
    share = Path(get_package_share_directory('startup'))
    for mesh in robot.findall('.//mesh'):
        uri = mesh.get('filename')
        assert uri.startswith(f'package://startup/urdf/{model}/meshes/')
        assert (share / uri.removeprefix('package://startup/')).is_file()
    assert not included(gazebo, 'enable_rviz').condition.evaluate(gazebo_context)
    for node in gazebo.entities:
        if isinstance(node, Node) and node.condition is not None and node.node_package in (
                'ros_gz_image', 'ros_gz_bridge', 'startup'):
            assert not node.condition.evaluate(gazebo_context)


@pytest.mark.parametrize('model', ['front_loader', 'ground_drum'])
@pytest.mark.parametrize('flag', ['enable_nav2', 'enable_rtabmap', 'enable_lidar'])
def test_previews_reject_unavailable_sensor_and_navigation_modes(model, flag):
    with pytest.raises(RuntimeError, match=flag):
        load('launch.py', {'robot_backend': 'gazebo', 'robot_model': model, flag: 'true'})


@pytest.mark.parametrize('model', ['front_loader', 'ground_drum'])
@pytest.mark.parametrize('backend', ['serial', 'mock'])
def test_preview_selection_requires_gazebo(model, backend):
    with pytest.raises(RuntimeError, match='robot_backend:=gazebo'):
        load('launch.py', {'robot_backend': backend, 'robot_model': model})


@pytest.mark.parametrize('model', ['robot', 'unknown', '../robot'])
def test_robot_selection_rejects_legacy_and_unknown_models(model):
    with pytest.raises(RuntimeError, match='robot_model'):
        load('launch.py', {'robot_backend': 'gazebo', 'robot_model': model})
