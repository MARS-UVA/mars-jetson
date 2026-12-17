"""Startup uses the manager and standard drive and arm/drum muxes."""

from pathlib import Path
import runpy

import pytest
import yaml
from launch import LaunchContext
from launch.substitutions import LocalSubstitution
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node


@pytest.mark.parametrize('backend, radius', [
    ('canivore', 0.127), ('serial', 0.127), ('gazebo', 0.1778), ('mock', 0.1778),
])
def test_base_spawner_loads_backend_wheel_radius(backend, radius):
    """Check the order and values of the base controller's parameter files."""
    startup = Path(__file__).resolve().parents[1]
    module = runpy.run_path(str(startup / 'launch/robot.launch.py'))
    context = LaunchContext()
    context.launch_configurations['robot_backend'] = backend
    spawner, = module['spawn_base_controller'](
        context, str(startup / 'config/controllers.yaml'))
    spawner._perform_substitutions(context)
    args = [perform_substitutions(context, part) for part in spawner.cmd
            if not any(isinstance(sub, LocalSubstitution) for sub in part)]
    files = [args[i + 1] for i, arg in enumerate(args) if arg == '--param-file']
    assert len(files) == (2 if backend in ('canivore', 'serial') else 1)
    params = {}
    for name in files:
        params.update(yaml.safe_load(Path(name).read_text())['base_controller']['ros__parameters'])
    assert params['wheel_radius'] == pytest.approx(radius)


@pytest.mark.parametrize('backend', ['gazebo', 'serial', 'mock'])
def test_robot_launch_uses_manager_and_shared_command_mux(backend):
    module = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'launch/robot.launch.py'))
    description = module['generate_launch_description']()
    context = LaunchContext()
    context.launch_configurations['robot_backend'] = backend
    nodes = [node for node in description.entities if isinstance(node, Node)
             and (node.condition is None or node.condition.evaluate(context))]
    executables = [(perform_substitutions(context, normalize_to_list_of_substitutions(node.node_package)),
                    perform_substitutions(context, normalize_to_list_of_substitutions(node.node_executable))) for node in nodes]
    assert ('robot_super_intelligence', 'state_manager') in executables
    assert ('twist_mux', 'twist_mux') in executables
    assert ('topic_tools', 'mux') in executables
    assert ('robot_actions', 'dig_node') in executables
    assert ('robot_actions', 'dump_node') in executables
    assert ('robot_actions', 'raise_arms') in executables
    assert ('robot_actions', 'empty_drums') in executables
    assert ('robot_actions', 'spin') in executables
    expected_odom = '/ground_truth/odom' if backend == 'gazebo' else '/aft_mapped_to_init'
    spin = nodes[executables.index(('robot_actions', 'spin'))]
    spin._perform_substitutions(context)
    spin_params = yaml.safe_load(Path(spin._Node__expanded_parameter_arguments[0][0]).read_text())
    assert next(iter(spin_params.values()))['ros__parameters']['odom_topic'] == expected_odom
    drive = nodes[executables.index(('robot_actions', 'drive_straight'))]
    drive._perform_substitutions(context)
    drive_params = yaml.safe_load(Path(drive._Node__expanded_parameter_arguments[0][0]).read_text())
    assert next(iter(drive_params.values()))['ros__parameters'] == {
        'odom_topic': expected_odom, 'use_sim_time': backend == 'gazebo'}
    command_mux = next(node for node, executable in zip(nodes, executables)
                       if executable == ('twist_mux', 'twist_mux'))
    command_mux._perform_substitutions(context)
    params = [yaml.safe_load(Path(path).read_text())
              for path, _ in command_mux._Node__expanded_parameter_arguments]
    assert params[0]['/**/command_mux']['ros__parameters']['topics']['spin']['topic'] == 'cmd_vel/spin'
    assert (params[0]['/**/command_mux']['ros__parameters']['topics']['drive_straight']['topic']
            == 'cmd_vel/drive_straight')
    assert not any(package == 'robot_state_controller'
                   or executable in ('command_mux', 'command_watchdog')
                   for package, executable in executables)
