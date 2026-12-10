"""Startup uses the manager and standard drive and arm/drum muxes."""

from pathlib import Path
import runpy

import pytest
import yaml
from launch import LaunchContext
from launch.actions import OpaqueFunction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node


@pytest.mark.parametrize('backend', ['gazebo', 'serial', 'mock'])
def test_robot_launch_uses_manager_and_shared_command_mux(backend):
    module = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'launch/robot.launch.py'))
    description = module['generate_launch_description']()
    context = LaunchContext()
    context.launch_configurations['robot_backend'] = backend
    nodes = [node for node in description.entities if isinstance(node, Node)
             and (node.condition is None or node.condition.evaluate(context))]
    for action in description.entities:
        if isinstance(action, OpaqueFunction):
            nodes.extend(action.execute(context))
    executables = [(perform_substitutions(context, normalize_to_list_of_substitutions(node.node_package)),
                    perform_substitutions(context, normalize_to_list_of_substitutions(node.node_executable))) for node in nodes]
    assert ('robot_super_intelligence', 'state_manager') in executables
    assert ('twist_mux', 'twist_mux') in executables
    assert ('topic_tools', 'mux') in executables
    assert ('robot_actions', 'dig_node') in executables
    assert ('robot_actions', 'dump_node') in executables
    assert (('robot_actions', 'spin') in executables) is (backend == 'gazebo')
    command_mux = next(node for node, executable in zip(nodes, executables)
                       if executable == ('twist_mux', 'twist_mux'))
    command_mux._perform_substitutions(context)
    params = [yaml.safe_load(Path(path).read_text())
              for path, _ in command_mux._Node__expanded_parameter_arguments]
    has_spin_input = any(
        node.get('ros__parameters', {}).get('topics.spin.topic') == 'cmd_vel/spin'
        for parameter_file in params for node in parameter_file.values())
    assert has_spin_input is (backend == 'gazebo')
    assert not any(package == 'robot_state_controller'
                   or executable in ('command_mux', 'command_watchdog')
                   for package, executable in executables)
