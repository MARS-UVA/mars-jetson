"""Check Bruno's control contract, geometry, and independent mechanism motion."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
import xacro
import yaml


ROOT = Path(__file__).resolve().parents[1]
WHEELS = ['front_left_wheel_joint', 'rear_left_wheel_joint',
          'front_right_wheel_joint', 'rear_right_wheel_joint']
MECHANISMS = ['front_arm_joint', 'rear_arm_joint', 'front_drum_joint', 'rear_drum_joint']


@pytest.fixture(scope='module')
def robot():
    document = xacro.process_file(
        str(ROOT / 'urdf/software_robot/urdf/software_robot.urdf.xacro'),
        mappings={'robot_backend': 'gazebo', 'enable_lidar': 'true'},
    )
    return ET.fromstring(document.toxml())


def transform(origin):
    matrix = np.eye(4)
    if origin is None:
        return matrix
    roll, pitch, yaw = map(float, origin.get('rpy', '0 0 0').split())
    cr, cp, cy = map(math.cos, (roll, pitch, yaw))
    sr, sp, sy = map(math.sin, (roll, pitch, yaw))
    matrix[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]]
    matrix[:3, 3] = list(map(float, origin.get('xyz', '0 0 0').split()))
    return matrix


def poses(robot, angles=None):
    result = {'base_link': np.eye(4)}
    remaining = list(robot.findall('joint'))
    while remaining:
        ready = [joint for joint in remaining if joint.find('parent').get('link') in result]
        assert ready, 'Disconnected or cyclic robot tree'
        for joint in ready:
            local = transform(joint.find('origin'))
            angle = (angles or {}).get(joint.get('name'), 0)
            if angle:
                axis = np.array(list(map(float, joint.find('axis').get('xyz').split())))
                cross = np.array([[0, -axis[2], axis[1]],
                                  [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
                rotation = np.eye(4)
                rotation[:3, :3] += math.sin(angle)*cross + (1-math.cos(angle))*(cross @ cross)
                local = local @ rotation
            result[joint.find('child').get('link')] = result[joint.find('parent').get('link')] @ local
            remaining.remove(joint)
    return result


def test_control_interfaces_match_controllers(robot):
    joints = {joint.get('name'): joint for joint in robot.findall('joint')}
    controlled = robot.findall('ros2_control/joint')
    assert {joint.get('name') for joint in controlled} == set(WHEELS + MECHANISMS)
    assert {name for name, joint in joints.items() if joint.get('type') != 'fixed'} == set(WHEELS + MECHANISMS)
    assert not robot.findall('.//mimic')
    for joint in controlled:
        assert joint.find('command_interface').get('name') == 'velocity'
        assert {state.get('name') for state in joint.findall('state_interface')} == {
            'position', 'velocity', 'effort',
        }
    config = yaml.safe_load((ROOT / 'config/controllers.yaml').read_text())
    assert config['arm_drum_controller']['ros__parameters']['joints'] == MECHANISMS
    base = config['base_controller']['ros__parameters']
    assert base['left_wheel_names'] == WHEELS[:2]
    assert base['right_wheel_names'] == WHEELS[2:]
    wheel_poses = poses(robot)
    track = wheel_poses['front_left_wheel'][1, 3] - wheel_poses['front_right_wheel'][1, 3]
    assert track == pytest.approx(base['wheel_separation'], abs=1e-6)
    for name in WHEELS:
        link = robot.find(f"link[@name='{name.removesuffix('_joint')}']")
        radius = float(link.find('collision/geometry/cylinder').get('radius'))
        assert radius == base['wheel_radius']
        # All positive wheel commands roll the blue-forward base along +X.
        axis = wheel_poses[link.get('name')][:3, :3] @ [0, 1, 0]
        np.testing.assert_allclose(axis, [0, 1, 0], atol=1e-7)


@pytest.mark.parametrize('side,other', [('front', 'rear'), ('rear', 'front')])
def test_arms_raise_independently_and_mounts_stay_rigid(robot, side, other):
    neutral = poses(robot)
    raised = poses(robot, {f'{side}_arm_joint': .1, f'{side}_drum_joint': .7})
    assert raised[f'{side}_drums'][2, 3] > neutral[f'{side}_drums'][2, 3]
    np.testing.assert_allclose(raised[f'{other}_drums'], neutral[f'{other}_drums'])
    for name in ('camera_mount', 'camera_mount_1', 'lidar', 'front_camera_link',
                 'rear_camera_link', 'unilidar_link', 'rgbd_blue_link', 'rgbd_orange_link'):
        np.testing.assert_allclose(raised[name], neutral[name])
    assert neutral['front_drums'][0, 3] > 0
    assert neutral['rear_drums'][0, 3] < 0
    for side_name in ('front', 'rear'):
        barrels = robot.find(f"link[@name='{side_name}_drums']")
        assert len(barrels.findall('visual')) == 2
        assert len(barrels.findall('collision')) == 2


def test_camera_optical_axes_match_blue_front_and_orange_rear(robot):
    frames = poses(robot)
    for side, sign, rgbd in [('front', 1, 'blue'), ('rear', -1, 'orange')]:
        for frame in (f'{side}_camera_color_optical_frame', f'rgbd_{rgbd}_optical_frame'):
            direction = frames[frame][:3, 2]
            assert sign*direction[0] > .9
            assert abs(direction[1]) < 1e-6
            assert direction[2] < 0  # Both views tilt down.


def test_meshes_resolve_and_moving_links_have_physical_properties(robot):
    share = Path(get_package_share_directory('startup'))
    for mesh in robot.findall('.//mesh'):
        name = mesh.get('filename')
        assert name.startswith('package://startup/')
        assert (share / name.removeprefix('package://startup/')).is_file()
    for joint in robot.findall('joint'):
        if joint.get('type') == 'fixed':
            continue
        link = robot.find(f"link[@name='{joint.find('child').get('link')}']")
        assert link.find('collision') is not None
        assert float(link.find('inertial/mass').get('value')) > 0
        inertia = link.find('inertial/inertia')
        principal = [float(inertia.get(key)) for key in ('ixx', 'iyy', 'izz')]
        assert min(principal) > 0
        assert 2*max(principal) <= sum(principal)


def test_navigation_footprint_contains_the_updated_robot(robot):
    config = yaml.safe_load((ROOT.parent / 'robot_navigation/config/local_costmap.yaml').read_text())
    footprint = config['local_costmap']['local_costmap']['ros__parameters']['footprint']
    # YAML parses the configured polygon's string as a sequence of points.
    polygon = yaml.safe_load(footprint)
    half_length = max(point[0] for point in polygon)
    half_width = max(point[1] for point in polygon)
    frames = poses(robot)
    for side in ('front', 'rear'):
        joint = robot.find(f"joint[@name='{side}_drum_joint']")
        reach = float(joint.find('origin').get('xyz').split()[0])
        pivot = abs(frames[f'{side}_arm'][0, 3])
        barrel = robot.find(f"link[@name='{side}_drums']/collision")
        radius = float(barrel.find('geometry/cylinder').get('radius'))
        width = abs(float(barrel.find('origin').get('xyz').split()[1]))
        width += float(barrel.find('geometry/cylinder').get('length'))/2
        assert pivot+reach+radius < half_length  # All allowed arm angles.
        assert width < half_width


def test_default_launch_publishes_the_updated_robot():
    from test_sim_gui_launch import arguments, included, load

    _, description, context = load('launch.py', {'robot_backend': 'gazebo'})
    params = arguments(included(description, 'robot_description'), context)
    assert ET.fromstring(params['robot_description']).get('name') == 'software_robot'
