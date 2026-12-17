"""Check the hardware mapper settings without starting any drivers."""

from pathlib import Path
import runpy

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions
import pytest
import yaml


LAUNCH = Path(__file__).resolve().parents[1] / 'launch'


def hardware_mapper(rtabmap_marker_priors='', **settings):
    context = LaunchContext()
    context.launch_configurations.update(
        ros_namespace='/', enable_rtabmap='true',
        rtabmap_marker_priors=rtabmap_marker_priors, **settings)
    startup = runpy.run_path(str(LAUNCH / 'launch.py'))
    for action in startup['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    physical = runpy.run_path(str(LAUNCH / 'physical.launch.py'))
    mapper, = physical['launch_rtabmap'](context)
    mapper._perform_substitutions(context)
    return mapper, context


def mapper_parameters(**settings):
    mapper, _ = hardware_mapper(**settings)
    filename, _ = mapper._Node__expanded_parameter_arguments[0]
    return yaml.safe_load(Path(filename).read_text())['/rtabmap']['ros__parameters']


@pytest.mark.parametrize('backend', ['serial', 'canivore'])
@pytest.mark.parametrize('arena, prior, expected', [
    ('ARENA_12X12', 'auto', '1 0 0 0.25 1.57079632679 0 1.57079632679'),
    ('ARENA_NASA', 'auto', '1 0.005 1 0.25 1.57079632679 0 1.57079632679'),
    ('ARENA_12X12', '1 2 3 0.4 0 0 0', '1 2 3 0.4 0 0 0'),
    ('ARENA_12X12', '', ''),
])
def test_hardware_tag_prior(backend, arena, prior, expected):
    """Check the pose sent to RTAB-Map, including explicit overrides."""
    params = mapper_parameters(
        robot_backend=backend, arena_name=arena, rtabmap_marker_priors=prior)
    if not expected:
        assert params['config_path'] == ''
        return
    path = Path(params['config_path'])
    try:
        assert f'Marker\\Priors = {expected}' in path.read_text().splitlines()
    finally:
        path.unlink()


@pytest.mark.parametrize('backend', ['serial', 'canivore'])
def test_mapper_uses_filtered_lidar(backend):
    mapper, _ = hardware_mapper(robot_backend=backend)
    assert dict(mapper.expanded_remapping_rules)['scan_cloud'] == (
        '/unilidar/assembled_cloud_filtered')


def crop_removes(name, x, y, z):
    """Check a base_link point against a negative crop box."""
    config = LAUNCH.parent / 'config' / 'cropboxes' / f'{name}_cropbox.yaml'
    box = yaml.safe_load(config.read_text())[f'{name}_crop_box_filter']['ros__parameters']
    assert box['input_frame'] == 'base_link'
    assert box['negative'] is True
    return all(box[f'min_{axis}'] <= value <= box[f'max_{axis}']
               for axis, value in zip('xyz', (x, y, z)))


def test_footprint_crop_covers_padded_width_and_keeps_floor():
    """Check the footprint stage independently of the wider side crop."""
    def removed(x, y, z):
        return crop_removes('footprint', x, y, z)

    for sign in (-1, 1):
        assert removed(sign * 0.55, sign * 0.34, -0.036)
        assert not removed(sign * 0.82, 0, -0.036)
        assert not removed(0.377, sign * 0.370, -0.078)
        assert removed(0.55, sign * 0.40, -0.036)
        assert not removed(0.55, sign * 0.401, -0.036)
    assert not removed(0.55, 0, -0.0762)
    assert not removed(0.55, 0, 0.01)


def test_side_crop_removes_low_returns_only_beside_chassis():
    """Cover both recorded side clusters and the edges of the exclusion region."""
    assert crop_removes('side', -0.071, -0.475, -0.038)
    assert crop_removes('side', 0.036, 0.562, -0.028)
    for sign in (-1, 1):
        assert crop_removes('side', sign * 0.33, sign * 0.65, 0.06)
        assert not crop_removes('side', sign * 0.34, 0.5, 0)
        assert not crop_removes('side', 0, sign * 0.66, 0)
        assert not crop_removes('side', 0, sign * 0.5, -0.0762)
        assert not crop_removes('side', 0, sign * 0.5, 0.061)


def test_electronics_box_crop_preserves_side_returns():
    """Cover the central cluster and leave the separate left-side cluster visible."""
    assert crop_removes('electronics_box', 0, 0, 0.27)
    assert crop_removes('electronics_box', 0.175, 0.123, 0.30)
    assert not crop_removes('electronics_box', -0.11, 0.41, 0.19)
    assert not crop_removes('electronics_box', 0, 0.16, 0.27)
    assert not crop_removes('electronics_box', 0, 0, 0.35)
    assert not crop_removes('electronics_box', 0, 0, -0.0762)


def mapper_arguments(backend):
    """Return RTAB-Map arguments before the ROS options."""
    mapper, context = hardware_mapper(robot_backend=backend)
    args = []
    for part in mapper.cmd[1:]:
        arg = perform_substitutions(context, part)
        if arg == '--ros-args':
            break
        args.append(arg)
    return args


@pytest.mark.parametrize('backend', ['serial', 'canivore'])
def test_slow_updates_do_not_trigger_eviction(backend):
    """Disable the processing time threshold for hardware mapping."""
    args = mapper_arguments(backend)
    assert float(args[args.index('--Rtabmap/TimeThr') + 1]) == 0.0


@pytest.mark.parametrize('backend', ['serial', 'canivore'])
def test_ground_limit_relative_to_wheels(backend):
    args = mapper_arguments(backend)
    assert args[args.index('--Grid/MapFrameProjection') + 1] == 'false'
    limit = float(args[args.index('--Grid/MaxGroundHeight') + 1])
    floor = 0.0508 - 0.127  # axle height minus the physical wheel radius
    assert limit - floor == pytest.approx(0.047)


@pytest.mark.parametrize('backend', ['serial', 'canivore'])
def test_fresh_hardware_map_by_default(backend, tmp_path, monkeypatch):
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.delenv('ROS_HOME', raising=False)
    params = mapper_parameters(robot_backend=backend)
    assert params['database_path'] == str(tmp_path / '.ros' / 'rtabmap_hardware.db')
    assert params['delete_db_on_start'] is True


def test_default_database_respects_ros_home(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    params = mapper_parameters(robot_backend='serial')
    assert params['database_path'] == str(tmp_path / 'rtabmap_hardware.db')
    assert params['delete_db_on_start'] is True


@pytest.mark.parametrize('filename', ['rtabmap_hardware.db', 'rtabmap.db', 'field test.db'])
def test_explicit_database_is_preserved(filename, tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    path = str(tmp_path / filename)
    params = mapper_parameters(robot_backend='canivore', rtabmap_database_path=path)
    assert params['database_path'] == path
    assert params['delete_db_on_start'] is False


def test_only_gated_tags_reach_mapper():
    mapper, _ = hardware_mapper(robot_backend='canivore')
    remaps = dict(mapper.expanded_remapping_rules)
    assert remaps['apriltag/detections'] == '/detections'
    assert remaps['tag_detections'] == '~/unused_tag_detections'
