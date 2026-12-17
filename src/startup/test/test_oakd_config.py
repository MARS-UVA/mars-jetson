"""Check camera stream settings and optical mounting directions."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml


@pytest.mark.parametrize('side', ['blue', 'orange'])
def test_oakd_streams(side):
    """Keep the stereo inputs at twice the RGB rate with matching dimensions."""
    path = Path(__file__).resolve().parents[1] / 'config' / f'oakd_params_{side}.yaml'
    params = yaml.safe_load(path.read_text())['/**']['ros__parameters']
    for stream in ('rgb', 'left', 'right', 'stereo'):
        settings = params[stream]
        assert settings['i_enable_lazy_publisher'] is False
        assert (settings['i_width'], settings['i_height']) == (512, 320)
        assert settings['i_fps'] == (15.0 if stream == 'rgb' else 30.0)
    assert params['rgb']['i_synced'] and params['stereo']['i_synced']


@pytest.mark.parametrize('backend,tilt,mount_z', [
    ('canivore', 30, 0.127), ('serial', 30, 0.127),
    ('gazebo', 15, 0.0508), ('mock', 15, 0.0508),
])
def test_camera_mounts(backend, tilt, mount_z):
    """Check each camera's height and trace its viewing direction to base_link."""
    path = Path(__file__).resolve().parents[1] / 'urdf/robot/urdf/robot.urdf.xacro'
    model = xacro.process_file(str(path), mappings={
        'robot_backend': backend, 'serial_port': '/dev/null', 'camera_update_rate': '15',
    })
    root = ET.fromstring(model.toxml())
    joints = {j.find('child').get('link'): j for j in root.findall('joint')}
    for link in ('front_camera_link', 'rear_camera_link'):
        assert float(joints[link].find('origin').get('xyz').split()[2]) == pytest.approx(mount_z)
    for side, sign in [('blue', 1), ('orange', -1)]:
        frame = f'rgbd_{side}_rgb_camera_optical_frame'
        x, y, z = 0, 0, 1
        while frame != 'base_link':
            joint = joints[frame]
            assert joint.get('type') == 'fixed'
            roll, pitch, yaw = map(float, joint.find('origin').get('rpy').split())
            y, z = math.cos(roll)*y - math.sin(roll)*z, math.sin(roll)*y + math.cos(roll)*z
            x, z = math.cos(pitch)*x + math.sin(pitch)*z, -math.sin(pitch)*x + math.cos(pitch)*z
            x, y = math.cos(yaw)*x - math.sin(yaw)*y, math.sin(yaw)*x + math.cos(yaw)*y
            frame = joint.find('parent').get('link')
        angle = math.radians(tilt)
        expected = (sign * math.cos(angle), 0, -math.sin(angle))
        assert (x, y, z) == pytest.approx(expected, abs=1e-5)
