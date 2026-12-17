"""Check the generated L2 transforms without launching hardware."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import xacro


MODEL = Path(__file__).resolve().parents[1] / 'urdf/robot/urdf/robot.urdf.xacro'


@pytest.mark.parametrize('backend', ['canivore', 'serial', 'gazebo', 'mock'])
def test_lidar_mount(backend):
    """Check the cable direction in blue-forward axes and the fixed sensor frames."""
    model = xacro.process_file(str(MODEL), mappings={
        'robot_backend': backend, 'serial_port': '/dev/ttyACM0',
        'enable_lidar': 'true', 'camera_update_rate': '30',
    })
    root = ET.fromstring(model.toxml())

    def joint(name, parent, child):
        element = root.find(f"joint[@name='{name}']")
        assert element.get('type') == 'fixed'
        assert element.find('parent').get('link') == parent
        assert element.find('child').get('link') == child
        return element.find('origin')

    cad = joint('blue_forward_base_joint', 'base_link', 'frame_assembly')
    mount = joint('unilidar_joint', 'frame_assembly', 'unilidar_link')
    height = float(mount.get('xyz').split()[2])
    roll, pitch, yaw = map(float, mount.get('rpy').split())
    yaw += float(cad.get('rpy').split()[2])
    assert pitch == 0
    for side in ('front_left', 'front_right', 'rear_left', 'rear_right'):
        wheel = root.find(f"link[@name='{side}_wheel']/collision/geometry/cylinder")
        assert float(wheel.get('radius')) == pytest.approx(
            0.127 if backend in ('serial', 'canivore') else 0.1778)
    if backend in ('gazebo', 'mock'):
        assert height == pytest.approx(0.55)
        assert roll == 0
        assert yaw == pytest.approx(math.radians(22.5))
        assert root.find("link[@name='unilidar_imu']") is None
        return

    axle = root.find("joint[@name='front_left_wheel_joint']/origin")
    floor_z = float(axle.get('xyz').split()[2]) - 0.127
    assert height - floor_z == pytest.approx(0.589)
    assert roll == pytest.approx(math.pi)
    assert yaw - math.pi == pytest.approx(math.radians(-22.5))
    joint('unilidar_cloud_joint', 'unilidar_link', 'unilidar_lidar')
    imu = joint('unilidar_imu_joint', 'unilidar_lidar', 'unilidar_imu')
    assert list(map(float, imu.get('xyz').split())) == [-0.007698, -0.014655, 0.00667]
