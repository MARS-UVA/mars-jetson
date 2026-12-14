"""Check the berm service and the retained mask seen by costmap subscribers."""

from pathlib import Path
import runpy
import time
from uuid import uuid4

from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.msg import CostmapFilterInfo
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import SetBool
from visualization_msgs.msg import Marker, MarkerArray


SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/berm_danger.py'
BermDanger = runpy.run_path(str(SCRIPT))['BermDanger']
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


@pytest.fixture
def node():
    rclpy.init(args=['--ros-args', '-r', f'__ns:=/berm_test_{uuid4().hex}',
                     '-r', '/arena/markers:=markers', '-r', '/berm_mask:=mask',
                     '-r', '/berm_filter_info:=info', '-r', '/rtabmap/map:=map'])
    server = BermDanger()
    try:
        yield server
    finally:
        server.destroy_node()
        rclpy.shutdown()


def until(node, condition):
    deadline = time.monotonic() + 3
    while not condition():
        assert time.monotonic() < deadline, 'Timed out waiting for berm service or mask'
        rclpy.spin_once(node, timeout_sec=0.05)


def set_obstacle(node, enabled):
    client = node.create_client(SetBool, 'SetBermObstacle')
    assert client.wait_for_service(timeout_sec=3)
    future = client.call_async(SetBool.Request(data=enabled))
    until(node, future.done)
    node.destroy_client(client)
    return future.result()


def outline():
    marker = Marker(ns='Berm', type=Marker.LINE_STRIP)
    marker.header.frame_id = 'map'
    marker.points = [Point(x=x, y=y) for x, y in (
        (4.0, 0.5), (6.0, 0.5), (6.0, 1.5), (4.0, 1.5), (4.0, 0.5))]
    return MarkerArray(markers=[marker])


def read_mask(node):
    # A costmap can start after the mask was last changed.
    masks = []
    sub = node.create_subscription(OccupancyGrid, 'mask', masks.append, LATCHED)
    until(node, lambda: masks)
    node.destroy_subscription(sub)
    return masks[-1]


def test_waits_for_valid_outline_then_enables_by_default(node):
    node.on_markers(MarkerArray(markers=[Marker(ns='Berm', type=Marker.LINE_STRIP)]))
    assert not set_obstacle(node, False).success
    markers = node.create_publisher(MarkerArray, 'markers', 1)
    until(node, lambda: markers.get_subscription_count() > 0)
    markers.publish(outline())
    grid = read_mask(node)
    assert grid.header.frame_id == 'map'
    assert (grid.info.width, grid.info.height) == (40, 20)
    assert grid.info.origin.position.x == 4.0
    assert grid.info.origin.position.y == 0.5
    assert set(grid.data) == {100}
    info = []
    node.create_subscription(CostmapFilterInfo, 'info', info.append, LATCHED)
    until(node, lambda: info)
    assert info[0].filter_mask_topic == '/berm_mask'


def test_repeated_requests_and_marker_refresh_preserve_state(node):
    node.on_markers(outline())
    for enabled in (True, False, False, True, True):
        assert set_obstacle(node, enabled).success
        node.on_markers(outline())
        assert set(read_mask(node).data) == {100 if enabled else 0}


def test_static_map_covers_berm_on_every_service_change(node):
    # Publish the map once. The mask must reach the berm from cell (0, 0)
    # even when the static layer never receives another update.
    pub = node.create_publisher(OccupancyGrid, 'map', LATCHED)
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.origin.position.x = -1.0
    msg.info.origin.position.y = -0.5
    msg.info.resolution = 0.25
    msg.info.width, msg.info.height = 32, 24
    msg.data = [0] * (32 * 24)
    pub.publish(msg)
    until(node, lambda: node.map_geometry is not None)
    node.on_markers(outline())
    for enabled in (True, False, True):
        assert set_obstacle(node, enabled).success
        grid = read_mask(node)
        assert grid.info == msg.info
        assert len(grid.data) == 32 * 24
        assert grid.data[4 * 32 + 20] == (100 if enabled else 0)
        assert grid.data[7 * 32 + 27] == (100 if enabled else 0)
        assert grid.data.count(-1) == 32 * 24 - 8 * 4


def test_map_resize_and_shift_preserve_disabled_state(node):
    node.on_markers(outline())
    assert set_obstacle(node, False).success
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.resolution = 0.5
    msg.info.width, msg.info.height = 4, 4
    msg.info.origin.position.x = 5.0
    node.on_map(msg)
    # Half of the berm is outside this partial map.
    grid = read_mask(node)
    assert grid.data.count(0) == 4
    assert grid.data[4] == 0
    assert grid.data[7] == -1
    msg.info.width = 16
    msg.info.origin.position.x = 0.0
    node.on_map(msg)
    grid = read_mask(node)
    assert grid.info == msg.info
    assert grid.data.count(0) == 8
    assert grid.data[16 + 8] == 0
    assert 100 not in grid.data
