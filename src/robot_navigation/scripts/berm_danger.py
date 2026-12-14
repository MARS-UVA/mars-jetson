#!/usr/bin/env python3
"""Publish the berm as a Nav2 keepout until a caller explicitly disables it."""

from array import array
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import SetBool
from visualization_msgs.msg import Marker, MarkerArray

MASK_TOPIC = '/berm_mask'
FILTER_INFO_TOPIC = '/berm_filter_info'
RESOLUTION = 0.05  # Match the costmaps.


class BermDanger(Node):
    def __init__(self):
        super().__init__('berm_danger')
        self.berm_on = True
        self.bounds = None
        self.map_geometry = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mask_publisher = self.create_publisher(OccupancyGrid, MASK_TOPIC, latched)
        # The keepout filter reads this to learn which topic holds the mask.
        self.info_publisher = self.create_publisher(
            CostmapFilterInfo, FILTER_INFO_TOPIC, latched)
        # type 0 = keepout.
        self.info_publisher.publish(CostmapFilterInfo(
            type=0, filter_mask_topic=MASK_TOPIC, base=0.0, multiplier=1.0))

        self.create_subscription(MarkerArray, '/arena/markers', self.on_markers, 1)
        self.create_subscription(OccupancyGrid, '/rtabmap/map', self.on_map, latched)
        self.create_service(SetBool, 'SetBermObstacle', self.set_berm_obstacle)

    def on_map(self, msg):
        # Follow the same axis-aligned grid as the global costmap's static layer.
        info = msg.info
        origin = info.origin.position
        if (msg.header.frame_id != 'map' or not info.width or not info.height
                or info.resolution <= 0
                or not all(math.isfinite(v) for v in (origin.x, origin.y, info.resolution))):
            return
        geometry = (origin.x, origin.y, info.resolution, info.width, info.height)
        if geometry != self.map_geometry:
            self.map_geometry = geometry
            if self.bounds is not None:
                self.mask_publisher.publish(self.make_mask())

    def on_markers(self, msg):
        for marker in msg.markers:
            if (marker.ns != 'Berm' or marker.type != Marker.LINE_STRIP
                    or marker.action != Marker.ADD or marker.header.frame_id != 'map'
                    or not marker.points):
                continue
            # arena_markers_node publishes the outline directly in map coordinates.
            xs, ys = zip(*((p.x, p.y) for p in marker.points))
            if not all(math.isfinite(value) for value in (*xs, *ys)):
                continue
            bounds = min(xs), min(ys), max(xs), max(ys)
            if bounds[0] == bounds[2] or bounds[1] == bounds[3]:
                continue
            # The marker is repeated every second. Preserve the requested state.
            if bounds != self.bounds:
                self.bounds = bounds
                self.mask_publisher.publish(self.make_mask())
            return

    def set_berm_obstacle(self, request, response):
        if self.bounds is None:
            response.success = False
            response.message = 'No valid berm outline received on /arena/markers yet'
            return response
        if self.berm_on != request.data:
            self.berm_on = request.data
            self.mask_publisher.publish(self.make_mask())
        response.success = True
        response.message = f'berm_on = {self.berm_on}'
        self.get_logger().info(response.message)
        return response

    def make_mask(self):
        min_x, min_y, max_x, max_y = self.bounds
        if self.map_geometry is None:
            # The local costmap can start before RTAB-Map publishes its first map.
            x, y, resolution = min_x, min_y, RESOLUTION
            width = math.ceil((max_x - min_x) / resolution)
            height = math.ceil((max_y - min_y) / resolution)
        else:
            # Jazzy's keepout filter refreshes from costmap cell (0, 0) up to
            # the mask dimensions. A cropped mask can leave stale lethal cells.
            x, y, resolution, width, height = self.map_geometry
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.resolution = resolution
        grid.info.width = width
        grid.info.height = height
        grid.info.origin.position.x = x
        grid.info.origin.position.y = y
        grid.info.origin.orientation.w = 1.0

        def edge(value, origin, size):
            # Select grid cells by center, clipped to the current map.
            return max(0, min(size, math.ceil((value - origin) / resolution - 0.5)))

        left, right = edge(min_x, x, width), edge(max_x, x, width)
        bottom, top = edge(min_y, y, height), edge(max_y, y, height)
        # Nav2 ignores -1. Filling the background with 0 would clear unknown space.
        grid.data = array('b', [-1]) * (width * height)
        row = array('b', [100 if self.berm_on else 0]) * (right - left)
        for j in range(bottom, top):
            grid.data[j * width + left:j * width + right] = row
        return grid


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BermDanger()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
