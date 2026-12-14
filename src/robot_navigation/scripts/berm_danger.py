#!/usr/bin/env python3
"""Publish the berm as a Nav2 keepout until a caller explicitly disables it."""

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

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mask_publisher = self.create_publisher(OccupancyGrid, MASK_TOPIC, latched)
        # The keepout filter reads this to learn which topic holds the mask.
        self.info_publisher = self.create_publisher(
            CostmapFilterInfo, FILTER_INFO_TOPIC, latched)
        # type 0 = keepout.
        self.info_publisher.publish(CostmapFilterInfo(
            type=0, filter_mask_topic=MASK_TOPIC, base=0.0, multiplier=1.0))

        self.create_subscription(MarkerArray, '/arena/markers', self.on_markers, 1)
        self.create_service(SetBool, 'SetBermObstacle', self.set_berm_obstacle)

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
        # Mask covers just the berm's bounding box; cells outside it are untouched.
        min_x, min_y, max_x, max_y = self.bounds
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.resolution = RESOLUTION
        grid.info.width = math.ceil((max_x - min_x) / RESOLUTION)
        grid.info.height = math.ceil((max_y - min_y) / RESOLUTION)
        grid.info.origin.position.x = min_x
        grid.info.origin.position.y = min_y
        grid.info.origin.orientation.w = 1.0
        # 100 = lethal keepout, 0 = free.
        grid.data = [100 if self.berm_on else 0] * (grid.info.width * grid.info.height)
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
