#!/usr/bin/env python3
"""Toggle a Nav2 keepout mask over the berm so autonomy never drives over it."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

MASK_TOPIC = '/berm_mask'
FILTER_INFO_TOPIC = '/berm_filter_info'
RESOLUTION = 0.05  # Match the costmaps.


class BermDanger(Node):
    def __init__(self):
        super().__init__('berm_danger')
        self.berm_on = False
        self.berm_points = None  # Berm outline from /arena/markers, in the map frame.

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.PublishBermMask = self.create_publisher(OccupancyGrid, MASK_TOPIC, latched)
        # The keepout filter reads this to learn which topic holds the mask.
        self.info_publisher = self.create_publisher(
            CostmapFilterInfo, FILTER_INFO_TOPIC, latched)
        # type 0 = keepout.
        self.info_publisher.publish(CostmapFilterInfo(
            type=0, filter_mask_topic=MASK_TOPIC, base=0.0, multiplier=1.0))

        self.create_subscription(MarkerArray, '/arena/markers', self.on_markers, 1)
        self.create_service(Trigger, 'ToggleBermObstacle', self.toggle_berm_obstacle)

    def on_markers(self, msg):
        for marker in msg.markers:
            if marker.ns == 'Berm' and marker.type == Marker.LINE_STRIP:
                self.berm_points = marker.points

    def toggle_berm_obstacle(self, request, response):
        if self.berm_points is None:
            response.success = False
            response.message = 'No berm marker received on /arena/markers yet'
            return response
        self.berm_on = not self.berm_on
        self.PublishBermMask.publish(self.make_mask())
        response.success = True
        response.message = f'berm_on = {self.berm_on}'
        self.get_logger().info(response.message)
        return response

    def make_mask(self):
        # Mask covers just the berm's bounding box; cells outside it are untouched.
        min_x = min(p.x for p in self.berm_points)
        min_y = min(p.y for p in self.berm_points)
        max_x = max(p.x for p in self.berm_points)
        max_y = max(p.y for p in self.berm_points)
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
