"""Measure peak ground-truth drift and settled yaw during one Gazebo spin test."""

import argparse
import math
import time

from autonomy_msgs.action import ManageRobot
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data


def yaw(pose):
    q = pose.orientation
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--clockwise', action='store_true', help='request a clockwise 90-degree turn')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('measure_spin')
    client = ActionClient(node, ManageRobot, '/manage_robot')
    poses = []
    node.create_subscription(
        Odometry, '/ground_truth/odom', lambda message: poses.append(message.pose.pose),
        qos_profile_sensor_data)
    try:
        if not client.wait_for_server(timeout_sec=5.0):
            raise SystemExit('The mission manager is unavailable. Start Gazebo first.')
        deadline = time.monotonic() + 5.0
        while not poses and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not poses:
            raise SystemExit('No Gazebo ground-truth odometry received.')
        start = poses[-1]
        poses[:] = [start]

        name = 'spin_test_cw' if args.clockwise else 'spin_test'
        response = client.send_goal_async(ManageRobot.Goal(
            operation=ManageRobot.Goal.RUN_MACHINE, machine_name=name, time_limit_sec=20.0))
        rclpy.spin_until_future_complete(node, response, timeout_sec=5.0)
        if not response.done() or not response.result().accepted:
            raise SystemExit('Spin test goal was not accepted. Check that E-stop is clear.')
        result = response.result().get_result_async()
        rclpy.spin_until_future_complete(node, result, timeout_sec=25.0)
        if not result.done():
            raise SystemExit('Timed out waiting for the Spin test result.')

        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        drift = max(math.hypot(pose.position.x - start.position.x,
                              pose.position.y - start.position.y) for pose in poses)
        delta = yaw(poses[-1]) - yaw(start)
        settled_angle = math.degrees(math.atan2(math.sin(delta), math.cos(delta)))
        outcome = result.result().result
        print(f'{name}: {outcome.outcome}, peak XY drift {drift:.3f} m, '
              f'settled yaw change {settled_angle:+.1f}°')
        return 0 if outcome.success else 1
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
