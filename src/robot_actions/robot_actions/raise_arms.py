"""Start the RaiseArms action endpoint for interface development."""

import rclpy
from rclpy.action import ActionServer, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from robot_action_interfaces.action import RaiseArms


class RaiseArmsServer(Node):
    def __init__(self):
        super().__init__('raise_arms')
        self.server = ActionServer(
            self, RaiseArms, 'raise_arms', self.execute, goal_callback=self.on_goal)

    def on_goal(self, _request):
        self.get_logger().warn('RaiseArms is a stub and rejects all goals')
        return GoalResponse.REJECT

    def execute(self, goal_handle):
        goal_handle.abort()
        return RaiseArms.Result(success=False)


def main(args=None):
    rclpy.init(args=args)
    node = RaiseArmsServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
