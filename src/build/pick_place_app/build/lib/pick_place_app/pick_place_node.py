import rclpy
from rclpy.node import Node
from moveit_msgs.action import MoveGroup
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient


class MoveArm(Node):
    def __init__(self):
        super().__init__('move_arm')

        self.client = ActionClient(self, MoveGroup, '/move_action')

        self.get_logger().info("Waiting for MoveGroup action server...")
        self.client.wait_for_server()

        self.send_goal()

    def send_goal(self):
        goal_msg = MoveGroup.Goal()

        # Minimal goal (we'll refine later)
        goal_msg.request.group_name = "arm"

        self.get_logger().info("Sending goal...")
        self.client.send_goal_async(goal_msg)


def main():
    rclpy.init()
    node = MoveArm()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()