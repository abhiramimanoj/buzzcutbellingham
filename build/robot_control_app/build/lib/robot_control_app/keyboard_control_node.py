import sys
import select
import termios
import tty
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from sensor_msgs.msg import JointState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes


class KeyboardTeleop(Node):

    def __init__(self):
        super().__init__('keyboard_teleop')

        # PARAMETERS
        self.group_name = 'arm'
        self.action_name = '/move_action'

        self.joint_names = [
            'fr3_joint1',
            'fr3_joint2',
            'fr3_joint3',
            'fr3_joint4',
            'fr3_joint5',
            'fr3_joint6',
            'fr3_joint7',
        ]

        self.step = 0.1  # radians

        # STATE
        self.joint_positions = {}

        # SUBSCRIBERS
        self.create_subscription(JointState, '/joint_states', self.joint_callback, 10)

        # ACTION CLIENT
        self.client = ActionClient(self, MoveGroup, self.action_name)

        # TERMINAL
        self.settings = termios.tcgetattr(sys.stdin)

        self.get_logger().info("Keyboard Teleop Ready")
        self.get_logger().info(self.controls())

    def controls(self):
        return """
Controls:
q/a : joint1 +/-
w/s : joint2 +/-
e/d : joint3 +/-
r/f : joint4 +/-
t/g : joint5 +/-
y/h : joint6 +/-
u/j : joint7 +/-
x   : exit
"""

    def joint_callback(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.joint_positions[name] = pos

    def read_key(self):
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = None
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def get_current_joint(self, name):
        if name in self.joint_positions:
            return self.joint_positions[name]
        else:
            return 0.0

    def move_joint(self, joint_name, delta):
        current = self.get_current_joint(joint_name)
        target = current + delta

        constraint = JointConstraint()
        constraint.joint_name = joint_name
        constraint.position = target
        constraint.tolerance_above = 0.01
        constraint.tolerance_below = 0.01
        constraint.weight = 1.0

        constraints = Constraints()
        constraints.joint_constraints = [constraint]

        goal = MoveGroup.Goal()
        goal.request.group_name = self.group_name
        goal.request.goal_constraints = [constraints]
        goal.request.allowed_planning_time = 2.0
        goal.request.num_planning_attempts = 1

        goal.planning_options.plan_only = False

        self.get_logger().info(f"{joint_name} -> {target:.2f} rad")

        self.client.wait_for_server()

        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected")
            return

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result

        if result.error_code.val == MoveItErrorCodes.SUCCESS:
            self.get_logger().info("✔ Motion done")
        else:
            self.get_logger().warn(f"✖ Failed: {result.error_code.val}")

    def run(self):
        while rclpy.ok():
            key = self.read_key()

            if key is None:
                continue

            if key == 'x':
                break

            mapping = {
                'q': (0, +1), 'a': (0, -1),
                'w': (1, +1), 's': (1, -1),
                'e': (2, +1), 'd': (2, -1),
                'r': (3, +1), 'f': (3, -1),
                't': (4, +1), 'g': (4, -1),
                'y': (5, +1), 'h': (5, -1),
                'u': (6, +1), 'j': (6, -1),
            }

            if key in mapping:
                idx, direction = mapping[key]
                joint_name = self.joint_names[idx]
                self.move_joint(joint_name, direction * self.step)


def main():
    rclpy.init()
    node = KeyboardTeleop()

    try:
        node.run()
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()