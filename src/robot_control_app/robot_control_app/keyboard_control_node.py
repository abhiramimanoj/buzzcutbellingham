import sys
import select
import termios
import tty
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class KeyboardTeleop(Node):

    def __init__(self):
        super().__init__('keyboard_teleop')

        # PARAMETERS
        self.controller_topic = '/arm_controller/joint_trajectory'

        self.joint_names = [
            'fr3_joint1',
            'fr3_joint2',
            'fr3_joint3',
            'fr3_joint4',
            'fr3_joint5',
            'fr3_joint6',
            'fr3_joint7',
        ]

        # FR3 joint limits (radians)
        self.joint_limits = {
            'fr3_joint1': (-2.617, 2.617),
            'fr3_joint2': (-1.830, 1.830),
            'fr3_joint3': (-2.617, 2.617),
            'fr3_joint4': (-3.071, -0.070),
            'fr3_joint5': (-2.617, 2.617),
            'fr3_joint6': (-0.017, 3.757),
            'fr3_joint7': (-2.617, 2.617),
        }

        self.step = 0.08  # radians (increased for more visible motion)
        self.goal_tolerance = 0.01  # radians

        # STATE
        self.joint_positions = {}
        # rate limiting
        self._last_action_time = 0.0
        self._min_interval = 0.35  # seconds

        # SUBSCRIBERS
        self.create_subscription(JointState, '/joint_states', self.joint_callback, 10)

        # CONTROLLER ACTION CLIENT
        self.action_name = '/arm_controller/follow_joint_trajectory'
        self.traj_client = ActionClient(self, FollowJointTrajectory, self.action_name)

        # TERMINAL
        self.settings = termios.tcgetattr(sys.stdin)

        self.get_logger().info("Keyboard Teleop Ready")
        self.get_logger().info(self.controls())

    def controls(self):
        return """
Controls:
q/a : joint1 +/−
w/s : joint2 +/−
e/d : joint3 +/−
r/f : joint4 +/−
t/g : joint5 +/−
y/h : joint6 +/−
u/j : joint7 +/−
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

    def _have_all_joint_states(self):
        return all(n in self.joint_positions for n in self.joint_names)

    def move_joint(self, joint_name, delta):
        # simple rate limiter: ignore very rapid repeated keypresses
        now = time.time()
        if now - self._last_action_time < self._min_interval:
            self.get_logger().warn("Ignoring keypress: rate limit")
            return

        # ensure we have a full joint_states snapshot before commanding
        wait_deadline = time.time() + 2.0
        while rclpy.ok() and not self._have_all_joint_states() and time.time() < wait_deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

        if not self._have_all_joint_states():
            self.get_logger().error("Joint states not yet available for all joints — ignoring keypress")
            return

        current_positions = [self.get_current_joint(name) for name in self.joint_names]
        target_positions = current_positions.copy()
        target_index = self.joint_names.index(joint_name)
        
        # Compute target with incremental delta, then clamp within limits
        target_positions[target_index] = current_positions[target_index] + delta
        min_limit, max_limit = self.joint_limits[joint_name]
        target_positions[target_index] = max(min_limit, min(max_limit, target_positions[target_index]))

        # publish a full-joint trajectory; the controller expects all joints by default
        trajectory = JointTrajectory()
        trajectory.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = target_positions
        point.time_from_start = Duration(sec=1, nanosec=0)
        trajectory.points = [point]

        self.get_logger().info(
            f"{joint_name}: current={current_positions[target_index]:.3f} rad, "
            f"target={target_positions[target_index]:.3f} rad"
        )

        if not self.traj_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error("Trajectory action server not available")
            return

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        
        # Set strict goal tolerance for consistent motion
        goal.goal_tolerance = [
            JointTolerance(name=name, position=self.goal_tolerance)
            for name in self.joint_names
        ]

        send_future = self.traj_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warn("✖ Controller rejected trajectory goal")
            return

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result

        if result.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
            # Re-read position after motion completes to verify final state
            rclpy.spin_once(self, timeout_sec=0.05)
            final_position = self.get_current_joint(joint_name)
            self.get_logger().info(
                f"✔ Motion done | final={final_position:.3f} rad "
                f"(delta from target: {abs(final_position - target_positions[target_index]):.4f} rad)"
            )
        else:
            self.get_logger().warn(f"✖ Controller error code: {result.error_code}")

        self._last_action_time = time.time()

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