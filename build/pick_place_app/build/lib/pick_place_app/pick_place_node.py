import math
from copy import deepcopy

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import RobotState, RobotTrajectory
from moveit_msgs.srv import GetCartesianPath
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class PickPlaceNode(Node):
    ARM_JOINT_NAMES = [
        "fr3_joint1",
        "fr3_joint2",
        "fr3_joint3",
        "fr3_joint4",
        "fr3_joint5",
        "fr3_joint6",
        "fr3_joint7",
    ]

    def __init__(self):
        super().__init__("pick_place_node")

        self.group_name = "arm"
        self.ee_link = "fr3_link8"
        self.world_frame = "world"

        # Action and service clients
        self.trajectory_client = ActionClient(
            self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory"
        )
        self.cartesian_client = self.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.joint_state_sub = self.create_subscription(
            JointState, "/joint_states", self.joint_state_callback, 10
        )
        
        # Vacuum gripper publisher
        self.vacuum_pub = self.create_publisher(Bool, "/vacuum_gripper/activate", 10)

        # Home and target positions
        self.home_joint_positions = [
            0.0,
            -0.7853981633974483,
            0.0,
            -2.356194490192345,
            0.0,
            1.5707963267948966,
            0.7853981633974483,
        ]

        # Pick pose (safe, reachable location)
        self.pick_pose = self.make_pose_stamped(0.25, 0.00, 0.50)
        # Place pose (0.25m left from pick)
        self.place_pose = self.make_pose_stamped(0.25, 0.25, 0.50)

        self.latest_joint_state = None
        self.current_ee_pose = None
        self.cartesian_step = 0.10

        self.get_logger().info("Waiting for FollowJointTrajectory action server...")
        if not self.trajectory_client.wait_for_server(timeout_sec=20.0):
            raise RuntimeError("FollowJointTrajectory action server not available")

        self.get_logger().info("Waiting for Cartesian path service...")
        if not self.cartesian_client.wait_for_service(timeout_sec=20.0):
            raise RuntimeError("Compute Cartesian Path service not available")

        self.wait_for_joint_state()
        self.get_logger().info("Connected to MoveIt")

    def run_sequence(self):
        self.get_logger().info("===== Starting simplified pick and place sequence =====")

        # Step 1: Move to home
        if not self.move_to_home():
            return False

        # Step 2: Move to object
        if not self.move_to_object():
            return False

        # Step 3: Move straight down
        if not self.move_cartesian(0.0, 0.0, -self.cartesian_step, "Move down to pick"):
            return False

        # Step 4: Grasp (activate vacuum gripper)
        self.get_logger().info("Activating vacuum gripper...")
        self.vacuum_pub.publish(Bool(data=True))
        rclpy.spin_once(self, timeout_sec=0.5)
        self.get_logger().info("✓ Grasp completed")

        # Step 5: Move straight up
        if not self.move_cartesian(0.0, 0.0, self.cartesian_step, "Move up after grasp"):
            return False

        # Step 6: Rotate base joint +90 degrees
        if not self.rotate_joint_1(math.pi / 2.0):
            return False

        # Step 7: Move to place pose
        if not self.move_to_place():
            return False

        # Step 8: Move straight down
        if not self.move_cartesian(0.0, 0.0, -self.cartesian_step, "Move down to place"):
            return False

        # Step 9: Release (deactivate vacuum gripper)
        self.get_logger().info("Deactivating vacuum gripper...")
        self.vacuum_pub.publish(Bool(data=False))
        rclpy.spin_once(self, timeout_sec=0.5)
        self.get_logger().info("✓ Release completed")

        # Step 10: Move straight up
        if not self.move_cartesian(0.0, 0.0, self.cartesian_step, "Move up after release"):
            return False

        # Step 11: Return to home
        if not self.move_to_home():
            return False

        self.get_logger().info("===== Pick and place sequence complete =====")
        return True

    def move_to_home(self):
        """Move to home joint configuration using direct trajectory execution"""
        current_joints = self.get_current_joint_positions()
        self.get_logger().info(f"move_to_home(): current={self.format_joint_positions(current_joints)}")
        self.get_logger().info(f"move_to_home(): target={self.format_joint_positions(self.home_joint_positions)}")
        
        # Check if already at home (within tolerance)
        home_diff = sum(abs(c - h) for c, h in zip(current_joints, self.home_joint_positions))
        if home_diff < 0.1:
            self.get_logger().info("move_to_home(): Already at home, skipping execution")
            self.update_cached_joint_state(self.home_joint_positions)
            return True
        
        return self.move_to_joint_state(self.home_joint_positions, "Move to home", duration_sec=5.0)

    def move_to_object(self):
        """Move to object (pick) pose using Cartesian path"""
        self.get_logger().info(
            f"move_to_object(): xyz=({self.pick_pose.pose.position.x:.3f}, "
            f"{self.pick_pose.pose.position.y:.3f}, {self.pick_pose.pose.position.z:.3f})"
        )
        return self.move_cartesian_to_pose(self.pick_pose, "Move to object pose")

    def move_to_place(self):
        """Move to place pose using Cartesian path"""
        self.get_logger().info(
            f"move_to_place(): xyz=({self.place_pose.pose.position.x:.3f}, "
            f"{self.place_pose.pose.position.y:.3f}, {self.place_pose.pose.position.z:.3f})"
        )
        return self.move_cartesian_to_pose(self.place_pose, "Move to place pose")

    def move_cartesian_to_pose(self, target_pose, label):
        """Move to target pose using Cartesian path"""
        request = GetCartesianPath.Request()
        request.header.frame_id = self.world_frame
        request.group_name = self.group_name
        request.link_name = self.ee_link
        request.waypoints = [target_pose.pose]
        request.max_step = 0.005
        request.jump_threshold = 0.0
        request.avoid_collisions = True
        request.start_state = self.make_robot_state_from_joint_state()

        future = self.cartesian_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        response = future.result()

        if response is None:
            self.get_logger().error(f"{label}: No response from Cartesian path service")
            return False

        if len(response.solution.joint_trajectory.points) == 0:
            self.get_logger().error(f"{label}: No Cartesian path found")
            return False

        self.get_logger().info(f"{label}: Cartesian path computed ({len(response.solution.joint_trajectory.points)} points)")

        if not self.execute_trajectory(response.solution, label):
            return False

        # Update current pose and joint state
        self.current_ee_pose = deepcopy(target_pose)
        if len(response.solution.joint_trajectory.points) > 0:
            final_point = response.solution.joint_trajectory.points[-1]
            if len(final_point.positions) == len(self.ARM_JOINT_NAMES):
                self.update_cached_joint_state(final_point.positions)

        return True

    def move_to_joint_state(self, target_joints, label, duration_sec=5.0):
        """Move to target joint configuration using direct trajectory execution"""
        trajectory = JointTrajectory()
        trajectory.joint_names = self.ARM_JOINT_NAMES

        # Create trajectory point
        point = JointTrajectoryPoint()
        point.positions = target_joints
        point.velocities = [0.0] * len(target_joints)
        point.time_from_start.sec = int(duration_sec)
        point.time_from_start.nanosec = int((duration_sec - int(duration_sec)) * 1e9)

        trajectory.points = [point]

        result = self.execute_trajectory(trajectory, label)
        if result:
            self.update_cached_joint_state(target_joints)
        return result

    def rotate_joint_1(self, angle_rad):
        """Rotate joint 1 (base) by specified angle (radians)"""
        current_joints = self.get_current_joint_positions()
        new_joints = list(current_joints)
        new_joints[0] += angle_rad

        angle_deg = math.degrees(angle_rad)
        self.get_logger().info(f"rotate_joint_1(): +{angle_deg:.1f} degrees")

        return self.move_to_joint_state(new_joints, f"Rotate base +{angle_deg:.1f}°", duration_sec=3.0)

    def execute_trajectory(self, trajectory, label):
        """Execute trajectory using FollowJointTrajectory action"""
        # Extract the joint trajectory from the RobotTrajectory
        if hasattr(trajectory, 'joint_trajectory'):
            joint_traj = trajectory.joint_trajectory
        else:
            joint_traj = trajectory

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = joint_traj

        send_future = self.trajectory_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f"FollowJointTrajectory rejected goal for: {label}")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=60.0)
        result = result_future.result()

        if result is None:
            self.get_logger().error(f"No result from FollowJointTrajectory for: {label}")
            return False

        self.get_logger().info(f"✓ {label}: Executed successfully")
        return True

    def move_cartesian(self, dx, dy, dz, label):
        """Move end-effector straight line by (dx, dy, dz)"""
        if self.current_ee_pose is None:
            self.get_logger().error("Current end-effector pose is unknown")
            return False

        target_pose = deepcopy(self.current_ee_pose)
        target_pose.pose.position.x += dx
        target_pose.pose.position.y += dy
        target_pose.pose.position.z += dz

        request = GetCartesianPath.Request()
        request.header.frame_id = self.world_frame
        request.group_name = self.group_name
        request.link_name = self.ee_link
        request.waypoints = [target_pose.pose]
        request.max_step = 0.005
        request.jump_threshold = 0.0
        request.avoid_collisions = True
        request.start_state = self.make_robot_state_from_joint_state()

        self.get_logger().info(f"{label}: dx={dx:.3f}, dy={dy:.3f}, dz={dz:.3f}")

        future = self.cartesian_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        response = future.result()

        if response is None:
            self.get_logger().error(f"{label}: No response from Cartesian path service")
            return False

        if len(response.solution.joint_trajectory.points) == 0:
            self.get_logger().error(f"{label}: No Cartesian path found")
            return False

        self.get_logger().info(f"{label}: Cartesian path computed ({len(response.solution.joint_trajectory.points)} points)")

        if not self.execute_trajectory(response.solution, label):
            return False

        self.current_ee_pose = deepcopy(target_pose)
        if len(response.solution.joint_trajectory.points) > 0:
            final_point = response.solution.joint_trajectory.points[-1]
            if len(final_point.positions) == len(self.ARM_JOINT_NAMES):
                self.update_cached_joint_state(final_point.positions)

        return True

    def make_pose_stamped(self, x, y, z):
        pose = PoseStamped()
        pose.header.frame_id = self.world_frame
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z

        qx, qy, qz, qw = self.top_down_quaternion(0.0)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose

    def top_down_quaternion(self, yaw_deg):
        yaw = math.radians(yaw_deg)
        roll = math.pi
        pitch = 0.0

        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        qw = cr * cp * cy + sr * sp * sy
        qx = sr * cp * cy - cr * sp * sy
        qy = cr * sp * cy + sr * cp * sy
        qz = cr * cp * sy - sr * sp * cy
        return qx, qy, qz, qw

    def joint_state_callback(self, msg):
        self.latest_joint_state = msg

    def wait_for_joint_state(self):
        for _ in range(100):
            if self.latest_joint_state is not None:
                self.current_ee_pose = deepcopy(self.pick_pose)
                return
            rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError("Joint state message not received")

    def get_current_joint_positions(self):
        if self.latest_joint_state is None:
            return list(self.home_joint_positions)

        mapping = dict(zip(self.latest_joint_state.name, self.latest_joint_state.position))
        return [mapping.get(name, 0.0) for name in self.ARM_JOINT_NAMES]

    def make_robot_state_from_joint_state(self):
        state = RobotState()
        if self.latest_joint_state is not None:
            state.joint_state.name = list(self.latest_joint_state.name)
            state.joint_state.position = list(self.latest_joint_state.position)
        else:
            state.joint_state.name = list(self.ARM_JOINT_NAMES)
            state.joint_state.position = list(self.home_joint_positions)
        state.joint_state.velocity = []
        state.joint_state.effort = []
        return state

    def update_cached_joint_state(self, joint_positions):
        joint_state = JointState()
        joint_state.name = list(self.ARM_JOINT_NAMES)
        joint_state.position = list(joint_positions)
        self.latest_joint_state = joint_state

    def format_joint_positions(self, joint_positions):
        formatted = ", ".join(
            f"{name}={value:.3f}" for name, value in zip(self.ARM_JOINT_NAMES, joint_positions)
        )
        return f"[{formatted}]"


def main():
    rclpy.init()
    node = PickPlaceNode()
    try:
        success = node.run_sequence()
        if not success:
            node.get_logger().error("Sequence failed")
    finally:
        node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
