import math
from copy import deepcopy

import rclpy
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetCartesianPath
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
import builtin_interfaces.msg


class PickPlaceNodeV2(Node):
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

        # Use follow_joint_trajectory for direct joint control
        self.trajectory_client = ActionClient(
            self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory"
        )
        self.execute_client = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.cartesian_client = self.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.vacuum_pub = self.create_publisher(Bool, "/vacuum_gripper/activate", 10)
        self.joint_state_sub = self.create_subscription(
            JointState, "/joint_states", self.joint_state_callback, 10
        )

        # Realistic home position (where robot starts)
        self.home_joint_positions = [
            0.0,
            -0.7853981633974483,
            0.0,
            -2.356194490192345,
            0.0,
            1.5707963267948966,
            0.7853981633974483,
        ]

        # Pick and place poses (higher, safer)
        self.pick_pose = self.make_pose_stamped(0.25, 0.00, 0.50)
        self.place_pose = self.make_pose_stamped(0.25, 0.25, 0.50)
        self.cartesian_step = 0.10

        self.latest_joint_state = None
        self.current_ee_pose = None

        self.get_logger().info("Waiting for follow_joint_trajectory action server...")
        if not self.trajectory_client.wait_for_server(timeout_sec=30.0):
            raise RuntimeError("Follow joint trajectory action server not available")

        self.get_logger().info("Waiting for ExecuteTrajectory action server...")
        if not self.execute_client.wait_for_server(timeout_sec=20.0):
            raise RuntimeError("ExecuteTrajectory action server not available")

        self.get_logger().info("Waiting for Cartesian path service...")
        if not self.cartesian_client.wait_for_service(timeout_sec=20.0):
            raise RuntimeError("Compute Cartesian Path service not available")

        self.wait_for_joint_state()
        self.get_logger().info("Connected to MoveIt")

    def run_sequence(self):
        self.get_logger().info("===== Starting planned joint + Cartesian pick and place =====")
        
        current_joints = self.get_current_joint_positions()
        self.get_logger().info(f"Current robot state: {self.format_joint_positions(current_joints)}")

        # Check if already at home (within tolerance)
        home_diff = sum(abs(c - h) for c, h in zip(current_joints, self.home_joint_positions))
        if home_diff < 0.05:
            self.get_logger().info("[1/10] Already at home, skipping move")
            self.update_cached_joint_state(self.home_joint_positions)
        else:
            if not self.move_to_joint_state(self.home_joint_positions, "[1/10] Move to home joint configuration"):
                return False

        if not self.move_to_pose(self.pick_pose, "[2/10] Move to object pose"):
            return False

        if not self.move_cartesian(0.0, 0.0, -self.cartesian_step, "[3/10] Move straight down to pick"):
            return False

        self.get_logger().info("[4/10] Activating vacuum gripper...")
        self.vacuum_pub.publish(Bool(data=True))
        rclpy.spin_once(self, timeout_sec=0.5)

        if not self.move_cartesian(0.0, 0.0, self.cartesian_step, "[5/10] Move straight up after grasp"):
            return False

        rotated_joint_positions = list(self.get_current_joint_positions())
        rotated_joint_positions[0] += math.pi / 2.0
        if not self.move_to_joint_state(rotated_joint_positions, "[6/10] Rotate base joint +90 degrees"):
            return False

        if not self.move_to_pose(self.place_pose, "[7/10] Move to place pose"):
            return False

        if not self.move_cartesian(0.0, 0.0, -self.cartesian_step, "[8/10] Move straight down to place"):
            return False

        self.get_logger().info("[9/10] Deactivating vacuum gripper...")
        self.vacuum_pub.publish(Bool(data=False))
        rclpy.spin_once(self, timeout_sec=0.5)

        if not self.move_cartesian(0.0, 0.0, self.cartesian_step, "[10/10] Move straight up after release"):
            return False

        # Check if already at home (within tolerance)
        current_joints = self.get_current_joint_positions()
        home_diff = sum(abs(c - h) for c, h in zip(current_joints, self.home_joint_positions))
        if home_diff < 0.05:
            self.get_logger().info("[11/11] Already at home, skipping move")
        else:
            if not self.move_to_joint_state(self.home_joint_positions, "[11/11] Return to home joint configuration"):
                return False

        self.get_logger().info("===== Pick and place complete =====")
        return True

    def move_to_joint_state(self, joint_positions, label):
        """Move to a target joint configuration using follow_joint_trajectory"""
        trajectory = JointTrajectory()
        trajectory.joint_names = self.ARM_JOINT_NAMES
        
        # Get current state for smooth motion
        current_joints = self.get_current_joint_positions()
        
        # Create trajectory point
        point = JointTrajectoryPoint()
        point.positions = joint_positions
        point.velocities = [0.0] * len(joint_positions)
        point.time_from_start.sec = 5  # 5 second motion
        point.time_from_start.nanosec = 0
        
        trajectory.points = [point]
        
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        
        self.get_logger().info(f"{label}: {self.format_joint_positions(joint_positions)}")
        
        send_future = self.trajectory_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        goal_handle = send_future.result()
        
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f"Trajectory rejected for: {label}")
            return False
        
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=15.0)
        result = result_future.result()
        
        if result is None:
            self.get_logger().error(f"No result from trajectory for: {label}")
            return False
        
        self.get_logger().info(f"✓ {label} completed successfully")
        self.update_cached_joint_state(joint_positions)
        return True

    def move_to_pose(self, pose_stamped, label):
        """Move to a target pose using IK (via trajectory execution)"""
        # For now, we'll use Cartesian motion from current position to target
        self.get_logger().info(
            f"{label}: xyz=({pose_stamped.pose.position.x:.3f}, {pose_stamped.pose.position.y:.3f}, {pose_stamped.pose.position.z:.3f})"
        )
        
        # Use Cartesian path to reach the pose
        return self.move_cartesian_to_pose(pose_stamped, label)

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
            self.get_logger().error(f"No response from Cartesian path service for: {label}")
            return False
        
        if len(response.solution.joint_trajectory.points) == 0:
            self.get_logger().error(f"No Cartesian path found for: {label}")
            return False
        
        # Execute the trajectory
        if not self.execute_trajectory(response.solution, label):
            return False
        
        # Update current pose
        self.current_ee_pose = deepcopy(target_pose)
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
            self.get_logger().error(f"No response from Cartesian path service for: {label}")
            return False

        if len(response.solution.joint_trajectory.points) == 0:
            self.get_logger().error(f"No Cartesian path found for: {label}")
            return False

        if not self.execute_trajectory(response.solution, label):
            return False

        self.current_ee_pose = deepcopy(target_pose)
        return True

    def execute_trajectory(self, trajectory, label):
        """Execute a pre-computed trajectory using FollowJointTrajectory"""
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

        self.get_logger().info(f"✓ {label} completed")
        return True

    def make_pose_stamped(self, x, y, z):
        """Create a PoseStamped with top-down orientation"""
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
        """Create quaternion for top-down gripper orientation"""
        yaw = math.radians(yaw_deg)
        roll = math.pi
        pitch = 0.0

        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        qx = sr * cp * cy - cr * sp * sy
        qy = cr * sp * cy + sr * cp * sy
        qz = cr * cp * sy - sr * sp * cy
        qw = cr * cp * cy + sr * sp * sy
        return qx, qy, qz, qw

    def make_robot_state_from_joint_state(self):
        """Create RobotState from latest joint state"""
        from moveit_msgs.msg import RobotState
        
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

    def joint_state_callback(self, msg):
        """Callback for joint state subscription"""
        self.latest_joint_state = msg

    def wait_for_joint_state(self):
        """Wait for initial joint state message"""
        for _ in range(100):
            if self.latest_joint_state is not None:
                self.current_ee_pose = deepcopy(self.pick_pose)
                return
            rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError("Joint state message not received")

    def get_current_joint_positions(self):
        """Get current joint positions"""
        if self.latest_joint_state is None:
            return list(self.home_joint_positions)

        mapping = dict(zip(self.latest_joint_state.name, self.latest_joint_state.position))
        return [mapping.get(name, 0.0) for name in self.ARM_JOINT_NAMES]

    def update_cached_joint_state(self, joint_positions):
        """Update cached joint state"""
        joint_state = JointState()
        joint_state.name = list(self.ARM_JOINT_NAMES)
        joint_state.position = list(joint_positions)
        self.latest_joint_state = joint_state

    def format_joint_positions(self, joint_positions):
        """Format joint positions for logging"""
        formatted = ", ".join(
            f"{name}={value:.3f}" for name, value in zip(self.ARM_JOINT_NAMES, joint_positions)
        )
        return f"[{formatted}]"


def main():
    rclpy.init()
    node = PickPlaceNodeV2()
    try:
        success = node.run_sequence()
        if not success:
            node.get_logger().error("Sequence aborted due to planning or execution failure")
    finally:
        node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
