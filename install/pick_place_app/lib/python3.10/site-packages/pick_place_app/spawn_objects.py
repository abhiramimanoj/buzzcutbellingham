#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from moveit_msgs.srv import ApplyPlanningScene
from moveit_msgs.msg import PlanningScene, PlanningSceneWorld, CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose, Point, Quaternion
import time


class ObjectSpawner(Node):
    def __init__(self):
        super().__init__("object_spawner")
        
        self.scene_client = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        
        # Wait for service
        self.get_logger().info("Waiting for /apply_planning_scene service...")
        while not self.scene_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().info("Service not available, waiting...")
        
        self.get_logger().info("Connected to planning scene")
        time.sleep(1)
        
    def spawn_object(self, name, x, y, z, size=0.05):
        """Spawn a cube object in the planning scene"""
        collision_object = CollisionObject()
        collision_object.header.frame_id = "world"
        collision_object.id = name
        
        # Create a box shape
        shape = SolidPrimitive()
        shape.type = SolidPrimitive.BOX
        shape.dimensions = [size, size, size]
        collision_object.primitives.append(shape)
        
        # Set pose
        pose = Pose()
        pose.position = Point(x=x, y=y, z=z)
        pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        collision_object.primitive_poses.append(pose)
        
        collision_object.operation = CollisionObject.ADD
        
        # Create planning scene with the object
        planning_scene = PlanningScene()
        planning_scene.world.collision_objects.append(collision_object)
        planning_scene.is_diff = True
        
        request = ApplyPlanningScene.Request()
        request.scene = planning_scene
        
        # Send request
        future = self.scene_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        
        if future.result() is not None:
            self.get_logger().info(f"✓ Spawned object '{name}' at ({x}, {y}, {z})")
        else:
            self.get_logger().error(f"Failed to spawn object '{name}'")


def main():
    rclpy.init()
    spawner = ObjectSpawner()
    
    # Spawn a cube at the pick location
    spawner.spawn_object("pick_cube", x=0.25, y=0.0, z=0.45, size=0.05)
    
    spawner.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
