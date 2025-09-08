#!/usr/bin/env python3

import sys
import math
from typing import Tuple

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive


def create_pose(
    position: Tuple[float, float, float], rpy: Tuple[float, float, float] = (0.0, 0.0, 0.0)
) -> Pose:
    """Helper function to create a geometry_msgs.msg.Pose message."""
    pose = Pose()
    pose.position.x = float(position[0])
    pose.position.y = float(position[1])
    pose.position.z = float(position[2])

    # Convert RPY (radians) to quaternion
    cr = math.cos(rpy[0] * 0.5)
    sr = math.sin(rpy[0] * 0.5)
    cp = math.cos(rpy[1] * 0.5)
    sp = math.sin(rpy[1] * 0.5)
    cy = math.cos(rpy[2] * 0.5)
    sy = math.sin(rpy[2] * 0.5)

    pose.orientation.w = cr * cp * cy + sr * sp * sy
    pose.orientation.x = sr * cp * cy - cr * sp * sy
    pose.orientation.y = cr * sp * cy + sr * cp * sy
    pose.orientation.z = cr * cp * sy - sr * sp * cy

    return pose


class CollisionObjectAdder(Node):
    def __init__(self):
        super().__init__("add_collision_objects_node")
        self.get_logger().info("Initializing collision object adder.")

        # Service client to add objects to the planning scene
        self._apply_scene_client = self.create_client(
            ApplyPlanningScene, "/apply_planning_scene"
        )
        if not self._apply_scene_client.wait_for_service(timeout_sec=5.0):
            self.get_error_logger().error(
                "Could not connect to /apply_planning_scene service. Is move_group running?"
            )
            raise SystemExit(1)

    def add_box(
        self,
        name: str,
        frame_id: str,
        position: Tuple[float, float, float],
        size: Tuple[float, float, float],
    ) -> bool:
        """Adds a box as a collision object to the planning scene."""
        box_primitive = SolidPrimitive()
        box_primitive.type = SolidPrimitive.BOX
        box_primitive.dimensions = [float(d) for d in size]

        box_pose = create_pose(position)

        collision_object = CollisionObject()
        collision_object.id = name
        collision_object.header.frame_id = frame_id
        collision_object.primitives.append(box_primitive)
        collision_object.primitive_poses.append(box_pose)
        collision_object.operation = CollisionObject.ADD

        planning_scene = PlanningScene()
        planning_scene.is_diff = True
        planning_scene.world.collision_objects.append(collision_object)

        req = ApplyPlanningScene.Request()
        req.scene = planning_scene
        future = self._apply_scene_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        if future.result() and future.result().success:
            self.get_logger().info(f"Successfully added box '{name}' to the planning scene.")
            return True
        else:
            self.get_logger().error(f"Failed to add box '{name}'.")
            return False


def main(args=None):
    rclpy.init(args=args)
    node = CollisionObjectAdder()

    # Define the objects to add
    planning_frame = "panda_link0"  # Typically the base frame of the robot
    table_name = "table"
    table_position = (1.4, 0.0, 0.51) # Position slightly below origin
    table_size = (1.2, 1.2, 0.04)

    obstacle_name = "blocking_cube"
    obstacle_position = (0.5, 0.0, 0.475)
    obstacle_size = (0.25, 0.25, 0.25)

    obstacle_2_name = "blocking_cube_2"
    obstacle_2_position = (0.5, 0.5, 0.475)
    obstacle_2_size = (0.25, 0.25, 0.25)

    obstacle_3_name = "blocking_cube_3"
    obstacle_3_position = (0.5, 0.25, 0.75)
    obstacle_3_size = (0.25, 0.25, 0.25)


    try:
        # Add the objects
        node.add_box(table_name, planning_frame, table_position, table_size)
        node.add_box(obstacle_name, planning_frame, obstacle_position, obstacle_size)
        node.add_box(obstacle_2_name, planning_frame, obstacle_2_position, obstacle_2_size)
        node.add_box(obstacle_3_name, planning_frame, obstacle_3_position, obstacle_3_size)
        # Keep the node alive for a moment to ensure the message is processed
        rclpy.spin_once(node, timeout_sec=1.0)

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

