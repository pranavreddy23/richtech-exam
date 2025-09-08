from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """
    Launches the node to add collision objects to the planning scene.
    """
    add_collision_objects_node = Node(
        package="panda_moveit_config",
        executable="add_collision_objects.py",
        name="add_collision_objects_node",
        output="screen",
    )

    return LaunchDescription([add_collision_objects_node])