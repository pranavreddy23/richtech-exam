# Panda Robot Simulation with MoveIt 2 and RViz2

This project demonstrates collision-free path planning for a Panda robotic arm using ROS 2, MoveIt 2, and RViz2. The simulation includes dynamic obstacle insertion and visualization of the planned trajectory.

## Project Structure

The `panda_moveit_config` package contains all the necessary files to configure and launch the simulation:

-   `config/`: Contains configuration files for the robot, controllers, and kinematics. MoveIt uses these files to understand the robot's properties, such as joint limits (`joint_limits.yaml`) and the SRDF (`panda.srdf`) which defines the robot's semantic information (e.g., planning groups).
-   `launch/`: Holds the launch files to start the simulation.
    -   `demo.launch.py`: The main launch file that starts the MoveIt 2 planning environment, including RViz2, the robot state publisher, and the `move_group` node.
    -   `add_obstacles.launch.py`: A launch file to run the script that adds collision objects to the environment.
-   `scripts/`: Contains the Python script for adding obstacles.
    -   `add_collision_objects.py`: A ROS 2 node that adds a table and several cube-shaped obstacles into the MoveIt Planning Scene, which are then used for collision checking.

## How to Run the Simulation

Follow these steps in separate terminals to build the workspace and run the simulation.

### 1. Build the Workspace

First, build all the packages in your ROS 2 workspace from the root directory (`richtech-exam`). This will compile and install all the necessary components, including the custom launch and script files.

```bash
cd /home/pranavdoma/Projects/richtech-exam
colcon build
```

### 2. Launch the MoveIt Demo Environment (Terminal 1)

Source the workspace setup file and launch the main demo. This will open RViz2 with the Panda robot loaded.

```bash
source /home/pranavdoma/Projects/richtech-exam/install/setup.bash
ros2 launch panda_moveit_config demo.launch.py
```

### 3. Add Obstacles to the Scene (Terminal 2)

Source the setup file in a new terminal and launch the obstacle script. This will add the pre-defined collision objects (a table and several cubes) into the RViz2 environment.

```bash
source /home/pranavdoma/Projects/richtech-exam/install/setup.bash
ros2 launch panda_moveit_config add_obstacles.launch.py
```

You can now use the interactive markers in RViz2 to set start and goal poses for the `panda_arm` and see MoveIt plan a path around the obstacles.

## Technical Description

### Path Planner: BiTRRT

The path planner configured for this project is **BiTRRT**. This is an advanced, asymptotically-optimal planner from the Open Motion Planning Library (OMPL). Unlike basic planners that find *any* valid path, BiTRRT is designed to converge towards an optimal path as it is given more time, making it suitable for complex scenes where a high-quality, efficient trajectory is desired.

### Obstacle Avoidance Mechanism

Obstacle avoidance is managed by the **MoveIt Planning Scene**. Here's how it works:

1.  **Environment Representation**: MoveIt maintains a 3D model of the robot and its surrounding environment, known as the Planning Scene. This scene contains the robot's current state and a representation of all known collision objects.
2.  **Dynamic Obstacle Spawning**: The `add_collision_objects.py` script uses the `/apply_planning_scene` ROS 2 service to programmatically add geometric shapes (in this case, boxes for the table and obstacles) into the world part of the Planning Scene.
3.  **Collision Checking**: When a planning request is made, the chosen planner (BiTRRT) samples and validates potential robot states. At each step, MoveIt performs collision checks between the robot's geometry (collision model) and the objects in the Planning Scene.
4.  **Collision-Free Path**: Any potential path that results in a collision is discarded. The final trajectory returned by the planner is guaranteed to be collision-free with respect to the objects defined in the Planning Scene.