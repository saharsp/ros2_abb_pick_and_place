    
# ROS 2 ABB IRB 1200 Pick-and-Place

Autonomous 6-DOF manipulation and collision-aware pick-and-place built with **ROS 2 Jazzy**, **MoveIt 2**, and **Gazebo Harmonic**.

![Demo](docs/abb_pick_place.gif)

## Engineering Highlights
* **C++ Motion Pipeline:** Uses `MoveGroupInterface` with OMPL and linear Cartesian paths for vertical approach, grasping, and retreat moves.
* **Collision Geometry:** Combines an ABB IRB 1200 arm with a parallel gripper in Xacro, adding dynamic table and attached-object collision checks.
* **Hardware Abstraction:** Integrates `ros2_control` trajectory and gripper controllers with `gz_ros2_control` for clean sim-to-real transfer.

## Tech Stack
* **OS & Middleware:** Ubuntu 24.04 LTS, ROS 2 Jazzy
* **Planning & Sim:** MoveIt 2, Gazebo Harmonic, RViz2
* **Languages:** C++17, Python 3

## Build & Run
```bash
cd ~/abb_ws
colcon build
source install/setup.bash

# Terminal 1: Launch Gazebo, MoveIt 2, and RViz
ros2 launch moveit_robot_setup gazebo_move.launch.py

# Terminal 2: Execute the C++ pick-and-place node
ros2 launch robot_move run_move.launch.py

```
## Hiwonder LanderPi (5-DOF Mobile Manipulator Arm) Integration

![LanderPi 5-DOF Pick and Place Demo](docs/landerpipickplace.gif)

### Key Engineering Highlights
* **Hardware-Agnostic C++ Motion Node (`robot_move_source.cpp`):** Refactored the MoveIt 2 `MoveGroupInterface` pick-and-place executor to load robot-specific joint targets, link names, and gripper parameters dynamically from ROS 2 YAML configuration files (`config/landerpi_params.yaml`).
* **5-DOF Kinematics & Collision Avoidance:** Configured `KDLKinematicsPlugin` with `position_only_ik: True` and joint-space approach/grasp trajectories (`landerpi_moveit_config`) to handle the LanderPi arm's 5-DOF kinematic constraints without wrist roll singularities.
* **Gazebo Harmonic & `ros2_control` Integration:** Built a standalone URDF/Xacro assembly (`landerpi_arm_only.urdf.xacro`) driven by `gz_ros2_control`, bridged simulation clocks and `DetachableJoint` attach/detach topics via `ros_gz_bridge`, and synchronized RViz2 `PlanningSceneInterface` collision objects with Gazebo physics.

### How to Run (LanderPi Simulation)
1. **Launch Gazebo Harmonic, `ros2_control`, MoveIt 2 (`move_group`), and RViz2:**
   ```bash
   source ~/abb_ws/install/setup.bash
   ros2 launch robot_move gazebo_move.launch.py
   ```
2. **Execute the C++ Pick-and-Place Trajectory (in a second terminal):**
   ```bash
   source ~/abb_ws/install/setup.bash
   ros2 launch robot_move run_move.launch.py
   ```


