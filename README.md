    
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



