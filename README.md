
Autonomous 6-DOF pick-and-place with collision avoidance using ROS 2 Jazzy and MoveIt2

![ABB Pick and Place Demo](docs/abb_pick_place.gif)


• Key Engineering Highlights:
    Motion Planning: C++ MoveGroupInterface pipeline executing joint-space and Cartesian trajectories with OMPL.
	Collision Geometry: Custom URDF/Xacro integration combining an ABB IRB 1200 manipulator with a parallel gripper, plus dynamic scene collision objects (table and target cylinder).
	• Hardware Abstraction: 
	Standardized ros2_control (JointTrajectoryController and GripperActionController) integrated with Gazebo Harmonic (gz_ros2_control) for clean sim-to-real transfer.
	
• Tech Stack & Dependencies: 
    Ubuntu 24.04, ROS 2 Jazzy, MoveIt 2, Gazebo Harmonic, C++17 / Python 3
    
• Repository Structure: 
    The packages inside src/ (e.g., abb_description, your MoveIt config package, and your C++ execution node package).
    
• Build & Launch Instructions: 
    Include copy-pasteable terminal commands (colcon build, source install/setup.bash, and your ros2 launch commands) so anyone can reproduce your simulation.
    
• Roadmap / Future Work: 
    Add a short checklist at the bottom mentioning your next milestone—porting the pipeline to a physical Hiwonder LanderPi mobile manipulator (Raspberry Pi 5) with RGB-D object detection—which directly connects your simulation work to physical hardware deployment.
