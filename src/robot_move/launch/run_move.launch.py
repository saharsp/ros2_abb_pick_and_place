from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    # 1. Fetch the URDF, SRDF, and kinematics from your setup package
    moveit_config = MoveItConfigsBuilder("moveit_robot_setup", package_name="moveit_robot_setup").to_moveit_configs()

    # 2. Run your C++ node and inject the required parameters
    move_node = Node(
        package="robot_move",
        executable="robot_move_execute", # Ensure this matches your CMakeLists.txt executable name
        output="screen",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            {"use_sim_time": True}
        ]
    )

    return LaunchDescription([move_node])