import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    # 1. Fetch the LanderPi URDF, SRDF, and kinematics
    moveit_config = MoveItConfigsBuilder(
        "landerpi_arm", package_name="landerpi_moveit_config"
    ).to_moveit_configs()

    # 2. Load the LanderPi pick-and-place YAML parameters
    config_file = os.path.join(
        get_package_share_directory("robot_move"),
        "config",
        "landerpi_params.yaml"
    )

    # 3. Run your C++ node with both MoveIt configs and robot parameters
    move_node = Node(
        package="robot_move",
        executable="robot_move_execute",
        name="control_node",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            config_file,
            {"use_sim_time": True}
        ]
    )

    return LaunchDescription([move_node])
