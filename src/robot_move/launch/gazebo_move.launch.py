# This launch file will at the same time start MoveIt Path Planner and Gazebo Simulation

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():

    # define the correct paths
    abb_desc_share = get_package_share_directory('abb_irb1200_support')
    gripper_share = get_package_share_directory('robot_gripper')

    abb_sim_path = os.path.dirname(abb_desc_share)
    gripper_sim_path = os.path.dirname(gripper_share)

    existing_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    gz_resource_path = f"{abb_sim_path}:{gripper_sim_path}"
    if existing_path:
        gz_resource_path += f":{existing_path}"

    set_gz_resource_path = SetEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        gz_resource_path
    )

    # MoveIt configuration package we created
    moveit_config = MoveItConfigsBuilder("moveit_robot_setup", package_name="moveit_robot_setup").to_moveit_configs()
    # World file we created
    world_file = os.path.join(get_package_share_directory('robot_move'), 'worlds', 'empty.sdf')
    # MoveIt Rviz config file
    rviz_config_file = os.path.join(get_package_share_directory('moveit_robot_setup'), 'config', 'moveit.rviz')
    # Gazebo
    pathGazebo=os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')


    gazebo = IncludeLaunchDescription(PythonLaunchDescriptionSource(pathGazebo),
        launch_arguments={'gz_args': f'-r {world_file}'}.items()
    )

    # Nodes we need to run
    # Here, we need to bridge the Gazebo and ROS 2 simulation clocks
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'
    )

    ros_gz_sim_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'robot_gripper'],
        output='screen'
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[moveit_config.robot_description, {"use_sim_time": True}]
    )

    # joint state broadcaster
    joint_state_br= ExecuteProcess(cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'joint_state_broadcaster'])
    # arm controller
    arm_control = ExecuteProcess(cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'arm_controller'])
    # gripper controller
    grip_control = ExecuteProcess(cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'gripper_controller'])

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        parameters=[moveit_config.to_dict(), {"use_sim_time": True}]
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config_file],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            {"use_sim_time": True}
        ]
    )

    return LaunchDescription([
        set_gz_resource_path,
        gazebo,
        clock_bridge,
        robot_state_publisher_node,
        ros_gz_sim_node,
        joint_state_br,
        arm_control,
        grip_control,
        move_group_node,
        rviz_node
    ])