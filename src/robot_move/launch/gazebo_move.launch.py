import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, TimerAction, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    jetrover_desc_share = get_package_share_directory('jetrover_description')
    jetrover_sim_path = os.path.dirname(jetrover_desc_share)

    existing_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    gz_resource_path = f"{jetrover_sim_path}:{existing_path}" if existing_path else jetrover_sim_path
    set_gz_resource_path = SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', gz_resource_path)

    moveit_config = MoveItConfigsBuilder("landerpi_arm", package_name="landerpi_moveit_config").to_moveit_configs()
    world_file = os.path.join(get_package_share_directory('robot_move'), 'worlds', 'empty.sdf')
    rviz_config_file = os.path.join(get_package_share_directory('landerpi_moveit_config'), 'config', 'moveit.rviz')
    pathGazebo = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(pathGazebo),
        launch_arguments={'gz_args': f'-r {world_file}'}.items()
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cylinder/attach@std_msgs/msg/Empty]gz.msgs.Empty',
            '/cylinder/detach@std_msgs/msg/Empty]gz.msgs.Empty',
        ],
        output='screen'
    )

    ros_gz_sim_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'landerpi_arm', '-z', '0.01'],
        output='screen'
    )

    # Ensure cylinder starts detached on the table after robot spawns
    initial_detach = ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--once', '/cylinder/detach', 'std_msgs/msg/Empty', '{}'],
        output='screen'
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[moveit_config.robot_description, {"use_sim_time": True}]
    )

    joint_state_br = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen'
    )

    arm_control = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller'],
        output='screen'
    )

    grip_control = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gripper_controller'],
        output='screen'
    )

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
        TimerAction(period=10.0, actions=[ros_gz_sim_node]),
        TimerAction(period=12.0, actions=[initial_detach]),
        joint_state_br,
        arm_control,
        grip_control,
        move_group_node,
        rviz_node
    ])
