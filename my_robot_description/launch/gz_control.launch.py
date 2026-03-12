import os
import shutil
import tempfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro
from os.path import join

def generate_launch_description():

    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_ros_gz_rbot = get_package_share_directory('my_robot_description')

    robot_description_file = os.path.join(pkg_ros_gz_rbot, 'urdf', 'my_robot.xacro')
    ros_gz_bridge_config = os.path.join(pkg_ros_gz_rbot, 'config', 'ros_gz_bridge_gazebo.yaml')
    controller_config = os.path.join(pkg_ros_gz_rbot, 'config', 'my_robot_controllers.yaml')

    # Workaround for ros2_control bug: controller_manager filters any CLI argument
    # containing "robot_description" when forwarding to controller nodes. Since this
    # package path contains that substring, the YAML path gets dropped, leaving a
    # dangling --params-file flag. Copy to a temp path to avoid the filter.
    controller_config_tmp = os.path.join(tempfile.gettempdir(), 'my_robot_ctrl_params.yaml')
    shutil.copy2(controller_config, controller_config_tmp)

    robot_description_config = xacro.process_file(
        robot_description_file,
        mappings={'controller_params_file': controller_config_tmp},
    )
    robot_description = {'robot_description': robot_description_config.toxml()}
   
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': True}],
    )
   
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": "-r -v 4 empty.sdf"}.items()
    )

    # Robotu spawn eden düğümü ayrı bir değişkene atadık ki bittiğinde haberdar olabilelim.
    spawn_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            "-topic", "/robot_description",
            "-name", "my_robot",
            "-allow_renaming", "false",
            "-x", "0.0", "-y", "0.0", "-z", "0.32", "-Y", "0.0"
        ],
        output='screen'
    )

    spawn_robot = TimerAction(
        period=5.0,  
        actions=[spawn_node]
    )

    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': ros_gz_bridge_config}],
        output='screen'
    )

    # --- ROS 2 CONTROL SPAWNERS ---

    # 1. Joint State Broadcaster
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager",
                    "--param-file", controller_config_tmp],
    )

    # 2. Diff Drive Controller
    robot_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller", "--controller-manager", "/controller_manager",
                    "--param-file", controller_config_tmp],
    )

    # Event Handlers - Sequence the startup
    # Wait a bit after robot spawn for controller_manager to initialize, then start joint_state_broadcaster
    delay_joint_state_broadcaster_after_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_node,
            on_exit=[
                TimerAction(
                    period=2.0,
                    actions=[joint_state_broadcaster_spawner],
                )
            ],
        )
    )

    # After joint_state_broadcaster starts, launch the diff_drive_controller
    delay_robot_controller_after_joint_state_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[robot_controller_spawner],
        )
    )

    return LaunchDescription([
        gazebo,
        spawn_robot,
        ros_gz_bridge,
        robot_state_publisher,
        delay_joint_state_broadcaster_after_spawn,
        delay_robot_controller_after_joint_state_broadcaster,
    ])