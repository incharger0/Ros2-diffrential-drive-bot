import os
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
    
    robot_description_config = xacro.process_file(robot_description_file)
    robot_description = {'robot_description': robot_description_config.toxml()}
   
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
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

    # --- ROS 2 CONTROL SPAWNERS (YENİ EKLENEN KISIM) ---

    # 1. Joint State Broadcaster (Robotun anlık eklem durumlarını okur)
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    # 2. Asıl Robot Kontrolcüsü (Örn: diff_drive_controller veya joint_trajectory_controller)
    # "my_robot_controller" kısmını kendi controller isminle değiştirmelisin.
    robot_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller", "--controller-manager", "/controller_manager"],
    )

    # Olay Yöneticileri (Event Handlers) - İşlemleri sıraya sokar
    # Robot spawn işlemi bittiğinde joint_state_broadcaster'ı başlat
    delay_joint_state_broadcaster_after_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_node,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    # joint_state_broadcaster başarıyla başladığında asıl robot kontrolcüsünü başlat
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