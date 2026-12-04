import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = get_package_share_directory('arm_simulation')
    xacro_file = os.path.join(pkg, 'urdf', 'arm.urdf.xacro')
    world_file = os.path.join(pkg, 'worlds', 'arm_world.sdf')
    rviz_file = os.path.join(pkg, 'rviz', 'arm.rviz')

    use_rviz = LaunchConfiguration('rviz')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str)

    # 1) Gazebo (gz sim), running immediately (-r)
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'),
                                  'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': f'-r {world_file}'}.items())

    # 2) robot_state_publisher (publishes /robot_description and TF)
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}])

    # 3) spawn the robot in Gazebo from /robot_description
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description', '-name', 'arm',
                   '-x', '0', '-y', '0', '-z', '0'])

    # 4) controllers: joint_state_broadcaster first, then arm_controller
    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster',
                   '--controller-manager', '/controller_manager'],
        output='screen')

    arm_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller',
                   '--controller-manager', '/controller_manager'],
        output='screen')

    # Slider GUI for controlling the arm
    slider_gui = Node(
        package='arm_simulation',
        executable='slider_gui.py',
        output='screen'
    )
    
    start_slider_after_arm = RegisterEventHandler(
        OnProcessExit(
            target_action=arm_spawner,
            on_exit=[slider_gui]
        )
    )

    start_jsb_after_spawn = RegisterEventHandler(
        OnProcessExit(target_action=spawn, on_exit=[jsb_spawner]))
    start_arm_after_jsb = RegisterEventHandler(
        OnProcessExit(target_action=jsb_spawner, on_exit=[arm_spawner]))

    # 5) bridge only the clock (joint states come from joint_state_broadcaster)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen')

    # 6) RViz2 (follows /joint_states published by joint_state_broadcaster)
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Start RViz2'),
        gz_sim,
        bridge,
        rsp,
        spawn,
        start_jsb_after_spawn,
        start_arm_after_jsb,
        start_slider_after_arm,
        rviz,
    ])
