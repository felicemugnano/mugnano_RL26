import os
from launch import LaunchDescription
from launch.actions import (ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_prefix


def generate_launch_description():
    # Cartella "share" (il padre di g1_description) nel resource path di Gazebo
    share_parent = os.path.join(get_package_prefix('g1_description'), 'share')
    resource_path = os.pathsep.join(
        filter(None, [os.environ.get('IGN_GAZEBO_RESOURCE_PATH'), share_parent]))
    set_resource_path = SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', resource_path)

    xacro_file = PathJoinSubstitution(
        [FindPackageShare('g1_description'), 'urdf', 'g1_control.urdf.xacro'])

    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(Command(['xacro ', xacro_file]), value_type=str),
            'use_sim_time': True,
        }],
    )

    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description', '-name', 'g1', '-allow_renaming', 'true'],
    )

    load_joint_state_broadcaster = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager-timeout', '120'],
        output='screen')

    load_position_controller = Node(
        package='controller_manager', executable='spawner',
        arguments=['position_controller', '--controller-manager-timeout', '120'],
        output='screen')


    load_velocity_controller = Node(
        package='controller_manager', executable='spawner',
        arguments=['velocity_controller', '--controller-manager-timeout', '120'],
        output='screen')


    return LaunchDescription([
        set_resource_path,  # prima di Gazebo
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([PathJoinSubstitution(
                [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])]),
            launch_arguments=[('gz_args', ' -r -v 4 empty.sdf')]),
        node_robot_state_publisher,
        gz_spawn_entity,
        RegisterEventHandler(OnProcessExit(
            target_action=gz_spawn_entity, on_exit=[load_joint_state_broadcaster])),
        RegisterEventHandler(OnProcessExit(
            target_action=load_joint_state_broadcaster, on_exit=[load_position_controller])),
        RegisterEventHandler(OnProcessExit(
            target_action=load_position_controller, on_exit=[load_velocity_controller])),
    ])