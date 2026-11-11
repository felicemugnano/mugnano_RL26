import os
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory('g1_description')

    # ATTENZIONE: il nome deve coincidere con il file installato nel pacchetto
    urdf_path = os.path.join(pkg_share, 'urdf', 'g1_control.urdf.xacro')
    default_world_path = os.path.join(pkg_share, 'worlds', 'g1_workbench.sdf')

    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='true')
    ci_arg = DeclareLaunchArgument('command_interface', default_value='position',
                                   description='position | velocity | effort')
    ci = LaunchConfiguration('command_interface')
    world_arg = DeclareLaunchArgument('world', default_value=default_world_path,
                                      description='World SDF da caricare in Ignition Gazebo')

    # Variabili d'ambiente Ignition Fortress
    ign_resource_path = SetEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH',
        value=os.path.join(pkg_share, 'worlds') + ':' + os.path.join(pkg_share, 'models')
              + ':' + os.path.dirname(pkg_share))

    robot_description = ParameterValue(
        Command(['xacro ', urdf_path, ' command_interface:=', ci, ' package_path:=', pkg_share]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    gazebo = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('ros_ign_gazebo'), 'launch', 'ign_gazebo.launch.py']),
        launch_arguments={
            'ign_args': ['-r -v 4 ', LaunchConfiguration('world')],
            'on_exit_shutdown': 'true',
        }.items())

    spawn_robot = Node(
        package='ros_ign_gazebo', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'g1',
                   '-x', '0.0', '-y', '0.0', '-z', '2.0', '-allow_renaming', 'true'])

    clock_bridge = Node(
        package='ros_ign_bridge', executable='parameter_bridge', output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
        parameters=[{'use_sim_time': use_sim_time}])

    def spawner(name, extra=None):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=[name, '--controller-manager', '/controller_manager',
                               '--controller-manager-timeout', '120'] + (extra or []))

    jsb = spawner('joint_state_broadcaster')
    # parte solo il controller della modalità scelta: position_controller / velocity_controller / effort_controller
    ctrl = Node(package='controller_manager', executable='spawner', output='screen',
                arguments=[[ci, '_controller'], '--controller-manager', '/controller_manager',
                           '--controller-manager-timeout', '120'])

    # Gli spawner partono solo dopo lo spawn del robot (e quindi del controller_manager)
    after_spawn = RegisterEventHandler(OnProcessExit(target_action=spawn_robot, on_exit=[jsb]))
    after_jsb = RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[ctrl]))

    return LaunchDescription([
        declare_use_sim_time, ci_arg, world_arg, ign_resource_path,
        robot_state_publisher, gazebo, clock_bridge, spawn_robot,
        after_spawn, after_jsb,
    ])
