import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription, TimerAction, DeclareLaunchArgument, OpaqueFunction, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    # Percorso della cartella 'share' genitore per risolvere model://g1_description
    pkg_g1_description = get_package_share_directory('g1_description')
    xacro_file = os.path.join(pkg_g1_description, 'urdf', 'g1_control.urdf.xacro')
    resource_path = os.path.dirname(pkg_g1_description)

    set_ign_resource = AppendEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH',
        value=resource_path
    )

    set_gz_resource = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=resource_path
    )

    robot_description = PathJoinSubstitution([
        FindPackageShare('g1_description'),
        'urdf',
        'g1_control.urdf.xacro'
    ])

    command_interface_arg = DeclareLaunchArgument(
        name='command_interface',
        default_value='position',
        description='Dice che interfaccia di comando utilizzare'
    )

    command_interface = LaunchConfiguration('command_interface')

    robot_description_content = Command([
        'xacro ', xacro_file,
        ' command_interface:=', command_interface
    ])


    robot_description_content = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' command_interface:=', command_interface
        ]),
        value_type=str
    )

    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_content
        }]
    )

    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'g1',
            '-allow_renaming', 'true',
            '-z', '2'  # Opzionale: solleva leggermente il robot per evitare collisioni iniziali con il terreno
        ]
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            ])
        ]),
        launch_arguments=[('gz_args', [' -r -v 4 empty.sdf'])]
    )

    # Ritarda lo spawn di 4 secondi per permettere a Gazebo di caricarsi completamente
    delayed_spawn = TimerAction(
        period=5.0,
        actions=[gz_spawn_entity]
    )


    spawn_position = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['position_controller', '--controller-manager', '/controller_manager'],
        condition=IfCondition(EqualsSubstitution(command_interface, 'position'))
    )

    spawn_velocity = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['velocity_controller', '--controller-manager', '/controller_manager'],
        condition=IfCondition(EqualsSubstitution(command_interface, 'velocity'))
    )

    spawn_effort = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['effort_controller', '--controller-manager', '/controller_manager'],
        condition=IfCondition(EqualsSubstitution(command_interface, 'effort'))
    )



    spawn_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
    )

    # ==== CRUCIALE: Bridge ROS <-> Gazebo pulito e sicuro ====
    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )

    return LaunchDescription([
        set_ign_resource,
        set_gz_resource,
        gz_sim,
        command_interface_arg,
        node_robot_state_publisher,
        delayed_spawn, 
        spawn_position,
        spawn_velocity,
        spawn_effort,
        spawn_joint_state_broadcaster
        
    ])
