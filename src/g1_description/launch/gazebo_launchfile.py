import os
import xacro
import tempfile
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
    resource_path = os.path.join(pkg_g1_description, 'worlds') + ':' + os.path.join(pkg_g1_description, 'models') + ':' + os.path.dirname(pkg_g1_description) 

    world_src = os.path.join(get_package_share_directory('g1_description'), 'worlds', 'g1_workbench.sdf.xacro')
    world_xml = xacro.process_file(world_src).toxml()
    world_path = os.path.join(tempfile.gettempdir(), 'g1_workbench_generated.sdf')
    with open(world_path, 'w') as f:
        f.write(world_xml)


    use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Utilizza il tempo della simulazione'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')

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
        default_value='effort',
        description='Dice che interfaccia di comando utilizzare'
    )

    command_interface = LaunchConfiguration('command_interface')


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
            'robot_description': robot_description_content,'use_sim_time': use_sim_time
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
            '-z', '0.777',
            '-x', '-8',
            '-y', '-5',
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
        launch_arguments={'gz_args': f'-r {world_path}'}.items()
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

    odom_pelvis_tf_node = Node(
        package='pinocchio_controller',
        executable='odom_pelvis_tf_node',
        name='odom_pelvis_tf_node',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time}
        ]
    )   

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='bridge_node',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time}
        ],

        arguments=[
            '/left_hand_ft@geometry_msgs/msg/Wrench@ignition.msgs.Wrench',
            '/right_hand_ft@geometry_msgs/msg/Wrench@ignition.msgs.Wrench',
            '/left_foot_ft@geometry_msgs/msg/Wrench@ignition.msgs.Wrench',
            '/right_foot_ft@geometry_msgs/msg/Wrench@ignition.msgs.Wrench',
            '/robot_position@nav_msgs/msg/Odometry@ignition.msgs.Odometry',

            # camera
            '/face_camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/face_camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/face_camera/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
            '/face_camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',

            '/lidar@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
        ],

        remappings=[
            ('/left_hand_ft', '/force_torque/left_hand'),
            ('/right_hand_ft', '/force_torque/right_hand'),
            ('/left_foot_ft', '/force_torque/left_foot'),
            ('/right_foot_ft', '/force_torque/right_foot'),
            ('/robot_position', '/robot_position_in_world'),
            ('/lidar', '/g1/lidar'),

            ('/face_camera/image', '/camera/image'),
            ('/face_camera/depth_image', '/camera/depth_image'),
            ('/face_camera/points', '/camera/points'),
            ('/face_camera/camera_info', '/camera/camera_info'),
        ],)


    return LaunchDescription([
        set_ign_resource,
        set_gz_resource,
        gz_sim,
        command_interface_arg,
        use_sim_time_arg,
        node_robot_state_publisher,
        spawn_joint_state_broadcaster,
        odom_pelvis_tf_node,
        spawn_effort,
        delayed_spawn,
        bridge_node,
        spawn_position,
        spawn_velocity
        
        
    ])
