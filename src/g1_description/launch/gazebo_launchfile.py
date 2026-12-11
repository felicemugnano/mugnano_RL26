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
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit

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
            '-x', '8',
            '-y', '7.5',
            '-Y', '3.14'
        ]
    )


    """gz_spawn_entity = Node(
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
    )"""

    detach_at_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=gz_spawn_entity,
            on_exit=[ExecuteProcess(
                cmd=['ign', 'topic', '-t', '/g1/grasp/detach',
                     '-m', 'ignition.msgs.Empty', '-p', ' '],
                output='screen')]
        )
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
        actions=[gz_spawn_entity,detach_at_spawn]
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

            # camera on the robot's face
            '/face_camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            #'/face_camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
            #'/face_camera/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
            '/face_camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',

            '/lidar@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',

            # camera in the world
            '/world/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/world/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',

            #Joint detachable 
            '/g1/grasp/attach@std_msgs/msg/Empty]ignition.msgs.Empty',
            '/g1/grasp/detach@std_msgs/msg/Empty]ignition.msgs.Empty',
            '/g1/grasp/state@std_msgs/msg/String[ignition.msgs.StringMsg',
        ],

        remappings=[
            ('/left_hand_ft', '/force_torque/left_hand'),
            ('/right_hand_ft', '/force_torque/right_hand'),
            ('/left_foot_ft', '/force_torque/left_foot'),
            ('/right_foot_ft', '/force_torque/right_foot'),
            ('/robot_position', '/robot_position_in_world'),
            ('/lidar', '/g1/lidar'),

            ('/face_camera/image', '/camera/image'),
            #('/face_camera/depth_image', '/camera/depth_image'),
            #('/face_camera/points', '/camera/points'),
            ('/face_camera/camera_info', '/camera/camera_info'),
        ],)

    aruco_node = Node(
        package='aruco_ros',
        executable='single',
        name='aruco_single',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'image_is_rectified': False,       
            'marker_size': 0.155,               
            'marker_id': 25,                   
            'reference_frame':'map',          # Vuoto = pubblica rispetto al frame della camera
            'camera_frame': 'camera_optical',     # Nome del frame ottico della tua camera
            'marker_frame': 'aruco_marker',    # Nome del frame TF pubblicato per il marker
        }],
        remappings=[
            ('/camera_info', '/world/camera/camera_info'), 
            ('/image', '/world/camera/image')          
        ]
    )

    cam_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', name='tf_world_camera',
        arguments=['--x', '-7.5', '--y', '5.0', '--z', '3.0',
               '--roll', '0', '--pitch', '1.5707963', '--yaw', '0',
               '--frame-id', 'odom', '--child-frame-id', 'camera_link'],
        parameters=[{'use_sim_time': True}])

    pi = 3.141592653589793
    cam_optical_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', name='tf_world_camera_optical',
        arguments=['--x', '0', '--y', '0', '--z', '0',
                '--roll', str(-pi / 2), '--pitch', '0', '--yaw', str(-pi / 2),
                '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical'],
        parameters=[{'use_sim_time': True}])

    head_optical_tf = Node(
    package='tf2_ros', executable='static_transform_publisher', name='tf_head_optical',
    arguments=['--x', '0', '--y', '0', '--z', '0',
               '--roll', str(-pi / 2), '--pitch', '0', '--yaw', str(-pi / 2),
               '--frame-id', 'd435_link', '--child-frame-id', 'head_optical'],
    parameters=[{'use_sim_time': True}])

    aruco_node_2 = Node(
        package='aruco_ros',
        executable='single',
        name='aruco_single_d435',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'image_is_rectified': False,       
            'marker_size': 0.155,               
            'marker_id': 25,                   
            'reference_frame': 'odom',          # Vuoto = pubblica rispetto al frame della camera
            'camera_frame': 'head_optical',     # Nome del frame ottico della tua camera
            'marker_frame': 'aruco_marker_in_odom',    # Nome del frame TF pubblicato per il marker
        }],
        remappings=[
            ('/camera_info', '/camera/camera_info'), 
            ('/image', '/camera/image')          
        ]
    )

    use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Utilizza il tempo della simulazione'
    )
    box_x_arg = DeclareLaunchArgument(
    name='box_x', 
    default_value='-8.1',
    description='x del pacco nel mondo [m]')

    box_y_arg = DeclareLaunchArgument(
    name='box_y',
    default_value='5.0',
    description='y del pacco nel mondo [m]')


    box_sdf = os.path.join(pkg_g1_description, 'models', 'scatola.sdf')
    spawn_box = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-file', box_sdf,
            '-name', 'modello_scatola',
            '-x', LaunchConfiguration('box_x'),
            '-y', LaunchConfiguration('box_y'),
            '-z', '0.701',
        ]
    )

    delayed_box = TimerAction(period=3.0, actions=[spawn_box])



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
        box_x_arg,
        box_y_arg,
        delayed_box,
        delayed_spawn,
        bridge_node,
        aruco_node,
        spawn_position,
        spawn_velocity,
        cam_tf,
        cam_optical_tf,
        head_optical_tf,
        aruco_node_2,
        
        
    ])
