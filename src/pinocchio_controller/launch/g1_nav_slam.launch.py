import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource



def generate_launch_description():
    g1_dir = FindPackageShare('pinocchio_controller')
    slam_params_file = LaunchConfiguration('slam_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz_config_file = os.path.join(get_package_share_directory('pinocchio_controller'), 'rviz_conf', 'nav_and_slam_view.rviz')
    nav2_bringup_launch_file_dir = PathJoinSubstitution(
        [FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py']
    )

    slam_params_file_arg = DeclareLaunchArgument(
        'slam_params_file',
        default_value=PathJoinSubstitution(
            [FindPackageShare("pinocchio_controller"), 'config', 'slam.yaml']
        ),
        description='Full path to the ROS2 parameters file to use for the slam_toolbox node',
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='Use simulation/Gazebo clock'
    )

    nav_with_slam_params_file = LaunchConfiguration('nav_with_slam_params_file')
    declare_params_file_cmd = DeclareLaunchArgument(
        'nav_with_slam_params_file',
        default_value=PathJoinSubstitution([g1_dir, 'config', 'nav_slam.yaml']),
        description='Full path to the ROS2 parameters file to use for all launched nodes',
    )

    pinocchio_controller_node = Node(
        package='pinocchio_controller',
        executable='pinocchio_controller_node',
        parameters=[{'use_sim_time': use_sim_time}], )
    

    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam',
        parameters=[slam_params_file, {'use_sim_time': use_sim_time}],
    )
    
    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([nav2_bringup_launch_file_dir]),
        launch_arguments={
            'params_file': nav_with_slam_params_file,
            'use_sim_time': use_sim_time,
        }.items(),
    )
    
    # Nodo RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    return LaunchDescription([use_sim_time_arg, 
    slam_params_file_arg,
    declare_params_file_cmd,
    pinocchio_controller_node,
    slam_node, 
    nav2_bringup_launch,
    rviz_node,
    ])
