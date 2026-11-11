import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    pkg_name = 'fetch_description'

    # Path to URDF file inside urdf/ folder
    urdf_file = os.path.join(
        get_package_share_directory(pkg_name),
        'urdf',
        'fetch.urdf'  # Make sure this matches your exact filename in the urdf/ folder
    )

    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()

    # 2. Path to RViz Config (optional, adjust if you have a custom config file)
    rviz_config_file = os.path.join(
        get_package_share_directory('fetch_description'),
        'rviz',
        'display.rviz'
    )


    static_tf_node = Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    arguments=[
        '0', '0', '0',
        '0', '0', '0',
        'map',
        'base_link'
    ],
    output='screen'
    )

    # 3. Node definitions
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[{'robot_description': robot_desc}]
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        arguments=['-d', rviz_config_file],
    )

    return LaunchDescription([
        joint_state_publisher_gui_node,
        robot_state_publisher_node,
        static_tf_node,
        rviz_node,])
