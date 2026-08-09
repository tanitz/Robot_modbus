import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """
    Starts robot_state_publisher + rviz2.
    Joint states are expected from robot_gui.py publishing to /joint_states.
    Do NOT start joint_state_publisher_gui alongside robot_gui.py.
    """
    pkg_share = get_package_share_directory('robot_mitsu_szgh_2')
    urdf_file = os.path.join(pkg_share, 'urdf', 'robot_mitsu_szgh_2.urdf')
    rviz_config = os.path.join(pkg_share, 'urdf.rviz')

    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
        ),
    ])
