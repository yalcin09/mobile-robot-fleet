# Modeli simülasyonsuz incelemek için: RSP + joint_state_publisher_gui + RViz
#   ros2 launch mobile_robot_description display.launch.py

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('mobile_robot_description')
    urdf = xacro.process_file(
        os.path.join(pkg, 'urdf', 'mobile_robot.urdf.xacro'),
        mappings={'use_sim': 'false'}).toxml()

    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(pkg, 'rviz', 'mobile_robot.rviz')]),
    ])
