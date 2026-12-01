# Dünya + tek robot (ad alanı boş). Filo için world.launch.py + spawn_robot.launch.py.
#
#   ros2 launch mobile_robot_gazebo sim.launch.py world:=factory
#
# Yalçın OLGAÇ

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('mobile_robot_gazebo'), 'launch')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='factory_small'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rtf', default_value='1.0'),
        DeclareLaunchArgument('name', default_value=''),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'world.launch.py')),
            launch_arguments={'world': LC('world'), 'headless': LC('headless'),
                              'rtf': LC('rtf')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'spawn_robot.launch.py')),
            launch_arguments={'name': LC('name'), 'world': LC('world'), 'x': LC('x'),
                              'y': LC('y'), 'yaw': LC('yaw')}.items()),
    ])
