# Nav2 + derinlik kamerasından nokta bulutu (local costmap'te alçak engeller için:
# palet kenarı, yere düşmüş koli gibi lidarın göremediği şeyler).
#
#   ros2 launch mobile_robot_navigation navigation.launch.py

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('mobile_robot_navigation')
    nav2_bringup = get_package_share_directory('nav2_bringup')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg, 'config', 'nav2_params.yaml')),

        Node(package='depth_image_proc', executable='point_cloud_xyz_node',
             name='depth_to_pointcloud', output='screen',
             parameters=[{'use_sim_time': use_sim_time}],
             remappings=[('image_rect', '/camera/depth_image'),
                         ('camera_info', '/camera/camera_info'),
                         ('points', '/camera/points')]),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')),
            launch_arguments={'use_sim_time': use_sim_time,
                              'params_file': LaunchConfiguration('params_file'),
                              'autostart': 'true'}.items()),
    ])
