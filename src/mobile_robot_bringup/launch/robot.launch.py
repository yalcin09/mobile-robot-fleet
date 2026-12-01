# Gerçek robot. Motor sürücüsü /joint_states, IMU sürücüsü /imu, lidar /scan,
# kamera /camera/image + /camera/camera_info yayınlamalı (topic isimleri farklıysa
# sürücü tarafında remap et). Sürücüleri buraya ekleyeceğim.
#
#   ros2 launch mobile_robot_bringup robot.launch.py slam:=mapping
#   ros2 launch mobile_robot_bringup robot.launch.py slam:=localization map:=/yol/fabrika \
#       marker_map:=/yol/marker_map_fabrika.yaml nav:=true

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc = get_package_share_directory('mobile_robot_description')
    loc = get_package_share_directory('mobile_robot_localization')
    nav = get_package_share_directory('mobile_robot_navigation')
    lc = LaunchConfiguration

    robot_desc = xacro.process_file(os.path.join(desc, 'urdf', 'mobile_robot.urdf.xacro'),
                                    mappings={'use_sim': 'false'}).toxml()

    return LaunchDescription([
        # Kamera görüntüsü (~0.9 MB) FastDDS'in varsayılan UDP yolunda parçalanıp
        # birden fazla aboneye giderken tıkanıyordu: Gazebo 15 Hz üretirken ROS'a 2 Hz
        # ulaşıyordu. LARGE_DATA aynı makinede paylaşımlı bellek + TCP kullanıyor.
        SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS',
                               os.environ.get('FASTDDS_BUILTIN_TRANSPORTS', 'LARGE_DATA')),
        DeclareLaunchArgument('slam', default_value='localization'),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('marker_map', default_value=''),
        DeclareLaunchArgument('nav', default_value='false'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_desc}]),

        # TODO: motor sürücüsü, IMU, lidar, kamera sürücüleri

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(loc, 'launch', 'localization.launch.py')),
            launch_arguments={'use_sim_time': 'false', 'slam': lc('slam'), 'map': lc('map'),
                              'marker_map': lc('marker_map')}.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'navigation.launch.py')),
            launch_arguments={'use_sim_time': 'false'}.items(),
            condition=IfCondition(lc('nav'))),
    ])
