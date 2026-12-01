# Simülasyonu tek komutla açar: Gazebo + lokalizasyon + RViz (+ Nav2 opsiyonel)
#
#   ros2 launch mobile_robot_bringup sim.launch.py
#   ros2 launch mobile_robot_bringup sim.launch.py world:=corridor
#   ros2 launch mobile_robot_bringup sim.launch.py nav:=true slam:=localization map:=/yol/harita
#
# Odometri testi (rota sürücüsü + ground truth karşılaştırma):
#   ros2 launch mobile_robot_bringup sim.launch.py evaluate:=true headless:=true rviz:=false

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    gz = get_package_share_directory('mobile_robot_gazebo')
    loc = get_package_share_directory('mobile_robot_localization')
    nav = get_package_share_directory('mobile_robot_navigation')
    desc = get_package_share_directory('mobile_robot_description')
    lc = LaunchConfiguration

    marker_map = PythonExpression([
        "'", os.path.join(loc, 'config', 'marker_map_'), "' + '", lc('world'), "' + '.yaml'"])

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz, 'launch', 'sim.launch.py')),
        launch_arguments={'world': lc('world'), 'headless': lc('headless'), 'rtf': lc('rtf'),
                          'x': lc('x'), 'y': lc('y'), 'yaw': lc('yaw')}.items())

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(loc, 'launch', 'localization.launch.py')),
        launch_arguments={'use_sim_time': 'true', 'slam': lc('slam'), 'map': lc('map'),
                          'markers': lc('markers'), 'marker_map': marker_map,
                          'lidar_odom': lc('lidar_odom'),
                          'vio': lc('vio')}.items())

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'navigation.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
        condition=IfCondition(lc('nav')))

    rviz = Node(package='rviz2', executable='rviz2', output='log',
                arguments=['-d', os.path.join(desc, 'rviz', 'mobile_robot.rviz')],
                parameters=[{'use_sim_time': True}], condition=IfCondition(lc('rviz')))

    evaluator = Node(package='mobile_robot_localization', executable='odometry_evaluator.py',
                     output='screen', parameters=[{'use_sim_time': True,
                                                   'csv': lc('eval_csv'),
                                                   'summary': lc('eval_summary')}],
                     condition=IfCondition(lc('evaluate')))
    driver = Node(package='mobile_robot_localization', executable='sim_route_driver.py',
                  output='screen', parameters=[{'use_sim_time': True, 'laps': lc('laps')}],
                  condition=IfCondition(lc('evaluate')))

    return LaunchDescription([
        # Kamera görüntüsü (~0.9 MB) FastDDS'in varsayılan UDP yolunda parçalanıp
        # birden fazla aboneye giderken tıkanıyordu: Gazebo 15 Hz üretirken ROS'a 2 Hz
        # ulaşıyordu. LARGE_DATA aynı makinede paylaşımlı bellek + TCP kullanıyor.
        SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS',
                               os.environ.get('FASTDDS_BUILTIN_TRANSPORTS', 'LARGE_DATA')),
        DeclareLaunchArgument('world', default_value='factory_small'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rtf', default_value='1.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('nav', default_value='false'),
        DeclareLaunchArgument('slam', default_value='mapping'),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('markers', default_value='true'),
        DeclareLaunchArgument('lidar_odom', default_value='true'),
        DeclareLaunchArgument('vio', default_value='none',
                              description='none | openvins | rtabmap'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('evaluate', default_value='false'),
        DeclareLaunchArgument('laps', default_value='1'),
        DeclareLaunchArgument('eval_csv', default_value=''),
        DeclareLaunchArgument('eval_summary', default_value=''),
        sim,
        # spawn ve sensörler otursun
        TimerAction(period=4.0, actions=[localization]),
        TimerAction(period=8.0, actions=[navigation, evaluator, driver]),
        rviz,
    ])
