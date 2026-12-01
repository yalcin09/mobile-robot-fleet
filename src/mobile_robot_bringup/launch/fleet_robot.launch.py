# Filoya tek robot: Gazebo'ya ekle + lokalizasyon + robot ajanı, hepsi robotun ad alanında.
# Filo yöneticisi robot eklerken bunu ayrı süreç olarak başlatıyor.
#
#   ros2 launch mobile_robot_bringup fleet_robot.launch.py name:=robot1 x:=13.5 y:=-6.5 yaw:=-1.5708
#
# Yalçın OLGAÇ

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch.substitutions import PythonExpression
from launch_ros.actions import Node, PushRosNamespace, SetRemap


def generate_launch_description():
    gz = get_package_share_directory('mobile_robot_gazebo')
    loc = get_package_share_directory('mobile_robot_localization')
    initial_pose = PythonExpression(["'", LC('x'), ",", LC('y'), ",", LC('yaw'), "'"])
    # Robotun C++ düğümleri (robot_state_publisher, köprü, tekerlek/ICP odometrisi, marker)
    # tek bir bileşen konteynerinde. Her süreç bir DDS katılımcısı; 10 robotta 120'yi
    # geçince son açılan robotun düğümleri ağa katılamıyordu.
    container = PythonExpression(["'/", LC('name'), "/robot_container'"])
    # fabrika üreticisinin dünyadan çıkardığı sabit yapı ızgarası (harita eşleştirme için)
    static_map = PythonExpression(["'", os.path.join(get_package_share_directory('mobile_robot_fleet'),
                                                     'config', ''), "' + '", LC('world'), "_static.npz'"])
    return LaunchDescription([
        DeclareLaunchArgument('name', default_value='robot1'),
        DeclareLaunchArgument('world', default_value='factory'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('vio', default_value='none'),
        # filoda kamera sadece marker için: 5 Hz yeterli; 10 robotta render yükü belirleyici
        DeclareLaunchArgument('ir_rate', default_value='5'),

        GroupAction([
            PushRosNamespace(LC('name')),
            SetRemap('/tf', 'tf'), SetRemap('/tf_static', 'tf_static'),
            Node(package='rclcpp_components', executable='component_container_mt',
                 name='robot_container', output='screen',
                 parameters=[{'use_sim_time': True}]),
        ]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gz, 'launch', 'spawn_robot.launch.py')),
            launch_arguments={'name': LC('name'), 'world': LC('world'), 'x': LC('x'),
                              'y': LC('y'), 'yaw': LC('yaw'), 'ir_rate': LC('ir_rate'),
                              # filoda VIO yok: sadece marker için sol IR kamera. Lidar
                              # tek robottakiyle aynı; seyreltince ICP eşleşmesi kaçıyor,
                              # robot hareket ettiği halde EKF yerinde sanıyordu.
                              'sensor_set': 'fleet', 'container': container}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(loc, 'launch', 'localization.launch.py')),
            launch_arguments={'namespace': LC('name'), 'slam': 'off', 'markers': 'true',
                              'lidar_odom': 'true', 'vio': LC('vio'),
                              'initial_pose': initial_pose, 'container': container,
                              'static_map': static_map}.items()),
        GroupAction([
            PushRosNamespace(LC('name')),
            SetRemap('/tf', 'tf'), SetRemap('/tf_static', 'tf_static'),
            Node(package='mobile_robot_fleet', executable='robot_agent', name='robot_agent',
                 output='screen', parameters=[{'use_sim_time': True, 'robot_name': LC('name')}]),
        ]),
    ])
