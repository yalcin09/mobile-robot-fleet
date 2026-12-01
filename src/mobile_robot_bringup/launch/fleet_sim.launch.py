# Fabrika filo simülasyonu: dünya + filo yöneticisi + yük görselleştirme + operatör arayüzü.
# Robotlar filo yöneticisi tarafından park yerlerine ekleniyor (initial_robots).
#
#   ros2 launch mobile_robot_bringup fleet_sim.launch.py
#   ros2 launch mobile_robot_bringup fleet_sim.launch.py robots:=3 gui:=false headless:=true
#   ros2 launch mobile_robot_bringup fleet_sim.launch.py robots:=10 auto_loads:=false
#
# Yalçın OLGAÇ

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch.substitutions import PythonExpression
from launch_ros.actions import Node


def discovery_server():
    """
    İsteğe bağlı Fast DDS keşif sunucusu (discovery_server:=true). Varsayılan kapalı:
    robot düğümleri konteynerde toplandıktan sonra 10 robot ~80 süreç, normal keşif
    yetiyor; sunucuyla aynı anda açılan süreçlerin bir kısmı (ör. bir robotun global
    EKF'si) sunucuya hiç kayıt olamayıp sessizce ağ dışında kalıyordu.
    Port alan kimliğine göre: aynı makinede iki filo çakışmasın.

    Dışarıdan bağlanmak için (ros2 topic echo vs.):
      export ROS_DISCOVERY_SERVER=127.0.0.1:<port> ROS_SUPER_CLIENT=TRUE
    """
    port = 11811 + int(os.environ.get('ROS_DOMAIN_ID', '0') or 0)
    on = IfCondition(LC('discovery_server'))
    return port, [
        # Sunucu ikili dosyası doğrudan: 'fastdds discovery' python sarmalayıcısı bunu alt
        # süreç olarak açıyor ve launch kapanınca sunucu sahipsiz kalıyordu. env -u: sunucu
        # kendisi istemci olarak başlamasın.
        ExecuteProcess(cmd=['env', '-u', 'ROS_DISCOVERY_SERVER', 'fast-discovery-server',
                            '-i', '0', '-l', '127.0.0.1', '-p', str(port)],
                       output='log', sigterm_timeout='5', condition=on),
        SetEnvironmentVariable('ROS_DISCOVERY_SERVER', f'127.0.0.1:{port}', condition=on),
    ]


def generate_launch_description():
    gz = get_package_share_directory('mobile_robot_gazebo')
    _, discovery = discovery_server()
    world = 'factory'
    common = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='2'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('vio', default_value='none'),
        # üretim hatları / mal kabul kendiliğinden yük üretsin (otonom fabrika)
        DeclareLaunchArgument('auto_loads', default_value='true'),
        # sahada yürüyen işçiler ve şeride düşen palet (config/factory_people.yaml)
        DeclareLaunchArgument('people', default_value='true'),
        # Sim hızı sabit: 10 robotta sensör çizimi gerçek zamana yetişmiyor; sınırsız
        # bırakınca fizik koşup çizimi bekliyor, robotlar "tık tık" gidiyor ve kontrol
        # döngüsü hızlı anlara yetişemeyip dönüşleri kaçırıyordu. Sabit hızda akıcı.
        # Varsayılan robot sayısından: 3 robotta 0.8, 10 robotta 0.25 (bu makinede ölçülen
        # sürdürülebilir hız). Elle vermek için rtf:=0.5 gibi.
        DeclareLaunchArgument('rtf', default_value=PythonExpression(
            ['str(round(min(1.0, 2.4 / max(1, ', LC('robots'), ')), 2))'])),
        DeclareLaunchArgument('discovery_server', default_value='false'),
        # Filoda varsayılan taşıma (paylaşımlı bellek + UDP): robotlarda sadece 640x480 gri
        # IR görüntü var, paylaşımlı belleğe sığıyor. LARGE_DATA keşif sunucusuyla çalışmıyor.
        SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS', 'DEFAULT'),
        *discovery,

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gz, 'launch', 'world.launch.py')),
            launch_arguments={'world': world, 'headless': LC('headless'),
                              'rtf': LC('rtf')}.items()),
        # Gazebo servisleri: robot/yük ekleme, taşıma, kaldırma
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_service_bridge',
             output='log',
             arguments=[f'/world/{world}/create@ros_gz_interfaces/srv/SpawnEntity',
                        f'/world/{world}/remove@ros_gz_interfaces/srv/DeleteEntity',
                        f'/world/{world}/set_pose@ros_gz_interfaces/srv/SetEntityPose']),
        # Yönetici kapanırken robot yığınlarını da kapatıyor, ona zaman tanı
        Node(package='mobile_robot_fleet', executable='fleet_manager', name='fleet_manager',
             output='screen', sigterm_timeout='20', sigkill_timeout='5',
             parameters=[common, {'initial_robots': LC('robots'), 'max_robots': 12,
                                  'world': world, 'sim': True,
                                  'vio': LC('vio')}]),
        Node(package='mobile_robot_fleet', executable='sim_cargo', name='sim_cargo',
             output='screen', parameters=[common, {'world': world}]),
        Node(package='mobile_robot_fleet', executable='sim_people', name='sim_people',
             output='screen', parameters=[common, {'world': world}],
             condition=IfCondition(LC('people'))),
        Node(package='mobile_robot_fleet', executable='load_generator', name='load_generator',
             output='screen', parameters=[common], condition=IfCondition(LC('auto_loads'))),
        Node(package='mobile_robot_fleet', executable='fleet_gui', name='fleet_gui',
             output='screen', parameters=[common], condition=IfCondition(LC('gui'))),
    ])
