# Sadece Gazebo dünyası (robotsuz). Robotlar spawn_robot.launch.py ile ekleniyor.
#
#   ros2 launch mobile_robot_gazebo world.launch.py world:=factory headless:=true
#
# Yalçın OLGAÇ

import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            SetEnvironmentVariable)
from launch_ros.actions import Node


def world_path(world):
    """'factory' gibi kısa adı ya da tam .sdf yolunu dosya yoluna çevirir."""
    if world.endswith('.sdf'):
        return world
    return os.path.join(get_package_share_directory('mobile_robot_gazebo'), 'worlds', world + '.sdf')


def rate_args(world_file, rtf):
    """
    Simülasyonu gerçek zamandan yavaş koşturmak için gz'ye fizik güncelleme hızı verir.
    Render yetişmediğinde sensör hızları sim-zamanına göre korunuyor. rtf=1.0 normal hız.
    """
    if rtf >= 1.0:
        return []
    with open(world_file) as f:
        m = re.search(r'<max_step_size>\s*([0-9.eE-]+)', f.read())
    step = float(m.group(1)) if m else 0.001
    return ['-z', f'{rtf / step:.1f}']


def _setup(context):
    lc = context.launch_configurations
    world_file = world_path(lc['world'])
    cmd = ['gz', 'sim', '-r'] + rate_args(world_file, float(lc['rtf']))
    if lc['headless'].lower() == 'true':
        # Pencere açmadan sadece sunucu. Ekran varsa sensör render'ı X/GLX üzerinden
        # GPU'da yapılıyor; --headless-rendering (EGL) bu makinede yazılım render'ına
        # düşüp kamerayı 15 Hz'den 2.7 Hz'e indiriyordu. Sadece ekran yoksa kullanıyorum.
        cmd.append('-s')
        if not os.environ.get('DISPLAY'):
            cmd.append('--headless-rendering')
    cmd.append(world_file)

    # Gazebo'yu kabuksuz başlatıyorum; ros_gz_sim'in launch'ı /bin/sh -c üzerinden
    # açıyordu ve launch kapanınca gz sunucusu sahipsiz kalıyordu.
    gazebo = ExecuteProcess(cmd=cmd, output='screen', sigterm_timeout='5', sigkill_timeout='5')
    # Gazebo saati ham konuya, oradan 100 Hz'e seyreltilip /clock'a (bkz. clock_relay.py)
    clock = Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
                 remappings=[('/clock', '/gz_clock')], output='log')
    relay = Node(package='mobile_robot_gazebo', executable='clock_relay.py', name='clock_relay',
                 output='log')
    return [gazebo, clock, relay]


def generate_launch_description():
    gz_pkg = get_package_share_directory('mobile_robot_gazebo')
    desc_share_parent = os.path.dirname(get_package_share_directory('mobile_robot_description'))
    res_path = os.pathsep.join([os.path.join(gz_pkg, 'models'), desc_share_parent,
                                os.environ.get('GZ_SIM_RESOURCE_PATH', '')])
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='factory',
                              description='factory | corridor | tam .sdf yolu'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rtf', default_value='1.0',
                              description='gerçek zaman oranı; kamera yavaşsa 0.3-0.5 dene'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', res_path),
        SetEnvironmentVariable('SDF_PATH', res_path),
        # gz-transport multicast keşfi Wi-Fi'de engellenince spawn servisi cevapsız
        # kalıyordu. Tek makinede loopback yeterli.
        SetEnvironmentVariable('GZ_IP', os.environ.get('GZ_IP', '127.0.0.1')),
        # Her simülasyon kendi bölümünde, arkada kalmış başka bir sunucuyla karışmasın.
        # Filoya sonradan robot ekleyen süreçler bu değişkeni miras alıyor.
        SetEnvironmentVariable('GZ_PARTITION',
                               os.environ.get('GZ_PARTITION', f'mobile_robot_{os.getpid()}')),
        OpaqueFunction(function=_setup),
    ])
