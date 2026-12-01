# Filodaki bir robotta haritalama için sadece slam_toolbox (mapping modu).
# Robotun lokalizasyonu (EKF'ler, marker) ayrıca çalışmaya devam ediyor; SLAM pozu
# füzyona girmiyor. Filo yöneticisi bunu robotu tur attırırken başlatıyor.
#
#   ros2 launch mobile_robot_localization mapping.launch.py namespace:=robot1
#
# Yalçın OLGAÇ

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch_ros.actions import LifecycleNode, Node, PushRosNamespace, SetRemap


def _setup(context):
    ns = context.launch_configurations['namespace'].strip('/')
    cfg = os.path.join(get_package_share_directory('mobile_robot_localization'), 'config')
    common = {'use_sim_time': context.launch_configurations['use_sim_time'].lower() == 'true'}
    nodes = [
        LifecycleNode(package='slam_toolbox', executable='sync_slam_toolbox_node',
                      name='slam_toolbox', namespace='', output='screen',
                      parameters=[os.path.join(cfg, 'slam_toolbox_common.yaml'), common,
                                  {'mode': 'mapping', 'use_lifecycle_manager': True}],
                      remappings=[('pose', 'slam_pose')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_slam', output='screen',
             parameters=[common, {'autostart': True, 'node_names': ['slam_toolbox'],
                                  'bond_timeout': 0.0}]),
    ]
    if not ns:
        return nodes
    return [GroupAction([PushRosNamespace(ns), SetRemap('/tf', 'tf'),
                         SetRemap('/tf_static', 'tf_static'), SetRemap('/map', 'map'),
                         SetRemap('/map_metadata', 'map_metadata'), *nodes])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
