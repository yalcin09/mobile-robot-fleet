# Çalışan Gazebo dünyasına bir robot ekler: model, robot_state_publisher, ROS köprüsü.
# Filoda her robot kendi ad alanında (robot1/...), tek robotta ad alanı boş.
#
#   ros2 launch mobile_robot_gazebo spawn_robot.launch.py name:=robot2 x:=2.0 y:=-6.0
#
# Yalçın OLGAÇ

import os
import tempfile

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch_ros.actions import LoadComposableNodes, Node, PushRosNamespace, SetRemap
from launch_ros.descriptions import ComposableNode


def bridge_config(name):
    """Şablondan bu robota özel bridge dosyası üretir."""
    template = os.path.join(get_package_share_directory('mobile_robot_gazebo'),
                            'config', 'robot_bridge.yaml.in')
    with open(template) as f:
        text = f.read().replace('{gz}', f'{name}/' if name else '')
    out = tempfile.NamedTemporaryFile('w', prefix=f'bridge_{name or "robot"}_', suffix='.yaml',
                                      delete=False)
    out.write(text)
    out.close()
    return out.name


def gazebo_description(robot_desc, desc_share):
    """
    Gazebo, ROS üzerinden spawn edilen modelde package:// mesh yollarını çözemiyor;
    robot fizikte var ama gövdesi çizilmiyordu. Gazebo'ya giden kopyada yolları
    file:// mutlak yola çeviriyorum (RViz için robot_description package:// kalıyor).
    """
    text = robot_desc.replace('package://mobile_robot_description/', f'file://{desc_share}/')
    out = tempfile.NamedTemporaryFile('w', prefix='robot_gz_', suffix='.urdf', delete=False)
    out.write(text)
    out.close()
    return out.name


def _setup(context):
    lc = context.launch_configurations
    name = lc['name'].strip('/')
    world = os.path.splitext(os.path.basename(lc['world']))[0]
    desc = get_package_share_directory('mobile_robot_description')
    robot_desc = xacro.process_file(
        os.path.join(desc, 'urdf', 'mobile_robot.urdf.xacro'),
        mappings={'use_sim': 'true', 'robot_ns': name, 'ir_rate': lc['ir_rate'],
                  'sensor_set': lc['sensor_set'], 'lidar_samples': lc['lidar_samples'],
                  'lidar_rate': lc['lidar_rate'], 'lidar_range': lc['lidar_range']}).toxml()

    rsp_params = [{'robot_description': robot_desc, 'use_sim_time': True}]
    bridge_params = [{'config_file': bridge_config(name), 'use_sim_time': True}]
    nodes = [
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', world, '-file', gazebo_description(robot_desc, desc),
                        '-name', name or 'mobile_robot',
                        '-x', lc['x'], '-y', lc['y'], '-z', '0.02', '-Y', lc['yaw']]),
    ]
    if lc['container']:
        # filoda: robotun bileşen konteynerine (bkz. fleet_robot.launch.py)
        nodes.append(LoadComposableNodes(target_container=lc['container'],
                                         composable_node_descriptions=[
            ComposableNode(package='robot_state_publisher',
                           plugin='robot_state_publisher::RobotStatePublisher',
                           name='robot_state_publisher', parameters=rsp_params),
            ComposableNode(package='ros_gz_bridge', plugin='ros_gz_bridge::RosGzBridge',
                           name='gz_bridge', parameters=bridge_params),
        ]))
    else:
        nodes += [
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 output='log', parameters=rsp_params),
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
                 output='log', parameters=bridge_params),
        ]
    if not name:
        return nodes
    return [GroupAction([PushRosNamespace(name), SetRemap('/tf', 'tf'),
                         SetRemap('/tf_static', 'tf_static'), *nodes])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('name', default_value='', description='robot adı / ad alanı'),
        DeclareLaunchArgument('world', default_value='factory'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('ir_rate', default_value='20'),
        DeclareLaunchArgument('sensor_set', default_value='full'),
        DeclareLaunchArgument('lidar_samples', default_value='720'),
        DeclareLaunchArgument('lidar_rate', default_value='10'),
        DeclareLaunchArgument('lidar_range', default_value='20.0'),
        DeclareLaunchArgument('container', default_value='',
                              description='robot_state_publisher ve köprü için bileşen konteyneri'),
        OpaqueFunction(function=_setup),
    ])
