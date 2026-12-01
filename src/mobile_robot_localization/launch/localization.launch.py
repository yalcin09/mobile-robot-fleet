# Lokalizasyon katmanı. Simde de gerçek robotta da aynı dosya çalışıyor,
# sadece use_sim_time değişiyor.
#
#   joint_states -> wheel_odometry -> odom_preprocessor -+-> ekf_local  (odom -> base_footprint)
#   imu ------------------------------^                  |
#   scan -> icp_odometry (/odom_lidar) ------------------+-> ekf_global (map -> odom)
#   camera + imu -> OpenVINS -> vio_adapter (/odom_vio) -+  (ikisine de hız olarak)
#   camera -> marker_localizer (/marker_pose) ---------------^
#   scan -> slam_toolbox (/slam_pose, sadece localization) --^
#
# Örnekler:
#   ros2 launch mobile_robot_localization localization.launch.py slam:=mapping
#   ros2 launch mobile_robot_localization localization.launch.py slam:=localization map:=/yol/fabrika
#   ros2 launch mobile_robot_localization localization.launch.py use_sim_time:=false marker_map:=/yol/harita.yaml
#
# Yalçın OLGAÇ

import os
import shutil
import tempfile
from dataclasses import dataclass

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch_ros.actions import (LifecycleNode, LoadComposableNodes, Node, PushRosNamespace,
                                SetRemap)
from launch_ros.descriptions import ComposableNode

PKG = 'mobile_robot_localization'

# robot_localization config sırası:
# x y z | roll pitch yaw | vx vy vz | vroll vpitch vyaw | ax ay az
CFG_VX_VY = [False] * 6 + [True, True, False] + [False] * 6
CFG_VX = [False] * 6 + [True, False, False] + [False] * 6
CFG_VX_VYAW = [False] * 6 + [True, False, False] + [False, False, True] + [False] * 3
CFG_VYAW = [False] * 9 + [False, False, True] + [False] * 3
CFG_XY_YAW = [True, True, False, False, False, True] + [False] * 9


@dataclass
class Options:
    """Launch argümanlarının çözülmüş hali."""

    namespace: str       # filoda robot adı (robot1), tek robotta boş
    sim_time: bool
    slam: str            # mapping | localization | off
    map_file: str
    map_start_pose: list
    markers: bool
    marker_map: str
    lidar_odom: bool
    vio: str             # none | openvins | rtabmap
    initial_pose: list   # [x, y, yaw] map frame'de açılış pozu
    container: str       # boş değilse C++ düğümleri bu bileşen konteynerine yükleniyor
    static_map: str      # sabit yapı ızgarası (.npz); verilirse lidar harita eşleştirmesi açık

    @classmethod
    def from_context(cls, context, config_dir):
        lc = context.launch_configurations
        flag = lambda k: lc[k].lower() == 'true'  # noqa: E731
        return cls(
            namespace=lc['namespace'].strip('/'),
            sim_time=flag('use_sim_time'),
            slam=lc['slam'],
            map_file=lc['map'],
            map_start_pose=[float(v) for v in lc['map_start_pose'].split(',')],
            markers=flag('markers'),
            marker_map=lc['marker_map'] or os.path.join(config_dir, 'marker_map_factory.yaml'),
            lidar_odom=flag('lidar_odom'),
            vio=lc['vio'],
            initial_pose=[float(v) for v in lc['initial_pose'].split(',')],
            container=lc.get('container', ''),
            static_map=lc.get('static_map', ''),
        )


def cpp_node(opt, package, executable, plugin, name, parameters, remappings=()):
    """
    C++ düğümü: konteyner verilmişse bileşen olarak (filoda robot başına süreç sayısını
    düşürmek için, bkz. fleet_robot.launch.py), verilmemişse ayrı süreç olarak.
    """
    if opt.container:
        return ComposableNode(package=package, plugin=plugin, name=name,
                              parameters=parameters, remappings=list(remappings))
    return Node(package=package, executable=executable, name=name, output='screen',
                parameters=parameters, remappings=list(remappings))


def ekf_inputs(opt, with_absolute):
    """
    EKF sensör girişlerini parametre sözlüğü olarak kurar.

    robot_localization boş topic adını kabul etmiyor (abone olmaya çalışıp çöküyor),
    o yüzden kapalı sensör burada hiç tanımlanmıyor ve indeksler sırayla veriliyor.

    Tekerlekten sadece vx (ve diff-drive kısıtı vy=0) alıyorum, yaw hızını değil:
    dönüşte tekerlek sürtünerek kayıyor, yağlı zeminde de tespit gecikmesi
    boyunca yaw'ı bozuyordu. Yaw hızı jiroskop ve lidardan geliyor.

    Lidar twist'ine Mahalanobis kapısı koymuyorum: tekerlek kaydığında EKF önce
    tekerleğe kayıyor, kapı olursa doğru söyleyen lidarı aykırı diye atıyor.
    """
    p = {
        'odom0': 'wheel/odometry', 'odom0_config': CFG_VX_VY, 'odom0_queue_size': 20,
        'imu0': 'imu/corrected', 'imu0_config': CFG_VYAW, 'imu0_queue_size': 50,
        'imu0_remove_gravitational_acceleration': True,
    }
    odom_sources = []
    if opt.lidar_odom:
        # ön işleyiciden geçmiş hali: koridorda ileri hız varyansı büyütülmüş
        odom_sources.append(('odom_lidar/checked', CFG_VX_VYAW, None))
    if opt.vio != 'none':
        # VIO'dan sadece ileri hız: OpenVINS'in açısal hızı aynı jiroskobun bias'ı
        # düşülmüş hali, imu0 ile birlikte verince aynı sensör iki kez sayılıyor ve
        # EKF lidarı bastırıyordu (simde yerel yaw 9.5° kaydı).
        # Kapı sıkı: lidar varken onunla çelişen VIO hızı reddediliyor.
        odom_sources.append(('odom_vio', CFG_VX, 3.0))
    for i, (topic, cfg_vec, gate) in enumerate(odom_sources, start=1):
        p[f'odom{i}'] = topic
        p[f'odom{i}_config'] = cfg_vec
        p[f'odom{i}_queue_size'] = 10
        if gate is not None:
            p[f'odom{i}_twist_rejection_threshold'] = gate

    if with_absolute:
        pose_sources = []
        if opt.markers:
            pose_sources.append('marker_pose')
        if opt.static_map:
            # lidarın sabit haritaya eşleştirilmesi: marker'lar arasında da mutlak konum
            pose_sources.append('map_pose')
        # SLAM pozu sadece kayıtlı haritaya karşı lokalizasyonda. Haritalama
        # sırasında harita zaten odometriden inşa ediliyor, bağımsız bir mutlak
        # ölçüm sayılmaz; simde marker görünmeyen anlarda global EKF'yi kaydırdı.
        if opt.slam == 'localization':
            pose_sources.append('slam_pose')
        for i, topic in enumerate(pose_sources):
            p[f'pose{i}'] = topic
            p[f'pose{i}_config'] = CFG_XY_YAW
            p[f'pose{i}_queue_size'] = 5
            # yanlış okunan ID, yeri değişmiş marker gibi durumlara karşı kapı
            p[f'pose{i}_rejection_threshold'] = 5.0
    return p


def odometry_nodes(opt, cfg, common):
    """Tekerlek odometrisi, ön işleyici ve lidar/görsel odometri node'ları."""
    nodes = [
        cpp_node(opt, PKG, 'wheel_odometry', 'WheelEncoder', 'wheel_encoder_node',
                 [os.path.join(cfg, 'wheel_odometry.yaml'), common]),
        Node(package=PKG, executable='odom_preprocessor.py', name='odom_preprocessor',
             output='screen', parameters=[common, {'use_lidar_check': opt.lidar_odom,
                                                    'static_map': opt.static_map}]),
    ]
    if opt.lidar_odom:
        with open(os.path.join(cfg, 'icp_odometry.yaml')) as f:
            icp = yaml.safe_load(f)['icp_odometry']['ros__parameters']
        nodes.append(cpp_node(opt, 'rtabmap_odom', 'icp_odometry', 'rtabmap_odom::ICPOdometry',
                              'icp_odometry', [icp, common],
                              # ön işleyicinin gövde ışınlarından temizlediği tarama
                              [('scan', 'scan_clean'), ('odom', 'odom_lidar')]))
    nodes += vio_nodes(opt, cfg, common)
    return nodes


def openvins_config(cfg, namespace):
    """
    OpenVINS topic adlarını ROS parametresinden değil kalibrasyon dosyasından
    (rostopic) okuyor. Filoda her robot için dosyaların ad alanına göre
    yeniden yazılmış bir kopyasını geçici dizine çıkarıyorum.
    """
    src = os.path.join(cfg, 'openvins')
    if not namespace:
        return os.path.join(src, 'estimator_config.yaml')
    dst = tempfile.mkdtemp(prefix=f'openvins_{namespace}_')
    for name in os.listdir(src):
        shutil.copy(os.path.join(src, name), dst)
    for name in ('kalibr_imu_chain.yaml', 'kalibr_imucam_chain.yaml'):
        path = os.path.join(dst, name)
        with open(path) as f:
            text = f.read().replace('rostopic: /', f'rostopic: /{namespace}/')
        with open(path, 'w') as f:
            f.write(text)
    return os.path.join(dst, 'estimator_config.yaml')


def vio_nodes(opt, cfg, common):
    """
    Görsel-ataletsel odometri. Çıktı her durumda /odom_vio (base_footprint twist).

    openvins: kamera + IMU sıkı bağlı (MSCKF). IMU ölçümleri filtrenin içinde,
              bias'lar ve kamera-IMU zamanlaması birlikte kestiriliyor.
    rtabmap : RGB-D görsel odometri, IMU ile sadece EKF'de (gevşek bağlı) birleşiyor.
    """
    if opt.vio == 'openvins':
        ov_cfg = openvins_config(cfg, opt.namespace)
        return [
            Node(package='ov_msckf', executable='run_subscribe_msckf', namespace='ov_msckf',
                 name='ov_msckf', output='screen',
                 parameters=[common, {
                     'config_path': ov_cfg, 'verbosity': 'WARNING',
                     'use_stereo': False, 'max_cameras': 1,
                     'publish_global_to_imu_tf': False, 'publish_calibration_tf': False}]),
            Node(package=PKG, executable='stereo_sync.py', name='stereo_sync', output='screen',
                 parameters=[common]),
            Node(package=PKG, executable='vio_adapter.py', name='vio_adapter', output='screen',
                 parameters=[common]),
        ]
    if opt.vio == 'rtabmap':
        return [Node(
            package='rtabmap_odom', executable='rgbd_odometry', name='rgbd_odometry',
            output='screen',
            parameters=[common, {
                'frame_id': 'base_footprint', 'odom_frame_id': 'odom_vio',
                'publish_tf': False, 'approx_sync': True, 'approx_sync_max_interval': 0.05,
                'Reg/Force3DoF': 'true', 'Vis/MinInliers': '15', 'Odom/ResetCountdown': '1'}],
            remappings=[('rgb/image', 'camera/image'), ('depth/image', 'camera/depth_image'),
                        ('rgb/camera_info', 'camera/camera_info'), ('odom', 'odom_vio')])]
    return []


def initial_state(opt):
    """
    Global EKF'nin açılış pozu. Robot park yerinde duvara bakarak açılınca ilk
    marker'ı görene kadar map'te (0,0)'da sanıyordu; bilinen park pozu veriliyor.
    """
    x, y, yaw = opt.initial_pose
    params = {'initial_state': [x, y, 0.0, 0.0, 0.0, yaw] + [0.0] * 9}
    if any(opt.initial_pose):
        # poz biliniyorsa (filoda park yeri) başlangıç belirsizliği küçük: 1 m verince
        # marker görmeyen robot açılışta "lokalizasyon güvenilmez" eşiğine takılıyordu
        cov = [0.0] * 225
        for i, v in enumerate([0.01, 0.01, 1e-9, 1e-9, 1e-9, 0.003, 1e-3, 1e-3, 1e-9,
                               1e-9, 1e-9, 1e-3, 1e-9, 1e-9, 1e-9]):
            cov[i * 15 + i] = v
        params['initial_estimate_covariance'] = cov
    return params


def ekf_nodes(opt, cfg, common):
    """Yerel (odom) ve global (map) EKF."""
    return [
        Node(package='robot_localization', executable='ekf_node', name='ekf_local',
             output='screen',
             parameters=[os.path.join(cfg, 'ekf_local.yaml'), common,
                         ekf_inputs(opt, with_absolute=False)],
             remappings=[('odometry/filtered', 'odometry/local')]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_global',
             output='screen',
             parameters=[os.path.join(cfg, 'ekf_global.yaml'), common,
                         ekf_inputs(opt, with_absolute=True), initial_state(opt)],
             # yeniden lokalizasyon (pose_guard) sadece global EKF'yi sıfırlamalı;
             # iki EKF de varsayılan olarak aynı set_pose topic'ini dinliyor
             remappings=[('odometry/filtered', 'odometry/global'),
                         ('set_pose', 'ekf_global/set_pose')]),
    ]


def marker_nodes(opt, common):
    """Marker lokalizasyonu ve yeniden lokalizasyon koruması."""
    if not opt.markers:
        return []
    guard = Node(package=PKG, executable='pose_guard.py', name='pose_guard', output='screen',
                 parameters=[common])
    return [guard, cpp_node(
        opt, PKG, 'marker_localizer', 'mobile_robot_localization::MarkerLocalizerNode',
        'marker_localizer', [common, {
            'world_config_file': opt.marker_map,
            'image_topic': 'camera/ir_left/image',
            'camera_info_topic': 'camera/ir_left/camera_info',
            'camera_frame': 'camera_ir_left_optical_frame',
            'dictionary_id': 10,          # DICT_6X6_250
            'marker_size': 0.30,
            # lokalizasyon modunda slam_toolbox'a ilk pozu marker versin
            'publish_initialpose': opt.slam == 'localization',
        }])]


def slam_nodes(opt, cfg, common):
    """slam_toolbox ve lifecycle yöneticisi."""
    if opt.slam not in ('mapping', 'localization'):
        return []
    params = {'mode': opt.slam, 'use_lifecycle_manager': True}
    if opt.slam == 'localization':
        params['map_file_name'] = opt.map_file
        params['map_start_pose'] = opt.map_start_pose
        exe = 'localization_slam_toolbox_node'
    else:
        # sync: her scan sırayla işleniyor, async yetişemediği scan'leri atlıyor
        exe = 'sync_slam_toolbox_node'
    return [
        LifecycleNode(
            package='slam_toolbox', executable=exe, name='slam_toolbox', namespace='',
            output='screen',
            parameters=[os.path.join(cfg, 'slam_toolbox_common.yaml'), common, params],
            remappings=[('pose', 'slam_pose')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_slam', output='screen',
             parameters=[common, {'autostart': True, 'node_names': ['slam_toolbox'],
                                  'bond_timeout': 0.0}]),
    ]


def _setup(context):
    cfg = os.path.join(get_package_share_directory(PKG), 'config')
    opt = Options.from_context(context, cfg)
    common = {'use_sim_time': opt.sim_time}
    nodes = (odometry_nodes(opt, cfg, common) + ekf_nodes(opt, cfg, common)
             + marker_nodes(opt, common) + slam_nodes(opt, cfg, common))
    components = [n for n in nodes if isinstance(n, ComposableNode)]
    if components:
        nodes = [n for n in nodes if not isinstance(n, ComposableNode)]
        nodes.append(LoadComposableNodes(target_container=opt.container,
                                         composable_node_descriptions=components))
    if not opt.namespace:
        return nodes
    # Filoda her robotun kendi TF ağacı var: /robot1/tf, frame adları öneksiz
    return [GroupAction([PushRosNamespace(opt.namespace),
                         SetRemap('/tf', 'tf'), SetRemap('/tf_static', 'tf_static'),
                         *nodes])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='',
                              description='filoda robot adı (robot1); tek robotta boş'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('initial_pose', default_value='0.0,0.0,0.0',
                              description='map frame açılış pozu: x,y,yaw'),
        DeclareLaunchArgument('slam', default_value='mapping',
                              description='mapping | localization | off'),
        DeclareLaunchArgument('map', default_value='',
                              description='localization modu için serialize harita (uzantısız)'),
        DeclareLaunchArgument('map_start_pose', default_value='0.0,0.0,0.0'),
        DeclareLaunchArgument('markers', default_value='true'),
        DeclareLaunchArgument('marker_map', default_value=''),
        DeclareLaunchArgument('lidar_odom', default_value='true'),
        DeclareLaunchArgument('vio', default_value='none',
                              description='none | openvins | rtabmap'),
        DeclareLaunchArgument('static_map', default_value='',
                              description='sabit yapı ızgarası (.npz): lidar harita eşleştirmesi'),
        DeclareLaunchArgument('container', default_value='',
                              description='C++ düğümlerinin yükleneceği bileşen konteyneri'),
        OpaqueFunction(function=_setup),
    ])
