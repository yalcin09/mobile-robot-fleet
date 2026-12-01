#!/usr/bin/env python3
"""
Robot ajanı: her robotta, robotun ad alanında çalışır.

Görevi:
  - Filo yöneticisinden gelen rotayı (fleet/route) izlemek. Yönetici trafik
    durumuna göre allowed_index'i ilerletiyor; ajan o düğümün ötesine geçmiyor.
  - Lidar emniyet alanıyla engelde yavaşlamak/durmak.
  - Rota sonundaki işi yapmak: yük alma (tepsiyi kaldır), bırakma (indir), şarj, park.
  - Durumunu (fleet/state) yayınlamak: konum, hız, yük, batarya, lokalizasyon sağlığı.

Konum global EKF'den (odometry/global, map frame). Lokalizasyon belirsizliği
çok büyürse robot durup hata durumuna geçiyor; belirsiz konumla yük taşımak
istemiyorum.

Yalçın OLGAÇ
"""

import math
import os

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Pose, PoseArray, PoseWithCovarianceStamped, Twist
from mobile_robot_interfaces.msg import FleetStatus, RobotState, RouteCommand
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64, Int32
from tf2_ros import Buffer, TransformException, TransformListener

from mobile_robot_fleet.bypass import DetourPlanner, StaticObstacleWatch, obstacle_cluster
from mobile_robot_fleet.docking import MarkerCorrection, stand_axis_from_legs
from mobile_robot_fleet.perception import StaticMap, classify, clusters, detect, in_footprint
from mobile_robot_fleet.follower import FollowerConfig, PathFollower
from mobile_robot_fleet.safety import SafetyField, scan_to_points


DOCK_ZONE = 2.5     # m, istasyona bu mesafeden sonra yanaşma modu
DETOUR_RESERVE = 0.5  # m, sapmanın bitişi ile trafik izninin sonu arasında kalacak pay
DETOUR_RETRY = 4.0    # s, sapma yolu kapalı kalırsa sapmayı bırakıp yeniden planla
DETOUR_REPLAN = 0.5   # s, sapma rotasını engel hafızasıyla yeniden çizme periyodu
REDOCK_AFTER = 2.5    # s, sehpaya girerken bu kadar takılırsa geri çekilip yeniden yanaş
DOCK_MAX_ANGLE = math.radians(3.0)  # yanaşmada eksenden en fazla sapma
LEG_K_ANG, LEG_K_LAT = 1.5, 1.2      # ayaklara göre hizalama kazançları
SEARCH_TURN = 0.25    # rad/s, konum ararken yerinde dönüş
SEARCH_TIME = 2 * 2 * math.pi / SEARCH_TURN   # s, en fazla iki tur
# Kendi gövde ışınlarını ayıklama kutusu (base çerçevesi). Önde kabuğun (0.78) sadece
# 1 cm önü: tampona değen gerçek engel silinmesin; arkada ve yanlarda 4-5 cm pay.
BODY_FRONT, BODY_REAR, BODY_SIDE = 0.79, 0.83, 0.52
MIN_MAP_MATCH = 0.45  # taramanın sabit haritaya oturan oranı bunun altındaysa algı yayınlanmaz
REDOCK_BACK = 1.2     # m, sehpa ekseninde geri çekilme
REDOCK_MAX = 3        # en fazla deneme


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Battery:
    """Basit batarya modeli: hareket ve bekleme tüketimi, şarjda dolum."""

    def __init__(self, level=100.0, drain_moving=0.04, drain_idle=0.005, charge_rate=0.8):
        self.level = level
        self.drain_moving = drain_moving    # %/s
        self.drain_idle = drain_idle
        self.charge_rate = charge_rate

    def update(self, dt, moving, charging):
        if charging:
            self.level = min(100.0, self.level + self.charge_rate * dt)
        else:
            self.level = max(0.0, self.level - (self.drain_moving if moving else self.drain_idle) * dt)


class RobotAgent(Node):

    def __init__(self):
        super().__init__('robot_agent')
        p = self.declare_parameter
        self.robot_name = p('robot_name', self.get_namespace().strip('/') or 'robot').value
        # m, üstünde dur. Sehpaya yanaşma ayaklara ve marker'a göre yapıldığı için yolda
        # 1 m'ye kadar belirsizlik güvenli; 1.0'da uzun şeritlerde gereksiz duruyordu.
        self.max_std = p('max_position_std', 1.5).value
        self.action_time = p('action_time', 4.0).value          # s, yük alma/bırakma
        self.tray_lift = p('tray_lift_height', 0.12).value        # m, yükü raydan kaldırma
        self.tray_target = 0.0
        self.battery = Battery(level=p('initial_battery', 100.0).value)
        self.follower = PathFollower(FollowerConfig(max_speed=p('max_speed', 1.0).value))
        self.safety = SafetyField()
        self.marker_fix = MarkerCorrection()
        self.static_watch = StaticObstacleWatch()
        # insan olabilecek küçük nesnede uzun bekle; sabit kalırsa o da nesnedir
        self.maybe_watch = StaticObstacleWatch(static_time=6.0)
        self.detour = None                # engel sapması için ikinci takipçi
        self.detour_plan = None           # engel hafızası + sürekli yeniden planlama
        self.detour_blocked = None
        self.detour_replan_t = 0.0
        self.redock = None                # yeniden yanaşma: geri çekilme takipçisi
        self.redock_count = 0
        self.dock_blocked = None
        self.search_start = None
        self.detour_speed = p('detour_speed', 0.6).value

        self.pose = None                  # (x, y, yaw)
        self.position_std = 0.0
        self.speed = (0.0, 0.0)
        self.scan_points = []
        self.lidar_pose = None
        self.slip = False
        self.markers = 0
        self.vio_status = ''

        self.route = None                 # aktif RouteCommand
        self.route_key = None
        self.route_id = ''                # son alınan rota, bitince de bildirilmeye devam ediyor
        self.state = RobotState.STATE_IDLE
        self.loaded = False
        self.load_id = ''
        self.action_until = None
        self.message = ''
        self.blocked_since = None
        self.manual = False
        self.manual_cmd = (0.0, 0.0)
        self.manual_stamp = 0.0
        self.manual_max = (p('manual_max_speed', 0.5).value, p('manual_max_turn', 0.8).value)

        # Algı: taramada sabit haritada olmayan nesneler (insan, engel) -> perception/*
        self.static = None
        static_file = p('static_map', os.path.join(get_package_share_directory('mobile_robot_fleet'),
                                                    'config', 'factory_static.npz')).value
        if os.path.exists(static_file):
            self.static = StaticMap.from_file(static_file)
        self.others = []                  # diğer robotların pozları
        self.map_match = 1.0              # taramanın sabit haritaya uyumu (0..1)
        self.pub_people = self.create_publisher(PoseArray, 'perception/people', 5)
        self.pub_maybe = self.create_publisher(PoseArray, 'perception/maybe', 5)
        self.pub_objects = self.create_publisher(PoseArray, 'perception/objects', 5)
        self.create_subscription(FleetStatus, '/fleet/status', self.on_fleet, 5)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_tray = self.create_publisher(Float64, 'tray_cmd', 10)
        self.pub_state = self.create_publisher(RobotState, 'fleet/state', 10)

        self.create_subscription(Odometry, 'odometry/global', self.on_pose, 20)
        self.create_subscription(PoseWithCovarianceStamped, 'marker_pose', self.on_marker, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, 'wheel_slip', lambda m: setattr(self, 'slip', m.data), 10)
        self.create_subscription(Int32, 'marker_detections',
                                 lambda m: setattr(self, 'markers', m.data), 10)
        self.create_subscription(DiagnosticArray, 'vio_health', self.on_vio, 5)
        self.create_subscription(RouteCommand, 'fleet/route', self.on_route, 10)
        self.create_subscription(Bool, 'fleet/manual_enable', self.on_manual_enable, 10)
        self.create_subscription(Twist, 'fleet/manual_cmd', self.on_manual_cmd, 10)

        self.dt = 0.05
        self.create_timer(self.dt, self.control_step)
        self.create_timer(0.2, self.publish_state)
        self.create_timer(0.2, self.publish_perception)
        self.get_logger().info(f'{self.robot_name} ajanı hazır')

    # Girdiler
    def on_pose(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        c = msg.pose.covariance
        self.position_std = math.sqrt(max(c[0], c[7], 0.0))
        self.speed = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self.marker_fix.add_pose(stamp_s(msg.header.stamp), self.pose)

    def on_marker(self, msg):
        p = msg.pose.pose
        c = msg.pose.covariance
        self.marker_fix.add_marker(stamp_s(msg.header.stamp),
                                   (p.position.x, p.position.y, yaw_of(p.orientation)),
                                   math.sqrt(max(c[0], c[7], 0.0)), math.sqrt(max(c[35], 0.0)))

    def on_scan(self, msg):
        if self.lidar_pose is None:
            try:
                tf = self.tf_buffer.lookup_transform('base_footprint', msg.header.frame_id,
                                                     rclpy.time.Time())
                t = tf.transform
                self.lidar_pose = (t.translation.x, t.translation.y, yaw_of(t.rotation))
            except TransformException:
                return
        pts = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, *self.lidar_pose)
        # Kendi gövdeme çarpan ışınlar (lidar kabuğun içinde): emniyet alanına girip
        # sehpadan geri çıkarken ve yanaşırken "engel -0.05 m" diye durduruyordu.
        body = ((pts[:, 0] > -BODY_REAR) & (pts[:, 0] < BODY_FRONT)
                & (np.abs(pts[:, 1]) < BODY_SIDE))
        self.scan_points = pts[~body]

    def on_vio(self, msg):
        if msg.status:
            self.vio_status = msg.status[0].message

    def on_manual_enable(self, msg):
        """Filo yöneticisi manuel modu açıp kapatıyor."""
        if msg.data == self.manual:
            return
        self.manual = msg.data
        self.stop()
        if self.manual:
            self.route = None
            self.follower.set_path([])
            self.state = RobotState.STATE_MANUAL
            self.message = 'manuel kontrol'
        else:
            self.state = RobotState.STATE_IDLE
            self.message = 'manuel kontrol bitti'
        self.get_logger().info(self.message)

    def on_manual_cmd(self, msg):
        self.manual_cmd = (msg.linear.x, msg.angular.z)
        self.manual_stamp = self.now_s()

    def manual_step(self):
        """
        Operatör komutu: hız sınırlı, emniyet alanı devrede. Komut 0.5 s'den eski ise
        dur (arayüz donar ya da bağlantı koparsa robot gitmeye devam etmesin).
        """
        if self.now_s() - self.manual_stamp > 0.5:
            self.stop()
            return
        v = max(-self.manual_max[0] * 0.5, min(self.manual_max[0], self.manual_cmd[0]))
        w = max(-self.manual_max[1], min(self.manual_max[1], self.manual_cmd[1]))
        if v > 0.0:
            scale = self.safety.speed_scale(self.safety.nearest_ahead(self.scan_points))
            if scale == 0.0:
                self.message = 'manuel: önde engel'
            v *= scale
        self.publish_cmd(v, w)

    def on_route(self, msg):
        if self.manual:
            return
        """Yeni rota ya da mevcut rotanın izin güncellemesi."""
        key = (msg.task_id, tuple(msg.nodes), msg.action)
        if key != self.route_key:
            if self.state in (RobotState.STATE_LOADING, RobotState.STATE_UNLOADING):
                return              # işi yarıda bırakma
            self.route_key = key
            if not msg.nodes:
                # boş rota: yönetici durdurdu (görev iptali)
                self.route = None
                self.route_id = msg.task_id
                self.follower.set_path([])
                self.detour = None
                self.detour_plan = None
                self.stop()
                self.state = RobotState.STATE_IDLE
                self.message = 'görev iptal edildi'
                return
            self.route = msg
            self.redock = None
            self.redock_count = 0
            self.dock_blocked = None
            self.detour = None
            self.detour_plan = None
            self.static_watch.reset()
            self.route_id = msg.task_id
            # tek düğümlü rota (zaten hedefteyse): takipçi doğrudan hizalanıp bitiriyor
            self.follower.set_path(list(zip(msg.xs, msg.ys)), msg.goal_yaw,
                                   reverse_first=msg.reverse_start)
            self.follower.cfg.max_speed = msg.max_speed or self.follower.cfg.max_speed
            if msg.load_id:
                self.load_id = msg.load_id
            self.state = RobotState.STATE_MOVING
            self.message = f'rota: {msg.nodes[0]} -> {msg.nodes[-1]}'
            self.get_logger().info(self.message)
        elif not self.follower.finished():
            self.route = msg       # sadece allowed_index değişti
        # aynı rota bittiyse yöneticinin tekrar yayınını yok say

    # Kontrol döngüsü
    def control_step(self):
        moving = abs(self.speed[0]) > 0.02 or abs(self.speed[1]) > 0.05
        self.battery.update(self.dt, moving, self.state == RobotState.STATE_CHARGING)
        self.pub_tray.publish(Float64(data=self.tray_target))

        if self.pose is None:
            return
        if self.manual:
            self.manual_step()
            return
        if self.position_std > self.max_std:
            if self.state != RobotState.STATE_ERROR:
                self.get_logger().warning(f'lokalizasyon güvenilmez (σ={self.position_std:.2f} m), '
                                          'yerinde dönerek konum aranıyor')
                self.search_start = self.now_s()
            self.state = RobotState.STATE_ERROR
            self.search_for_position()
            return
        self.search_start = None
        if self.message.startswith('lokalizasyon'):
            # belirsizlik düştü: hata durumundan ve ekrandaki eski uyarıdan çık
            if self.state == RobotState.STATE_ERROR:
                self.state = RobotState.STATE_MOVING if self.route else RobotState.STATE_IDLE
            self.message = ''

        if self.state in (RobotState.STATE_LOADING, RobotState.STATE_UNLOADING):
            self.stop()
            self.run_action()
            return
        if self.state == RobotState.STATE_CHARGING:
            self.stop()
            if self.battery.level >= 98.0:
                self.state = RobotState.STATE_IDLE
                self.message = 'şarj tamam'
            return
        if self.route is None or self.follower.finished():
            self.stop()
            return

        x, y, yaw = self.pose
        # İstasyona son DOCK_ZONE m: yanaşma alanı, düşük hız ve marker ile konum.
        # Sehpa ayakları istasyon merkezinden 0.85 m önde; robot önü bunlara
        # normal koruma alanıyla 1.9 m kala duruyordu, bölge ondan geniş olmalı.
        gx, gy = self.route.xs[-1], self.route.ys[-1]
        docking = (self.route.action != RouteCommand.ACTION_NONE
                   and math.hypot(gx - x, gy - y) < DOCK_ZONE
                   and self.follower.index == len(self.route.xs) - 1)
        if docking and self.marker_fix.valid(self.now_s()):
            x, y, yaw = self.marker_fix.corrected(self.pose, self.now_s())
            self.message = 'marker ile yanaşma'
        if self.detour is not None:
            self.drive_detour(x, y, yaw)
            return
        if self.redock is not None:
            self.drive_redock(x, y, yaw)
            return
        # parça hız sınırı (hız bölgesi, insan geçidi) ve yanaşma hızı
        seg = self.follower.index - 1
        limit = (self.route.speed_limits[seg] if 0 <= seg < len(self.route.speed_limits)
                 else None)
        if docking:
            limit = 0.2 if limit is None else min(limit, 0.2)
        v, w, status = self.follower.step(x, y, yaw, self.route.allowed_index, self.dt,
                                          speed_limit=limit,
                                          max_lateral_angle=DOCK_MAX_ANGLE if docking else None)
        undocking = status == 'reversing'
        if docking and status in ('driving', 'rotating'):
            v, w = self.center_on_stand(v, w)
        # Erken sapma: şeritte ilerde sabit bir nesne varsa durmayı beklemeden yana kay
        if (v > 0.0 and not (docking or undocking) and status == 'driving'
                and self.try_detour(x, y, yaw, seg, early=True)):
            return
        # geri giderken arka koridora bak
        # Sehpadan geri çıkış da yanaşma: arka ayaklar gövdenin hemen yanında, normal
        # arka alan onları engel görüp robotu sehpanın altında kilitliyordu.
        undocking = status == 'reversing'
        obstacle = (self.safety.nearest_behind(self.scan_points, docking or undocking)
                    if v < 0.0 else self.safety.nearest_ahead(self.scan_points, docking))
        scale = self.safety.speed_scale(obstacle, docking or undocking)

        if status == 'done':
            self.stop()
            self.finish_route()
            return
        if v != 0.0 and scale == 0.0:
            # koruma alanında engel: dur, sadece yerinde dönmeye izin ver
            v = 0.0
            self.state = RobotState.STATE_WAITING
            self.message = f'engel: {obstacle:.2f} m'
            self.blocked_since = self.blocked_since or self.now_s()
            if not (docking or undocking) and self.try_detour(x, y, yaw, seg):
                return
            if docking and self.try_redock(x, y, yaw):
                return
        elif status == 'holding':
            self.state = RobotState.STATE_WAITING
            self.message = 'trafik: geçiş izni bekleniyor'
        else:
            v *= scale
            self.state = RobotState.STATE_MOVING
            self.blocked_since = None
            self.dock_blocked = None
            self.static_watch.reset()
            if self.message.startswith(('engel', 'trafik')):
                self.message = ''
        self.publish_cmd(v, w)

    def try_detour(self, x, y, yaw, seg, early=False):
        """
        Önde engel: sabit bir nesneyse ve bu parçada izin varsa etrafından dolaşma
        rotası kur. early: robot daha durmadan, engel görüldüğü anda (yavaşlayarak yana
        kayar). İnsan (bacak çifti) için dolaşılmıyor, bekleniyor; insan olabilecek küçük
        nesnede uzun süre sabit kalırsa nesne sayılıyor.
        """
        ok = self.route.bypass_ok[seg] if 0 <= seg < len(self.route.bypass_ok) else False
        if not ok:
            return False
        front = obstacle_cluster(self.scan_points)
        (ax, ay), (bx, by) = self.follower.points[seg], self.straight_end(seg)
        if len(front):
            c, sn = math.cos(yaw), math.sin(yaw)
            world = np.column_stack([x + front[:, 0] * c - front[:, 1] * sn,
                                     y + front[:, 0] * sn + front[:, 1] * c])
            # diğer robotlar (trafikte bekleyen dahil) dolaşılacak engel değil
            mine = np.zeros(len(front), dtype=bool)
            for pose in self.others:
                mine |= in_footprint(world, pose)
            if mine.any():
                self.static_watch.reset()
                self.maybe_watch.reset()
                return False
            # Sabit yapı (duvar, kolon, raf) ve bu parçanın bitişinin (dönüş düğümü)
            # ötesindekiler de değil: şerit sonundaki duvarı engel sanıp robot doğu
            # duvarındaki açıklıktan dar koridora dolaşmıştı.
            keep = np.ones(len(front), dtype=bool)
            if self.static is not None:
                keep &= ~self.static.is_static(world)
            seg_len = math.hypot(bx - ax, by - ay)
            along = ((world[:, 0] - ax) * (bx - ax) + (world[:, 1] - ay) * (by - ay)) / max(seg_len, 1e-6)
            keep &= along < seg_len - 0.3
            front = front[keep]
        if len(front) == 0:
            self.static_watch.reset()
            self.maybe_watch.reset()
            return False
        kinds = {d[0] for d in classify(clusters(front))}
        if 'insan' in kinds:
            self.static_watch.reset()
            self.maybe_watch.reset()
            if not early:
                self.message += ' (insan, bekleniyor)'
            return False
        watch = self.maybe_watch if 'engel' not in kinds else self.static_watch
        if not watch.update(self.now_s(), front, (x, y, yaw)):
            if not early:
                self.message += ' (bekleniyor)'
            return False
        planner = DetourPlanner(self.follower.points[seg], self.straight_end(seg),
                                static_map=self.static)
        planner.add_scan(self.scan_points, (x, y, yaw))
        path = planner.plan((x, y, yaw))
        if path is None:
            if not early:
                self.message = 'engel: dolaşacak yer yok, bekleniyor'
            return False
        # sapma trafik izninin ötesine taşmasın (oradaki düğüm başka robotun olabilir)
        allowed = self.follower.points[min(self.route.allowed_index, len(self.follower.points) - 1)]
        remaining = math.hypot(allowed[0] - x, allowed[1] - y)
        if math.hypot(path[-1][0] - x, path[-1][1] - y) > remaining + DETOUR_RESERVE \
                and self.route.allowed_index < len(self.follower.points) - 1:
            if not early:
                self.message = 'engel: sapma için trafik izni bekleniyor'
            return False
        self.detour = PathFollower(FollowerConfig(max_speed=self.detour_speed))
        self.detour.set_path([(x, y)] + path)
        self.detour_plan = planner
        self.detour_replan_t = self.now_s()
        self.static_watch.reset()
        self.state = RobotState.STATE_MOVING
        self.message = 'engelin etrafından dolaşıyor'
        self.get_logger().info(self.message)
        return True

    def center_on_stand(self, v, w):
        """
        Sehpaya girerken direksiyonu sehpanın kendisine göre ver: lidarda sol ve sağ ayak
        sıralarının orta çizgisi (stand_axis_from_legs). Konum tahmininin yanal hatası
        robotu ayağa sürtüyordu; ayaklara göre hizalanınca santim mertebesinde ortalıyor.
        Derinlik (ne kadar gireceği) yine rota sonundan.
        """
        axis = stand_axis_from_legs(self.scan_points)
        if axis is None:
            return v, w
        c0, c1 = axis
        ang = math.atan(c1)
        # eksen solda (c0 > 0) ya da sola dönük (ang > 0): sola dön
        w = max(-0.4, min(0.4, LEG_K_ANG * ang + LEG_K_LAT * c0))
        v = 0.15 * max(0.0, 1.0 - abs(ang) / 0.25) * max(0.0, 1.0 - abs(c0) / 0.25)
        self.message = f'sehpaya hizalanıyor (ayaklar): {c0 * 100:+.0f} cm, {math.degrees(ang):+.1f}°'
        return v, w

    def search_for_position(self):
        """
        Konum belirsiz: yerinde yavaşça dönerek marker ve sabit yapı ara (harita eşleştirme
        ve marker belirsizliği düşürür). Etrafta 1 m içinde engel varsa dönmüyor; en fazla
        iki tur, sonra operatör gerekiyor.
        """
        start = self.search_start or self.now_s()
        pts = np.asarray(self.scan_points, dtype=float).reshape(-1, 2)
        crowded = len(pts) and bool((np.hypot(pts[:, 0], pts[:, 1]) < 1.0 + BODY_REAR).any())
        if self.now_s() - start > SEARCH_TIME or crowded:
            self.stop()
            self.message = (f'lokalizasyon güvenilmez (σ={self.position_std:.2f} m), '
                            + ('etrafı dolu, dönemiyor' if crowded else 'operatör gerekli'))
            return
        self.publish_cmd(0.0, SEARCH_TURN)
        self.message = f'konum aranıyor, yerinde dönüyor (σ={self.position_std:.2f} m)'

    def try_redock(self, x, y, yaw):
        """
        Sehpaya girerken ayağa takıldı: yanal hata ya da açı fazla. REDOCK_AFTER s sonra
        sehpa ekseni üzerinde REDOCK_BACK m geriye, geri geri çekil, sehpaya tam dön ve
        tekrar düz gir. Sehpa ayaklarının arası gövdeden sadece ~9 cm geniş; son metrede
        açılı düzeltme ayağa sürtüyordu.
        """
        now = self.now_s()
        self.dock_blocked = self.dock_blocked or now
        if now - self.dock_blocked < REDOCK_AFTER or self.redock_count >= REDOCK_MAX:
            if self.redock_count >= REDOCK_MAX:
                self.message = 'sehpaya girilemiyor, operatör gerekli'
            return False
        gx, gy = self.route.xs[-1], self.route.ys[-1]
        gyaw = self.route.goal_yaw
        if math.isnan(gyaw):
            return False
        ux, uy = math.cos(gyaw), math.sin(gyaw)
        along = (x - gx) * ux + (y - gy) * uy          # sehpa merkezine göre (önde negatif)
        tx, ty = gx + (along - REDOCK_BACK) * ux, gy + (along - REDOCK_BACK) * uy
        self.redock = PathFollower(FollowerConfig(max_speed=0.25))
        self.redock.set_path([(x, y), (tx, ty)], goal_yaw=gyaw, reverse_first=True)
        self.redock_count += 1
        self.dock_blocked = None
        self.state = RobotState.STATE_MOVING
        self.message = f'yeniden yanaşma ({self.redock_count}/{REDOCK_MAX}): geri çekiliyor'
        self.get_logger().info(self.message)
        return True

    def drive_redock(self, x, y, yaw):
        """Sehpa ekseninde geri çekil ve sehpaya dön; bitince ana rota sehpaya düz girer."""
        v, w, status = self.redock.step(x, y, yaw, 1, self.dt)
        if status == 'done':
            self.redock = None
            self.stop()
            self.message = 'sehpaya yeniden giriliyor'
            return
        if v < 0.0:
            obstacle = self.safety.nearest_behind(self.scan_points, True)
            if self.safety.speed_scale(obstacle, True) == 0.0:
                v = 0.0
        self.publish_cmd(v, w)

    def straight_end(self, seg):
        """
        Rotanın seg parçasından itibaren düz devam ettiği son nokta: şeritte düğümler 4 m
        arayla, paletin etrafından dolaşmak ~6 m sürüyor. Sapma düğümde değil rotanın
        döndüğü yerde bitmeli (dönüşün ötesine taşarsa robot rotadan çıkıyordu).
        """
        pts = self.follower.points
        ax, ay = pts[seg]
        bx, by = pts[seg + 1]
        heading = math.atan2(by - ay, bx - ax)
        end = seg + 1
        # trafik izninin ötesine sapma yok (ayrılmamış düğüme girmek çarpışma riski)
        limit = min(len(pts) - 1, max(seg + 1, self.route.allowed_index))
        while end + 1 <= limit:
            seg_ok = self.route.bypass_ok[end] if end < len(self.route.bypass_ok) else False
            nx, ny = pts[end + 1]
            px, py = pts[end]
            if not seg_ok or abs(math.remainder(math.atan2(ny - py, nx - px) - heading, 2 * math.pi)) > 0.09:
                break
            end += 1
        return pts[end]

    def drive_detour(self, x, y, yaw):
        """
        Sapma rotasını sür. Her DETOUR_REPLAN s'de engel hafızası son taramayla
        güncellenip rota yeniden çiziliyor: engelin arkası daha genişse robot yanal
        mesafesini artırıyor. Bitince ana rotaya engelin ötesinden devam.
        """
        plan = self.detour_plan
        plan.add_scan(self.scan_points, (x, y, yaw))
        if self.now_s() - self.detour_replan_t >= DETOUR_REPLAN:
            self.detour_replan_t = self.now_s()
            path = plan.plan((x, y, yaw))
            if path is None:
                self.stop()
                self.state = RobotState.STATE_WAITING
                self.message = 'sapma: engel büyüdü, geçecek yer yok'
                return
            self.detour.set_path([(x, y)] + path)
        if plan.passed((x, y, yaw)):
            self.detour.points = []
        v, w, status = self.detour.step(x, y, yaw, len(self.detour.points) - 1, self.dt)
        if status == 'done':
            self.detour_plan = None
            self.detour = None
            self.follower.skip_passed(x, y, self.route.allowed_index)
            self.message = ''
            self.stop()
            return
        obstacle = self.safety.nearest_ahead(self.scan_points)
        scale = self.safety.speed_scale(obstacle)
        if v != 0.0 and scale == 0.0:
            v = 0.0
            self.state = RobotState.STATE_WAITING
            self.message = f'dolaşırken engel: {obstacle:.2f} m'
            # Sapma yolu da kapalı: DETOUR_RETRY s sonra sapmayı bırak. Normal akış
            # engel hâlâ sabitse yeni konumdan (engeli artık yandan da gören) plan kurar.
            self.detour_blocked = self.detour_blocked or self.now_s()
            if self.now_s() - self.detour_blocked > DETOUR_RETRY:
                self.detour = None
                self.detour_plan = None
                self.detour_blocked = None
                self.static_watch.reset()
                self.message = 'sapma kapalı, yeniden planlanıyor'
                self.stop()
                return
        else:
            v *= scale
            self.detour_blocked = None
            self.state = RobotState.STATE_MOVING
            self.message = 'engelin etrafından dolaşıyor'
        self.publish_cmd(v, w)

    def finish_route(self):
        """Rota sonundaki işi başlatır."""
        action = self.route.action
        if action == RouteCommand.ACTION_PICK:
            self.state = RobotState.STATE_LOADING
            self.action_until = self.now_s() + self.action_time
            self.message = 'yük alınıyor'
        elif action == RouteCommand.ACTION_DROP:
            self.state = RobotState.STATE_UNLOADING
            self.action_until = self.now_s() + self.action_time
            self.message = 'yük bırakılıyor'
        elif action == RouteCommand.ACTION_CHARGE:
            self.state = RobotState.STATE_CHARGING
            self.message = 'şarj oluyor'
        else:
            self.state = RobotState.STATE_IDLE
            self.message = 'hedefte'
        self.route = None

    def run_action(self):
        """
        Tepsiyi kaldır (yük alma) ya da indir (bırakma); süre dolunca işi bitir.
        Taşırken tepsi kalkık kalıyor.
        """
        lifting = self.state == RobotState.STATE_LOADING
        self.tray_target = self.tray_lift if lifting else 0.0
        if self.now_s() >= self.action_until:
            self.loaded = lifting
            if not lifting:
                self.load_id = ''
            self.state = RobotState.STATE_IDLE
            self.message = 'yük alındı' if lifting else 'yük bırakıldı'

    # Çıktılar
    def stop(self):
        self.publish_cmd(0.0, 0.0)

    def publish_cmd(self, v, w):
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.pub_cmd.publish(t)

    def publish_state(self):
        s = RobotState()
        s.stamp = self.get_clock().now().to_msg()
        s.name = self.robot_name
        s.state = self.state
        s.loaded = self.loaded
        s.load_id = self.load_id
        if self.pose:
            s.x, s.y, s.yaw = self.pose
        s.linear_speed, s.angular_speed = float(self.speed[0]), float(self.speed[1])
        s.battery = float(self.battery.level)
        s.task_id = self.route_id
        if self.route is not None:
            s.path = list(self.route.nodes[self.follower.reached:])
            s.goal_node = self.route.nodes[-1] if self.route.nodes else ''
            s.current_node = self.route.nodes[self.follower.reached] if self.route.nodes else ''
            s.progress = self.follower.reached
        s.position_std = float(self.position_std)
        s.wheel_slip = self.slip
        s.markers_visible = max(0, min(255, self.markers))
        s.vio_status = self.vio_status
        s.message = self.message
        self.pub_state.publish(s)

    def on_fleet(self, msg):
        self.others = [(r.x, r.y, r.yaw) for r in msg.robots
                       if r.name != self.robot_name and r.position_std > 0.0]

    def publish_perception(self):
        """
        Kendi taramamdaki bilinmeyen nesneler, harita çerçevesinde. Pozu o anki kendi
        EKF pozumdan alıyorum: arayüz tarafında 5 Hz'lik durum pozuyla çevirince hareket
        halinde 10-20 cm kayıyor, duvar yüzeyi bile nesne görünüyordu.
        """
        if self.static is None or self.pose is None or len(self.scan_points) == 0 \
                or self.position_std > self.max_std:
            return
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        pts = np.asarray(self.scan_points, dtype=float)
        world = np.column_stack([x + pts[:, 0] * c - pts[:, 1] * s, y + pts[:, 0] * s + pts[:, 1] * c])
        # Harita uyumu: taramanın sabit yapıya oturan oranı düşükse pozum yanlış (duvarlar
        # haritadakiyle çakışmıyor); o zaman duvarlar "insan/engel" görünür, yayınlama.
        near = np.hypot(pts[:, 0], pts[:, 1]) < 5.0
        if near.sum() >= 30:
            match = float(self.static.is_static(world[near]).mean())
            self.map_match = match
            if match < MIN_MAP_MATCH:
                return
        dets = detect(world, self.static, self.others, (x, y, yaw))
        out = {k: PoseArray() for k in ('insan', 'olası_insan', 'engel')}
        stamp = self.get_clock().now().to_msg()
        for msg in out.values():
            msg.header.frame_id = 'map'
            msg.header.stamp = stamp
        for kind, dx, dy, sx, sy in dets:
            p = Pose()
            p.position.x, p.position.y = dx, dy
            p.position.z = max(sx, sy)            # boyut (z kullanılmıyor)
            p.orientation.w = 1.0
            out[kind].poses.append(p)
        self.pub_people.publish(out['insan'])
        self.pub_maybe.publish(out['olası_insan'])
        self.pub_objects.publish(out['engel'])

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9


def main():
    rclpy.init()
    node = RobotAgent()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
