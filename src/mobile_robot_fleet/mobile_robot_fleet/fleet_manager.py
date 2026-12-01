#!/usr/bin/env python3
"""
Filo yöneticisi.

  - Robot kaydı: simde robotu Gazebo'ya ekleyip yazılım yığınını başlatıyor,
    çıkarırken ikisini de kapatıyor. Gerçek robotta sadece kayıt tutuyor.
  - Görevler: pickup -> dropoff. En yakın uygun robota atıyor, iki aşamalı rota üretiyor.
  - Trafik: düğüm rezervasyonu (traffic.TrafficManager), rotaların allowed_index'i.
  - Boşta kalan robotu boş park yerine, bataryası azalanı şarja gönderiyor; iş yokken
    bataryası yarıya inen robotu boş şarj ünitesine (fırsat şarjı) yolluyor.
  - Yol planı: editörden gelen plan (kapalı yol, hız bölgesi, dar koridor) /fleet/edit_plan
    ile değişiyor, etkilenen rotalar yeniden hesaplanıyor. Plan kalıcı dosyada.
  - Kilitlenme: bekleme grafındaki döngü tespit edilip bir robot başka yola alınıyor.
  - Haritalama: seçilen robotta slam_toolbox'ı açıp robotu tur attırıyor, haritayı
    fabrika koordinatlarına (map=world) hizalama bilgisiyle kaydediyor.
  - /fleet/status: arayüzün tek veri kaynağı.

Yalçın OLGAÇ
"""

import copy
import itertools
import json
import math
import os
import signal
import subprocess
import time
from dataclasses import dataclass, field

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from mobile_robot_interfaces.msg import FleetStatus, FleetTask, RobotState, RouteCommand
from mobile_robot_interfaces.srv import (AddRobot, AddTask, CancelTask, MappingCommand,
                                         EditPlan, RemoveRobot, RobotCommand, SendRobot,
                                         SetManual)
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity
from std_msgs.msg import Bool

from mobile_robot_fleet import tasks as T
from mobile_robot_fleet.graph import STAND_TYPES, RoadGraph
from mobile_robot_fleet.perception import StaticMap
from mobile_robot_fleet.traffic import TrafficManager, find_wait_cycles

LOW_BATTERY = 25.0          # bunun altında görev alma, şarja git
READY_BATTERY = 60.0        # şarjdaki robot bu seviyeden sonra görev alabilir
OFFLINE_AFTER = 4.0         # s, durum gelmezse çevrimdışı
ON_GRAPH = 0.6              # m, robot bir düğüme bu kadar yakınsa o düğümde sayılır
# Serbest hedefin şerit merkezine en az uzaklığı: robotun dönme yarıçapı (0.9 m) +
# yanından geçen robotun yarı genişliği (0.55 m). Daha yakın duran robot şeridi kapatıyor.
LANE_CLEARANCE = 1.5
OFF_GRAPH_BLOCK = 1.6       # m, yol ağı dışında duran robotun kapattığı şerit düğümü yarıçapı
LOCALIZED_STD = 1.5         # m, üstünde robotun bildirdiği konumla rota planlanmıyor
SPOT_CLEARANCE = 1.2        # m, park/şarj yerinde bu kadar yakında robot varsa yer dolu
STUCK_AFTER = 6.0           # s, engel/hata ile bu kadar duran robot sırasını bırakır
YIELD_FOR = 15.0            # s, sırayı bırakma süresi (sonra yeniden ister)
BODY_RADIUS = 1.0           # m, robot gövdesinin kapladığı düğüm yarıçapı
OPPORTUNITY_BATTERY = 55.0  # iş kuyruğu boşken bunun altındaki robot şarja gider
TASK_MIN_BATTERY = 35.0     # görev verilecek robotun en az bataryası
STUCK_AVOID_COST = 60.0     # m karşılığı: takılı robotun düğümünden geçmenin cezası
REPLAN_WAIT = 5.0           # s, takılı robotun arkasında bu kadar bekleyen yeniden planlanır
BOOT_TIMEOUT = 90.0         # s, eklendikten bu kadar sonra hâlâ konumu yoksa robot yeniden başlatılır
MAX_RESTARTS = 2            # robot başına otomatik yeniden başlatma sınırı
# Haritalama turu ara noktaları (büyük fabrika): oda döngüsü, B şeridi, A şeridi
MAPPING_TOUR = ('RA_60', 'RB_50', 'B_0', 'B_-36', 'A_-36', 'A_0', 'A_36')


@dataclass
class RobotEntry:
    """Yöneticinin bir robot hakkında tuttuğu her şey."""

    name: str
    spawn_node: str
    process: object = None              # simde robot yığınının süreci
    state: RobotState = None
    last_seen: float = 0.0
    node: str = ''                      # en son bulunduğu yol ağı düğümü
    route: RouteCommand = None
    route_acked: bool = False           # robot bu rotayı aldığını bildirdi mi
    task_id: str = ''
    phase: int = T.QUEUED               # görevdeki aşama
    mapping: bool = False
    manual: bool = False
    hold: bool = False                  # operatör yerleştirdi: otomatik parka gönderme
    mapping_process: object = None
    added: float = field(default_factory=time.time)
    stuck_since: float = None           # engel/hata ile durmaya başladığı an
    yield_until: float = 0.0            # bu ana kadar sadece bulunduğu yeri tutar
    waiting_on: str = ''                # trafikte beklediği robot
    waiting_since: float = None
    replanned_at: float = 0.0
    route_goal: tuple = None            # (hedef, iş, görev, yük, nokta): yeniden planlama için
    paused: bool = False                # operatör duraklattı: bulunduğu yerde bekler
    booted: bool = False                # en az bir kez konum üretti (bekçi sadece açılışa bakar)


class FleetManager(Node):

    def __init__(self):
        super().__init__('fleet_manager')
        cfg = os.path.join(get_package_share_directory('mobile_robot_fleet'), 'config')
        p = self.declare_parameter
        # Aktif yol planı kullanıcı dizininde; yoksa fabrikanın varsayılan ağı ile başlıyor.
        # Editörde yapılan her değişiklik buraya yazılıyor, yeniden açılışta korunuyor.
        base = p('graph_file', os.path.join(cfg, 'factory_graph.yaml')).value
        self.plan_file = os.path.expanduser(p('plan_file', '~/.mobile_robot_fleet/plans/'
                                              f'{os.path.splitext(os.path.basename(base))[0]}.yaml').value)
        os.makedirs(os.path.dirname(self.plan_file), exist_ok=True)
        self.graph = RoadGraph.from_yaml(self.plan_file if os.path.exists(self.plan_file) else base)
        # sabit yapı ızgarası: editörde çizilen yolun bir yapıdan geçip geçmediği için
        static = os.path.join(cfg, f'{self.world_name()}_static.npz')
        self.static = StaticMap.from_file(static, margin=0.0) if os.path.exists(static) else None
        self.plan_version = 1
        self.sim = p('sim', True).value
        self.world = p('world', 'factory').value
        self.max_robots = p('max_robots', 12).value
        self.max_speed = p('max_speed', 1.0).value
        self.vio = p('vio', 'none').value
        self.maps_dir = os.path.expanduser(p('maps_dir', '~/.mobile_robot_fleet/maps').value)
        os.makedirs(self.maps_dir, exist_ok=True)

        self.robots = {}
        self.book = T.TaskBook()
        self.traffic = TrafficManager(lookahead=2, no_wait=self.graph.no_wait_nodes())
        self.route_pubs = {}
        self.state_subs = {}
        self.mapping_poses = {}             # robot -> {'global': Odometry, 'slam': Pose}
        self.map_file = ''
        self.route_seq = itertools.count(1)
        self.respawn = []                   # (robot, yer, zaman): bekçinin yeniden eklemeleri
        self.restarts = {}

        self.pub_status = self.create_publisher(FleetStatus, '/fleet/status', 10)
        # simde robot modelini kaldırmak için (ros_gz_bridge servis köprüsü)
        self.gz_remove = self.create_client(DeleteEntity, f'/world/{self.world}/remove')
        self.create_service(AddTask, '/fleet/add_task', self.srv_add_task)
        self.create_service(CancelTask, '/fleet/cancel_task', self.srv_cancel_task)
        self.create_service(AddRobot, '/fleet/add_robot', self.srv_add_robot)
        self.create_service(RemoveRobot, '/fleet/remove_robot', self.srv_remove_robot)
        self.create_service(SendRobot, '/fleet/send_robot', self.srv_send_robot)
        self.create_service(MappingCommand, '/fleet/mapping', self.srv_mapping)
        self.create_service(SetManual, '/fleet/set_manual', self.srv_set_manual)
        self.create_service(EditPlan, '/fleet/edit_plan', self.srv_edit_plan)
        self.create_service(RobotCommand, '/fleet/robot_command', self.srv_robot_command)
        self.manual_pubs = {}
        self.create_timer(0.5, self.tick)

        # Başlangıç robotları birkaç saniye arayla: 10 robotun yazılımı aynı anda açılınca
        # (her biri ~10 süreç) makine ve sim birkaç dakika tıkanıyordu
        # İlk robot da hemen değil: Gazebo penceresi büyük dünyayı yüklerken eklenen
        # model sunucuda oluyor ama pencereye hiç düşmüyordu (arayüzde var, Gazebo'da yok).
        self.pending_robots = p('initial_robots', 2).value
        self.spawn_delay = p('initial_spawn_delay', 20.0).value
        self.spawn_started = time.time()
        self.spawn_timer = self.create_timer(4.0, self.spawn_next,
                                             clock=Clock(clock_type=ClockType.STEADY_TIME))

    def world_name(self):
        return self.get_parameter('world').value if self.has_parameter('world') else 'factory'

    def spawn_next(self):
        if time.time() - self.spawn_started < self.spawn_delay:
            return
        if self.pending_robots <= 0:
            self.spawn_timer.cancel()
            return
        self.pending_robots -= 1
        ok, msg = self.add_robot('', '')
        self.get_logger().info(msg)

    # ------------------------------------------------------------ robotlar
    def free_spot(self, kinds=('parking',), near=None):
        """
        Kimsenin durmadığı, kimsenin hedefi olmayan istasyon. near verilirse o robota
        rota mesafesi en kısa olanı; aksi halde listedeki ilk boş olanı döner.
        """
        busy = {r.node for r in self.robots.values() if r is not near} | {
            r.route.nodes[-1] for r in self.robots.values() if r.route and r.route.nodes}
        # konumu henüz bilinmeyen robotun eklendiği yer de dolu; konumu bilinen robotun
        # fiilen durduğu yer de (düğüm bilgisi ne derse desin). Yoksa yeni robot
        # açılmakta olan bir robotun üstüne ekleniyordu.
        bodies = []
        for r in self.robots.values():
            if r is near:
                continue
            if self.localized(r):
                bodies.append((r.state.x, r.state.y))
            else:
                busy.add(r.spawn_node)

        def occupied(n):
            x, y = self.graph.xy(n)
            return any(math.hypot(x - bx, y - by) < SPOT_CLEARANCE for bx, by in bodies)
        free = [n for kind in kinds for n in self.graph.stations(kind)
                if n not in busy and not occupied(n)
                and self.traffic.holder(n) in (None, getattr(near, 'name', None))]
        if not free:
            return None
        if near is None or not self.localized(near):
            return free[0]
        start, _ = self.graph.nearest_node(near.state.x, near.state.y, ('lane',))

        def cost(n):
            p = self.graph.shortest_path(start, n)
            return self.graph.path_length(p) if p else math.inf
        return min(free, key=cost)

    def add_robot(self, name, spawn_node):
        if len(self.robots) >= self.max_robots:
            return False, f'en fazla {self.max_robots} robot'
        if not name:
            k = 1
            while f'robot{k}' in self.robots:
                k += 1
            name = f'robot{k}'
        if name in self.robots:
            return False, f'{name} zaten var'
        spawn_node = spawn_node or self.free_spot(('parking', 'charger'))
        if spawn_node is None or spawn_node not in self.graph.nodes:
            return False, 'boş park/şarj yeri yok'
        entry = RobotEntry(name=name, spawn_node=spawn_node, node=spawn_node)
        if self.sim:
            x, y = self.graph.xy(spawn_node)
            yaw = self.graph.station_yaw(spawn_node)
            yaw = 0.0 if math.isnan(yaw) else yaw
            cmd = ['ros2', 'launch', 'mobile_robot_bringup', 'fleet_robot.launch.py',
                   f'name:={name}', f'x:={x}', f'y:={y}', f'yaw:={yaw}', f'world:={self.world}',
                   f'vio:={self.vio}']
            log = open(os.path.join(self.maps_dir, '..', f'{name}.log'), 'w')
            entry.process = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                             start_new_session=True)
        self.robots[name] = entry
        self.traffic.hold(name, spawn_node)
        self.route_pubs[name] = self.create_publisher(RouteCommand, f'/{name}/fleet/route', 10)
        self.manual_pubs[name] = self.create_publisher(Bool, f'/{name}/fleet/manual_enable', 10)
        self.state_subs[name] = self.create_subscription(
            RobotState, f'/{name}/fleet/state', lambda m, n=name: self.on_state(n, m), 10)
        return True, f'{name} eklendi ({spawn_node})'

    def remove_robot(self, name):
        entry = self.robots.pop(name, None)
        if entry is None:
            return False, f'{name} yok'
        task = self.book.of_robot(name)
        if task:
            task.state = T.FAILED
            task.message = 'robot filodan çıkarıldı'
            task.finished = time.time()
        for proc in (entry.mapping_process, entry.process):
            stop_process(proc)
        if self.sim:
            req = DeleteEntity.Request()
            req.entity = Entity(name=name, type=Entity.MODEL)
            self.gz_remove.call_async(req)
        self.traffic.release_all(name)
        self.destroy_subscription(self.state_subs.pop(name))
        self.destroy_publisher(self.route_pubs.pop(name))
        self.destroy_publisher(self.manual_pubs.pop(name))
        return True, f'{name} çıkarıldı'

    def on_state(self, name, msg):
        entry = self.robots.get(name)
        if entry is None:
            return
        entry.state = msg
        entry.last_seen = time.time()
        if entry.route and msg.task_id == entry.route.task_id:
            entry.route_acked = True
        if not self.localized(entry):
            return              # konum henüz anlamsız (0, 0): düğüm bilgisine dokunma
        entry.booted = True
        if entry.route and msg.task_id == entry.route.task_id and msg.path:
            entry.node = entry.route.nodes[min(msg.progress, len(entry.route.nodes) - 1)]
        else:
            near, d = self.graph.nearest_node(msg.x, msg.y)
            if d < 0.6:
                entry.node = near

    def online(self, entry):
        return entry.state is not None and time.time() - entry.last_seen < OFFLINE_AFTER

    @staticmethod
    def localized(entry):
        """
        Robotun bildirdiği konum kullanılabilir mi? Global EKF ilk çıktısını verene kadar
        ajan konumu (0, 0) ve σ=0 bildiriyor. Bu konumla rota planlanınca robot fabrikanın
        ortasındaki bir düğüme doğru duvarların içinden rota alıyordu.
        """
        s = entry.state
        return s is not None and 0.0 < s.position_std <= LOCALIZED_STD

    def idle(self, entry):
        """Yeni iş verilebilir mi?"""
        s = entry.state
        return (self.online(entry) and self.localized(entry) and entry.route is None
                and not entry.mapping and not entry.paused and not s.loaded
                and not entry.manual
                and not entry.task_id and s.state in (RobotState.STATE_IDLE, RobotState.STATE_CHARGING)
                and (s.state != RobotState.STATE_CHARGING or s.battery >= READY_BATTERY)
                and s.battery >= LOW_BATTERY)

    # ------------------------------------------------------------ rotalar
    def send(self, entry, goal, action, task_id='', load_id='', via=None, point=None, avoid=None):
        """
        Robota rota verir.
          goal : hedef düğüm (point verilirse yok sayılır)
          via  : sırayla uğranacak ara düğümler
          point: (x, y, yaw) serbest hedef; robot en yakın şerit düğümüne kadar yol
                 ağıyla gider, son kısmı düz yaklaşır.
        Robot yol ağının dışındaysa (manuel sürüşten sonra) mevcut konumundan en yakın
        düğüme düz bir başlangıç parçası ekleniyor.
        """
        if not self.localized(entry):
            self.get_logger().warning(f'{entry.name}: konumu henüz bilinmiyor, rota verilmedi')
            return False
        # Takılı robotların üstünde durduğu düğümler pahalı: alternatif yol varsa oradan
        if avoid is None:
            avoid = self.stuck_nodes(exclude=entry.name)
        names, xs, ys = [], [], []
        start = entry.node
        if entry.state is not None:
            nx, ny = self.graph.xy(start) if start in self.graph.nodes else (math.inf, math.inf)
            if math.hypot(entry.state.x - nx, entry.state.y - ny) > ON_GRAPH:
                start, _ = self.graph.nearest_node(entry.state.x, entry.state.y, ('lane',))
                names.append(f'@{entry.name}:baslangic')
                xs.append(entry.state.x)
                ys.append(entry.state.y)
        goal_yaw = self.graph.station_yaw(goal) if goal else float('nan')
        if point is not None:
            goal, _ = self.graph.nearest_node(point[0], point[1], ('lane',))
            goal_yaw = point[2]
        waypoints = [start] + list(via or []) + [goal]
        path = [waypoints[0]]
        for a, b in zip(waypoints, waypoints[1:]):
            leg = self.graph.shortest_path(a, b, avoid=avoid, avoid_cost=STUCK_AVOID_COST)
            if leg is None:
                self.get_logger().warning(f'{entry.name}: {a} -> {b} rota yok')
                return False
            path += leg[1:]
        if names and len(path) >= 2:
            # Yol ağı dışından başlarken robot ilk iki düğümün arasındaysa ilk düğüm
            # geride kalmış: oraya dönmesin, rezerve de etmesin. Manuel sürülüp B_24'ü
            # geçmiş robot B_24'e dönmek için izin bekliyor, B_24'ü tutan arkadaki
            # robot da onu engel görüp bekliyordu (fiziksel kilitlenme).
            (ax, ay), (bx, by) = self.graph.xy(path[0]), self.graph.xy(path[1])
            dx, dy = bx - ax, by - ay
            seg2 = dx * dx + dy * dy
            if seg2 > 1e-6 and ((entry.state.x - ax) * dx + (entry.state.y - ay) * dy) / seg2 > 0.0:
                path = path[1:]
        names += path
        xs += [float(self.graph.xy(n)[0]) for n in path]
        ys += [float(self.graph.xy(n)[1]) for n in path]
        if point is not None:
            names.append(f'@{entry.name}:hedef')
            xs.append(float(point[0]))
            ys.append(float(point[1]))
        r = RouteCommand()
        # her rotanın benzersiz kimliği var; robot bunu geri bildirene kadar
        # rota bitmiş sayılmıyor (yoksa robotun eski "hedefte boşta" durumu yeni
        # rotayı anında bitirmiş gibi görünüyordu)
        r.task_id = f'{task_id or "GIT"}#{next(self.route_seq)}'
        r.nodes = names
        r.xs, r.ys = xs, ys
        r.goal_yaw = float(goal_yaw)
        r.action = action
        r.load_id = load_id
        r.max_speed = float(self.max_speed)
        r.allowed_index = 0
        # sehpalı istasyondan (raf, aktarma) çıkış geri geri: altında dönülemiyor
        r.reverse_start = (names[0] in self.graph.nodes and len(names) > 1
                           and self.graph.nodes[names[0]]['type'] in STAND_TYPES)
        r.speed_limits, r.bypass_ok = self.segment_rules(names)
        entry.route = r
        entry.route_goal = (goal, action, task_id, load_id, point)
        entry.route_acked = False
        return True

    def segment_rules(self, names):
        """
        Rota parçaları için hız sınırı ve "engelin etrafından dolaşabilir mi" bilgisi.
        Dolaşma sadece iki şerit düğümü arasında: dar koridorda, insan geçidinde,
        istasyon kolunda ve sanal başlangıç/hedef parçasında yok.
        """
        corridor = self.graph.corridor_nodes()
        speeds, bypass = [], []
        for a, b in zip(names, names[1:]):
            if a in self.graph.nodes and b in self.graph.nodes:
                v = self.graph.segment_speed(a, b, default=self.max_speed)
                lane = (self.graph.nodes[a]['type'] == 'lane' and self.graph.nodes[b]['type'] == 'lane')
                slow_zone = v < self.max_speed - 1e-6
                ok = lane and a not in corridor and b not in corridor and not slow_zone
            else:
                v, ok = self.max_speed, False
            speeds.append(float(v))
            bypass.append(bool(ok))
        return speeds, bypass

    def stuck_nodes(self, exclude=''):
        """Takılı (sırasını bırakmış) robotların gövdelerinin kapladığı düğümler."""
        now = time.time()
        out = set()
        for e in self.robots.values():
            if e.name != exclude and now < e.yield_until:
                out.update(self.body_nodes(e))
        return out

    def replan(self, entry, avoid=None, reason=''):
        """
        Robotun mevcut rotasını aynı hedefe yeniden hesapla (yol kapandı, kilitlenme,
        takılı robot). Yük alma/bırakma ve sehpadan çıkış sırasında dokunulmuyor.
        """
        goal = entry.route_goal
        s = entry.state
        if (goal is None or entry.route is None or s is None or s.state in (
                RobotState.STATE_LOADING, RobotState.STATE_UNLOADING) or entry.manual):
            return False
        if entry.route.reverse_start and s.progress == 0:
            return False            # hâlâ sehpanın altından geri geri çıkıyor
        old = list(entry.route.nodes)
        target, action, task_id, load_id, point = goal
        if not self.send(entry, target, action, task_id, load_id, point=point, avoid=avoid):
            return False
        if list(entry.route.nodes) == old:
            return False
        entry.replanned_at = time.time()
        self.get_logger().info(f'{entry.name}: yeni rota ({reason}) {" > ".join(entry.route.nodes[:6])}')
        return True

    # ------------------------------------------------------------ yol planı
    def plan_changed(self):
        """Plan değişti: trafik kuralları, kalıcı dosya ve etkilenen rotalar."""
        self.plan_version += 1
        self.traffic.no_wait = self.graph.no_wait_nodes()
        try:
            self.graph.save(self.plan_file)
        except OSError as e:
            self.get_logger().warning(f'plan kaydedilemedi: {e}')
        for entry in self.robots.values():
            if entry.route is None or entry.state is None:
                continue
            ahead = list(entry.route.nodes)[max(0, entry.state.progress):]
            blocked = any(n in self.graph.closed_nodes or (n in self.graph.nodes and self.graph.in_no_go(n))
                          for n in ahead[1:])
            blocked |= any((a, b) in self.graph.closed_edges for a, b in zip(ahead, ahead[1:]))
            if blocked:
                if not self.replan(entry, reason='yol kapandı'):
                    self.get_logger().warning(f'{entry.name}: kapanan yola alternatif yok, bekliyor')
            else:
                # hız bölgesi vb. değişmiş olabilir: kurallar güncellensin
                entry.route.speed_limits, entry.route.bypass_ok = self.segment_rules(list(entry.route.nodes))

    def release_for_operator(self, entry):
        """
        Operatör robotu başka işe alıyor (doğrudan görev, haritalama). Robot henüz yüke
        gidiyorsa görevi kuyruğa geri dönüyor; yük alıyor ya da taşıyorsa olmaz.
        """
        if entry.state and entry.state.loaded:
            return False, f'{entry.name} yüklü; önce yükünü bıraksın'
        old = self.book.tasks.get(entry.task_id)
        if old is not None and old.active:
            if entry.phase != T.TO_PICKUP or (entry.state and entry.state.state in (
                    RobotState.STATE_LOADING, RobotState.STATE_UNLOADING)):
                return False, f'{entry.name} yük alıyor/taşıyor ({old.id})'
            old.state, old.robot, old.message = T.QUEUED, '', f'{entry.name} başka işe alındı'
        entry.task_id = ''
        entry.route = None
        return True, ''

    def stop_robot(self, entry):
        """Robota boş rota gönder: mevcut rotayı bırakıp dursun."""
        r = RouteCommand()
        r.task_id = f'DUR#{next(self.route_seq)}'
        if entry.name in self.route_pubs:
            self.route_pubs[entry.name].publish(r)

    def srv_robot_command(self, req, res):
        """Operatörün robot paneli komutları: duraklat, devam, iptal, yük al/bırak, görev ver."""
        entry = self.robots.get(req.robot)
        cmd, data = req.command.strip(), req.data.strip()
        if entry is None:
            res.ok, res.message = False, f'{req.robot} yok'
            return res
        if entry.manual and cmd not in ('cancel',):
            res.ok, res.message = False, f'{entry.name} manuel kontrolde'
            return res
        if cmd == 'pause':
            entry.paused = True
            res.ok, res.message = True, f'{entry.name} duraklatıldı'
        elif cmd == 'resume':
            entry.paused = False
            res.ok, res.message = True, f'{entry.name} devam ediyor'
        elif cmd == 'cancel':
            task = self.book.tasks.get(entry.task_id)
            if task and task.active:
                self.book.cancel(task.id)
                task.message = 'operatör iptal etti'
            entry.task_id = ''
            entry.route = None
            entry.paused = False
            entry.hold = False          # şeritte kalmasın: boş park yerine gider (yüklüyse yüküyle)
            self.stop_robot(entry)
            loaded = entry.state is not None and entry.state.loaded
            res.ok = True
            res.message = (f'{entry.name}: görev iptal edildi'
                           + (' (yük üstünde, "Yük bırak" ile bir istasyona bırak)' if loaded else ''))
        elif cmd in ('pick', 'drop'):
            if data not in self.graph.nodes or self.graph.nodes[data]['type'] not in STAND_TYPES:
                res.ok, res.message = False, f'{data} sehpalı bir istasyon değil'
                return res
            loaded = entry.state is not None and entry.state.loaded
            if cmd == 'pick' and loaded:
                res.ok, res.message = False, f'{entry.name} zaten yüklü'
                return res
            if cmd == 'drop' and not loaded:
                res.ok, res.message = False, f'{entry.name} üzerinde yük yok'
                return res
            if entry.task_id:
                res.ok, res.message = False, f'{entry.name} görevde ({entry.task_id}); önce iptal et'
                return res
            action = RouteCommand.ACTION_PICK if cmd == 'pick' else RouteCommand.ACTION_DROP
            entry.paused = False
            entry.hold = True
            res.ok = self.send(entry, data, action, 'EL', f'EL-{entry.name}')
            res.message = (f'{entry.name} -> {data} ({"yük al" if cmd == "pick" else "yük bırak"})'
                           if res.ok else 'rota bulunamadı')
        elif cmd == 'assign':
            try:
                pickup, dropoff = [x.strip() for x in data.split(',')]
            except ValueError:
                res.ok, res.message = False, 'biçim: AL,BIRAK'
                return res
            valid = [n for k in STAND_TYPES for n in self.graph.stations(k)]
            if pickup not in valid or dropoff not in valid or pickup == dropoff:
                res.ok, res.message = False, 'geçersiz istasyon'
                return res
            if entry.state and entry.state.loaded:
                res.ok, res.message = False, f'{entry.name} yüklü; önce yükünü bıraksın'
                return res
            ok, msg = self.release_for_operator(entry)
            if not ok:
                res.ok, res.message = False, msg
                return res
            task = self.book.add(pickup, dropoff, 10)
            if self.send(entry, pickup, RouteCommand.ACTION_PICK, task.id, f'Y-{task.id}'):
                entry.hold = False
                entry.paused = False
                task.state = entry.phase = T.TO_PICKUP
                task.robot = entry.name
                task.started = time.time()
                entry.task_id = task.id
                res.ok, res.message = True, f'{task.id} -> {entry.name} ({pickup} -> {dropoff})'
            else:
                self.book.cancel(task.id)
                res.ok, res.message = False, 'rota bulunamadı'
        else:
            res.ok, res.message = False, f'bilinmeyen komut: {cmd}'
        if res.ok:
            self.get_logger().info(f'operatör: {res.message}')
        return res

    def blocked_edges(self, new):
        """
        Yeni plandaki, eski planda olmayan kenarlardan robot gövdesi (±0.45 m) genişliğinde
        sabit yapıya çarpanlar. Editörde şerit ile istasyon arasına kolon denk gelince
        robot kolonun önünde sonsuza kadar bekliyordu.
        """
        if self.static is None:
            return []
        out = []
        for (a, b) in new.edge_attr:
            if (a, b) in self.graph.edge_attr or (b, a) in self.graph.edge_attr:
                continue
            (ax, ay), (bx, by) = new.xy(a), new.xy(b)
            L = math.hypot(bx - ax, by - ay)
            if L < 1e-6:
                continue
            ux, uy = (bx - ax) / L, (by - ay) / L
            # uçlardaki düğüm çevresi (sehpa ayakları, şerit) hariç, aradaki bant
            pts = [(ax + ux * t - uy * l, ay + uy * t + ux * l)
                   for t in [x * 0.2 for x in range(int(L / 0.2) + 1)] if 0.9 < t < L - 0.9
                   for l in (-0.45, 0.0, 0.45)]
            if pts and self.static.is_static(pts).any():
                hit = next(p for p, o in zip(pts, self.static.is_static(pts)) if o)
                out.append(f'{a}-{b} ({hit[0]:.1f}, {hit[1]:.1f})')
        return out

    def srv_edit_plan(self, req, res):
        cmd, data = req.command.strip(), req.data.strip()
        g = self.graph
        try:
            if cmd == 'get':
                res.ok = True
            elif cmd in ('close_edge', 'open_edge'):
                a, b = [x.strip() for x in data.split(',')]
                if (a, b) not in g.edge_attr:
                    raise ValueError(f'kenar yok: {a} -> {b}')
                edges = {(a, b), (b, a)} & set(g.edge_attr)     # çift yönlüyse ikisi birden
                (g.closed_edges.update if cmd == 'close_edge' else g.closed_edges.difference_update)(edges)
                res.ok, res.message = True, f'{a} - {b} {"kapatıldı" if cmd == "close_edge" else "açıldı"}'
            elif cmd in ('close_node', 'open_node'):
                if data not in g.nodes:
                    raise ValueError(f'düğüm yok: {data}')
                (g.closed_nodes.add if cmd == 'close_node' else g.closed_nodes.discard)(data)
                res.ok, res.message = True, f'{data} {"kapatıldı" if cmd == "close_node" else "açıldı"}'
            elif cmd in ('apply', 'load'):
                if cmd == 'load':
                    new = RoadGraph.from_yaml(os.path.expanduser(data))
                else:
                    new = RoadGraph.from_dict(yaml.safe_load(data))
                missing = [e.node for e in self.robots.values()
                           if e.node and not e.node.startswith('@') and e.node not in new.nodes]
                if missing:
                    raise ValueError(f'robotların bulunduğu düğümler planda yok: {", ".join(missing)}')
                clash = self.blocked_edges(new)
                if clash:
                    raise ValueError('yol sabit bir yapının (kolon, duvar, raf) içinden geçiyor: '
                                     + ', '.join(clash[:4]))
                self.graph = new
                res.ok, res.message = True, f'plan uygulandı ({len(new.nodes)} düğüm, {len(new.zones)} bölge)'
            elif cmd == 'save':
                g.save(os.path.expanduser(data))
                res.ok, res.message = True, f'kaydedildi: {data}'
            else:
                raise ValueError(f'bilinmeyen komut: {cmd}')
        except (ValueError, OSError, KeyError, TypeError) as e:
            res.ok, res.message = False, str(e)
        if res.ok and cmd not in ('get', 'save'):
            self.plan_changed()
            self.get_logger().info(f'yol planı: {res.message}')
        res.plan_yaml = yaml.safe_dump(self.graph.to_dict(), allow_unicode=True, sort_keys=False)
        return res

    def node_xy(self, entry, name):
        """Rota düğümünün koordinatı (sanal başlangıç/hedef noktaları dahil)."""
        if entry.route and name in entry.route.nodes:
            i = list(entry.route.nodes).index(name)
            return entry.route.xs[i], entry.route.ys[i]
        return self.graph.xy(name)

    def route_done(self, entry):
        """Robot rotasının sonuna varıp işi bitirdi mi?"""
        s = entry.state
        if entry.route is None or s is None or not entry.route_acked:
            return False
        gx, gy = entry.route.xs[-1], entry.route.ys[-1]
        at_goal = math.hypot(s.x - gx, s.y - gy) < 0.35
        busy = s.state in (RobotState.STATE_LOADING, RobotState.STATE_UNLOADING,
                           RobotState.STATE_MOVING, RobotState.STATE_WAITING)
        return at_goal and not busy and not s.path

    # ------------------------------------------------------------ ana döngü
    def watchdog(self):
        """
        Bekçi: eklendikten BOOT_TIMEOUT s sonra hâlâ konum üretmeyen robotun yazılımı
        yarım açılmış demektir (simde konteynerin bir yükleme cevabı kaybolunca köprü,
        ICP ve marker düğümleri hiç yüklenmiyordu). Robotu kaldırıp aynı yerde yeniden
        başlat. Yeniden ekleme, Gazebo modelinin silinmesine zaman tanımak için gecikmeli.
        """
        now = time.time()
        for name, spawn, due in list(self.respawn):
            if now >= due:
                self.respawn.remove((name, spawn, due))
                ok, msg = self.add_robot(name, spawn)
                self.get_logger().info(f'bekçi: {msg}')
        for entry in list(self.robots.values()):
            if (entry.booted or entry.manual or now - entry.added < BOOT_TIMEOUT
                    or self.restarts.get(entry.name, 0) >= MAX_RESTARTS):
                continue
            self.restarts[entry.name] = self.restarts.get(entry.name, 0) + 1
            self.get_logger().warning(f'bekçi: {entry.name} {BOOT_TIMEOUT:.0f} s içinde konum '
                                      f'üretmedi, yeniden başlatılıyor')
            spawn = entry.spawn_node
            self.remove_robot(entry.name)
            self.respawn.append((entry.name, spawn, now + 8.0))

    def tick(self):
        self.watchdog()
        for entry in list(self.robots.values()):
            if entry.route and self.route_done(entry):
                last = entry.route.nodes[-1]
                entry.node = last if last in self.graph.nodes else self.graph.nearest_node(
                    entry.state.x, entry.state.y)[0]
                entry.route = None
                self.advance_task(entry)
        self.assign_tasks()
        self.dispatch_idle()
        self.update_traffic()
        self.publish_status()

    def advance_task(self, entry):
        """Robot bir rotayı bitirince görevin sonraki aşamasına geçer."""
        if entry.mapping:
            entry.task_id = ''
            self.get_logger().info(f'{entry.name}: haritalama turu bitti, kaydetmeyi unutma')
            return
        task = self.book.tasks.get(entry.task_id)
        if task is None or not task.active:
            entry.task_id = ''
            return
        loaded = entry.state.loaded
        if entry.phase == T.TO_PICKUP:
            if not loaded:
                task.state, task.message = T.FAILED, 'yük alınamadı'
                entry.task_id = ''
                return
            task.state = entry.phase = T.TO_DROPOFF
            self.send(entry, task.dropoff, RouteCommand.ACTION_DROP, task.id, f'Y-{task.id}')
        elif entry.phase == T.TO_DROPOFF:
            task.state = T.DONE
            task.finished = time.time()
            task.message = f'{(task.finished - task.started):.0f} s'
            entry.task_id = ''
            self.get_logger().info(f'{task.id} tamamlandı ({entry.name}, {task.message})')

    def assign_tasks(self):
        for task in self.book.queued():
            # bataryası düşük robota görev verme: görev ortasında şarja kalmasın
            idle = [(e.name, e.node) for e in self.robots.values()
                    if self.idle(e) and e.state.battery >= TASK_MIN_BATTERY]
            if not idle:
                return
            # Aynı alma istasyonundaki yük henüz alınmadıysa (başka görev oraya gidiyor ya
            # da yüklüyor) bekle: sehpada bir yük var. Bırakma istasyonu paylaşılabilir;
            # dolu sehpanın önünde beklemeyi trafik yönetimi zaten sağlıyor. (Eskiden
            # istasyon paylaşan her görev sırayla veriliyordu, robotlar boşuna bekliyordu.)
            picking = {t.pickup for t in self.book.tasks.values()
                       if t.state in (T.ASSIGNED, T.TO_PICKUP, T.LOADING)}
            if task.pickup in picking:
                continue

            def cost(a, b):
                path = self.graph.shortest_path(a, b)
                return self.graph.path_length(path) if path else None
            name = self.book.choose_robot(task, idle, cost)
            if name is None:
                continue
            entry = self.robots[name]
            if self.send(entry, task.pickup, RouteCommand.ACTION_PICK, task.id, f'Y-{task.id}'):
                entry.hold = False
                task.state = entry.phase = T.TO_PICKUP
                task.robot = name
                task.started = time.time()
                entry.task_id = task.id
                self.get_logger().info(f'{task.id} -> {name} ({task.pickup} -> {task.dropoff})')

    def dispatch_idle(self):
        """Boştaki robotu park yerine, bataryası azalanı şarja gönder."""
        for entry in self.robots.values():
            if (not self.online(entry) or entry.route or entry.task_id or entry.mapping
                    or entry.manual or entry.paused):
                continue
            s = entry.state
            if s.state == RobotState.STATE_CHARGING:
                continue
            node_type = self.graph.nodes.get(entry.node, {}).get('type')
            if s.battery < LOW_BATTERY / 2 and node_type != 'charger':
                entry.hold = False          # kritik batarya operatör yerleşimini ezer
            if entry.hold:
                continue
            if s.battery < LOW_BATTERY and node_type != 'charger':
                spot = self.free_spot(('charger',), near=entry)
                if spot:
                    self.send(entry, spot, RouteCommand.ACTION_CHARGE)
            elif (s.battery < OPPORTUNITY_BATTERY and node_type != 'charger'
                  and not self.book.queued() and s.state == RobotState.STATE_IDLE):
                # Fırsat şarjı: iş yokken yarı yarıya inmiş robot boş üniteye gider. Aynı anda
                # en fazla ünite sayısı kadar; iş gelince 60'ın üstündeyse şarjdan çıkıp alır.
                spot = self.free_spot(('charger',), near=entry)
                if spot:
                    self.send(entry, spot, RouteCommand.ACTION_CHARGE)
            elif node_type not in ('parking', 'charger') and s.state == RobotState.STATE_IDLE:
                spot = self.free_spot(('parking', 'charger'), near=entry)
                if spot:
                    self.send(entry, spot, RouteCommand.ACTION_PARK)

    def resolve_waits(self):
        """
        Bekleme grafı: her robot önündeki düğümü tutan robotu bekliyor olabilir.
          - Döngü (kilitlenme): döngüdeki yüksüz/en az ilerlemiş robot diğerlerinin
            düğümlerinden kaçınan yeni rota alır; rota yoksa sırasını bırakır.
          - Takılı robotun arkasında REPLAN_WAIT s'dir bekleyen robot, varsa başka yoldan.
        """
        now = time.time()
        waits = {}
        for e in self.robots.values():
            if e.route is None or e.state is None or e.state.state != RobotState.STATE_WAITING:
                e.waiting_on, e.waiting_since = '', None
                continue
            other = self.traffic.blocked_by(e.name, list(e.route.nodes), e.route.allowed_index)
            if other is None:
                e.waiting_on, e.waiting_since = '', None
                continue
            if other != e.waiting_on:
                e.waiting_on, e.waiting_since = other, now
            waits[e.name] = other
        for cycle in find_wait_cycles(waits):
            members = [self.robots[n] for n in cycle]
            victim = min(members, key=lambda e: (e.state.loaded, now - (e.waiting_since or now)))
            others = set()
            for m in members:
                if m is not victim:
                    others.update(n for n, r in self.traffic.snapshot().items() if r == m.name)
            self.get_logger().warning(f'kilitlenme: {" -> ".join(cycle)} ; {victim.name} çözüyor')
            if not self.replan(victim, avoid=others, reason='kilitlenme'):
                victim.yield_until = now + YIELD_FOR
        for e in self.robots.values():
            blocker = self.robots.get(e.waiting_on)
            if (blocker and now < blocker.yield_until and e.waiting_since
                    and now - e.waiting_since > REPLAN_WAIT and now - e.replanned_at > 15.0):
                e.replanned_at = now
                self.replan(e, reason=f'{blocker.name} takılı')

    def update_traffic(self):
        self.resolve_waits()
        for entry in self.robots.values():
            self.manual_pubs[entry.name].publish(Bool(data=entry.manual))
            if entry.route is None:
                held = self.parked_nodes(entry)
                self.traffic.release_all(entry.name, keep=held)
                for node in held:
                    self.traffic.hold(entry.name, node)
                continue
            progress = entry.state.progress if (entry.state and entry.state.task_id == entry.route.task_id
                                                and entry.state.path) else 0
            if entry.paused:
                # duraklatıldı: bulunduğu düğümün ötesine izin yok, ayırmaları korunur
                entry.route.allowed_index = min(entry.route.allowed_index, progress)
            elif self.yielding(entry):
                # Hareket edemeyen robot sadece fiziksel olarak durduğu yeri tutar; ileri
                # ayırmalarını bırakır ki arkadakiler bir robot yüzünden kilitlenmesin.
                body = self.body_nodes(entry)
                self.traffic.release_all(entry.name, keep=body)
                for node in body:
                    self.traffic.hold(entry.name, node)
                entry.route.allowed_index = min(entry.route.allowed_index, progress)
            else:
                entry.route.allowed_index = self.traffic.update(entry.name, list(entry.route.nodes),
                                                                progress)
            if entry.name in self.route_pubs:
                self.route_pubs[entry.name].publish(entry.route)

    def yielding(self, entry):
        """
        Robot sırasını bırakmalı mı? Engel ya da hata yüzünden STUCK_AFTER s'dir
        kıpırdamıyorsa YIELD_FOR s boyunca sadece bulunduğu yeri tutuyor. Süre bitince
        sırasını yeniden istiyor; hâlâ takılıysa tekrar bırakıyor.
        """
        s, now = entry.state, time.time()
        stuck = s is not None and (s.state == RobotState.STATE_ERROR or (
            s.state == RobotState.STATE_WAITING and s.message.startswith('engel')))
        if not stuck:
            entry.stuck_since = None
        elif entry.stuck_since is None:
            entry.stuck_since = now
        elif now - entry.stuck_since > STUCK_AFTER and now >= entry.yield_until:
            entry.yield_until = now + YIELD_FOR
            entry.stuck_since = None
            self.get_logger().info(f'{entry.name} hareket edemiyor, sırasını bırakıyor')
        return now < entry.yield_until

    def body_nodes(self, entry):
        """Robotun gövdesinin fiilen kapladığı düğümler (her türden)."""
        s = entry.state
        if s is None or not self.localized(entry):
            return (entry.node,) if entry.node else ()
        near = self.graph.nodes_near(s.x, s.y, BODY_RADIUS, types=tuple(
            {d['type'] for d in self.graph.nodes.values()}))
        return tuple(near) or ((entry.node,) if entry.node else ())

    def parked_nodes(self, entry):
        """
        Rotası olmayan robotun tuttuğu düğümler. Yol ağı üzerindeyse bulunduğu düğüm;
        dışındaysa (manuel bırakılmış, noktaya gönderilmiş) yakınındaki şerit düğümleri,
        ki diğer robotlar ona doğru planlanıp önünde kilitlenmesin.
        """
        s = entry.state
        if s is None:
            return (entry.node,) if entry.node else ()
        if entry.node in self.graph.nodes:
            nx, ny = self.graph.xy(entry.node)
            if math.hypot(s.x - nx, s.y - ny) <= ON_GRAPH:
                return (entry.node,)
        return tuple(self.graph.nodes_near(s.x, s.y, OFF_GRAPH_BLOCK))

    def publish_status(self):
        st = FleetStatus()
        st.stamp = self.get_clock().now().to_msg()
        for entry in self.robots.values():
            s = copy.copy(entry.state) if entry.state else RobotState()
            s.name = entry.name
            s.task_id = entry.task_id
            if not self.online(entry):
                s.state = RobotState.STATE_OFFLINE
                s.message = 'başlatılıyor' if time.time() - entry.added < 60 else 'haberleşme yok'
            elif entry.manual:
                s.state = RobotState.STATE_MANUAL
            elif entry.paused:
                s.state = RobotState.STATE_WAITING
                s.message = 'operatör duraklattı'
            elif entry.mapping:
                s.state = RobotState.STATE_MAPPING
            if not s.current_node:
                s.current_node = entry.node
            st.robots.append(s)
        for t in self.book.recent():
            ft = FleetTask()
            ft.id, ft.pickup, ft.dropoff, ft.state = t.id, t.pickup, t.dropoff, t.state
            ft.robot, ft.priority, ft.message = t.robot, t.priority, t.message
            ft.created = to_time(t.created)
            ft.started = to_time(t.started)
            ft.finished = to_time(t.finished)
            st.tasks.append(ft)
        st.reserved_nodes = [f'{n}:{r}' for n, r in self.traffic.snapshot().items()]
        st.map_file = self.map_file
        st.plan_version = self.plan_version
        self.pub_status.publish(st)
        self.write_snapshot(st)

    def write_snapshot(self, st):
        """
        Filo durumunu ~/.mobile_robot_fleet/status.json'a yaz (2 s'de bir). DDS'e
        bağlanmadan durum görmek için: tail/jq ile ya da sahada bir sorun anını
        kaydetmek için. Yazma atomik (geçici dosya + rename).
        """
        now = time.time()
        if now - getattr(self, '_snap_t', 0.0) < 2.0:
            return
        self._snap_t = now
        snap = {
            'wall': now, 'sim': st.stamp.sec + st.stamp.nanosec * 1e-9,
            'robots': [{'name': r.name, 'state': r.state, 'x': round(r.x, 2), 'y': round(r.y, 2),
                        'yaw': round(math.degrees(r.yaw), 1), 'std': round(r.position_std, 2),
                        'node': r.current_node, 'goal': r.goal_node, 'task': r.task_id,
                        'loaded': r.loaded, 'msg': r.message,
                        'route': list(self.robots[r.name].route.nodes)
                        if r.name in self.robots and self.robots[r.name].route else []}
                       for r in st.robots],
            'tasks': [{'id': t.id, 'pickup': t.pickup, 'dropoff': t.dropoff, 'state': t.state,
                       'robot': t.robot, 'msg': t.message} for t in st.tasks],
            'reserved': list(st.reserved_nodes),
        }
        path = os.path.join(os.path.dirname(self.maps_dir), 'status.json')
        try:
            with open(path + '.tmp', 'w') as f:
                json.dump(snap, f, ensure_ascii=False)
            os.replace(path + '.tmp', path)
        except OSError:
            pass

    # ------------------------------------------------------------ servisler
    def srv_add_task(self, req, res):
        valid = [n for k in STAND_TYPES for n in self.graph.stations(k)]
        if req.pickup not in valid or req.dropoff not in valid or req.pickup == req.dropoff:
            res.ok, res.message = False, f'geçersiz istasyon (geçerli: {", ".join(valid)})'
            return res
        task = self.book.add(req.pickup, req.dropoff, req.priority)
        res.ok, res.task_id, res.message = True, task.id, f'{task.id} sıraya alındı'
        return res

    def srv_cancel_task(self, req, res):
        task = self.book.tasks.get(req.task_id)
        if task is None or not self.book.cancel(req.task_id):
            res.ok, res.message = False, 'iptal edilemez'
            return res
        entry = self.robots.get(task.robot)
        if entry and entry.task_id == task.id:
            entry.task_id = ''
            entry.route = None
        res.ok, res.message = True, f'{task.id} iptal edildi'
        return res

    def srv_add_robot(self, req, res):
        res.ok, res.message = self.add_robot(req.name, req.spawn_node)
        res.name = res.message.split()[0] if res.ok else ''
        return res

    def srv_remove_robot(self, req, res):
        res.ok, res.message = self.remove_robot(req.name)
        return res

    def srv_send_robot(self, req, res):
        entry = self.robots.get(req.robot)
        if entry is None:
            res.ok, res.message = False, 'robot yok'
            return res
        if entry.manual:
            res.ok, res.message = False, f'{req.robot} manuel kontrolde'
            return res
        # Operatörün komutu otomatik görevden önce gelir: robot henüz yüke gidiyorsa
        # görev kuyruğa döner. "İptal et" ile "İstasyona git" arasında yönetici boşa
        # çıkan robota hemen yeni görev verip komutu reddettiriyordu.
        if entry.task_id:
            ok, msg = self.release_for_operator(entry)
            if not ok:
                res.ok, res.message = False, msg
                return res
        entry.hold = True       # operatörün gönderdiği yerde beklesin
        if req.node in ('*charger', '*parking'):
            # operatör "şarja git / parka git" dedi: boştaki yeri yönetici seçiyor
            kind = req.node[1:]
            spot = self.free_spot((kind,), near=entry)
            if spot is None:
                res.ok, res.message = False, f'boş {"şarj" if kind == "charger" else "park"} yeri yok'
                return res
            action = RouteCommand.ACTION_CHARGE if kind == 'charger' else RouteCommand.ACTION_PARK
            res.ok = self.send(entry, spot, action)
            res.message = f'{req.robot} -> {spot}' if res.ok else 'rota bulunamadı'
            return res
        if req.node:
            if req.node not in self.graph.nodes:
                res.ok, res.message = False, f'{req.node} diye bir düğüm yok'
                return res
            res.ok = self.send(entry, req.node, req.action)
            res.message = f'{req.robot} -> {req.node}' if res.ok else 'rota bulunamadı'
        else:
            clearance = self.graph.distance_to_lanes(req.x, req.y)
            if clearance < LANE_CLEARANCE:
                res.ok = False
                res.message = (f'({req.x:.1f}, {req.y:.1f}) şeride çok yakın ({clearance:.1f} m < '
                               f'{LANE_CLEARANCE} m): orada duran robot trafiği kapatır')
                return res
            res.ok = self.send(entry, '', req.action, point=(req.x, req.y, req.yaw))
            res.message = (f'{req.robot} -> ({req.x:.1f}, {req.y:.1f})' if res.ok
                           else 'rota bulunamadı')
        return res

    def srv_set_manual(self, req, res):
        entry = self.robots.get(req.robot)
        if entry is None:
            res.ok, res.message = False, 'robot yok'
            return res
        if req.enable and entry.task_id:
            ok, msg = self.release_for_operator(entry)
            if not ok:
                res.ok, res.message = False, f'{msg}, önce iptal et'
                return res
        entry.manual = req.enable
        entry.hold = True       # manuel bırakıldığı yerde beklesin
        if req.enable:
            entry.route = None
            self.traffic.release_all(entry.name)
        res.ok = True
        res.message = f'{req.robot} manuel kontrol {"açık" if req.enable else "kapalı"}'
        return res

    def srv_mapping(self, req, res):
        entry = self.robots.get(req.robot)
        if entry is None:
            res.ok, res.message = False, 'robot yok'
            return res
        if req.command == 'start':
            res.ok, res.message = self.start_mapping(entry)
        elif req.command == 'save':
            res.ok, res.message = self.save_map(entry, req.map_name or 'fabrika')
        elif req.command == 'stop':
            stop_process(entry.mapping_process)
            entry.mapping_process = None
            entry.mapping = False
            res.ok, res.message = True, 'haritalama durduruldu'
        else:
            res.ok, res.message = False, 'komut: start | save | stop'
        return res

    # ------------------------------------------------------------ haritalama
    def start_mapping(self, entry):
        if entry.mapping:
            return False, f'{entry.name} zaten haritalıyor'
        ok, msg = self.release_for_operator(entry)
        if not ok:
            return False, msg
        entry.mapping_process = subprocess.Popen(
            ['ros2', 'launch', 'mobile_robot_localization', 'mapping.launch.py',
             f'namespace:={entry.name}'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        entry.mapping = True
        self.mapping_poses[entry.name] = {}
        self.create_subscription(Odometry, f'/{entry.name}/odometry/global',
                                 lambda m, n=entry.name: self.mapping_poses[n].__setitem__('global', m), 5)
        self.create_subscription(PoseWithCovarianceStamped, f'/{entry.name}/slam_pose',
                                 lambda m, n=entry.name: self.mapping_poses[n].__setitem__('slam', m), 5)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, f'/{entry.name}/map',
                                 lambda m, n=entry.name: self.mapping_poses[n].__setitem__('grid', m),
                                 latched)
        # Şeritleri, koridoru ve odayı dolaşan tur, sonunda başladığı yere dön. Sehpalı
        # istasyonlara girmiyor: büyük fabrikada 17 sehpaya yanaşmak turu saatlere
        # uzatıyordu; lidar şeritten sehpaları ve rafları zaten görüyor.
        tour = [n for n in MAPPING_TOUR if n in self.graph.nodes] or \
            [n for k in STAND_TYPES for n in self.graph.stations(k)]
        home = entry.node if self.graph.nodes[entry.node]['type'] in ('parking', 'charger') \
            else self.free_spot(('parking',))
        self.send(entry, home, RouteCommand.ACTION_PARK, 'HARITA', via=tour)
        entry.task_id = 'HARITA'
        return True, f'{entry.name} haritalama turuna çıktı'

    def save_map(self, entry, name):
        """
        slam_toolbox haritasını kaydeder. SLAM'in map frame'i robotun açılıştaki
        odom frame'i; fabrika (world) frame'ine dönüşümü aynı anki global EKF pozu
        ile SLAM pozundan hesaplanıp yanına yazılıyor: T_world_slam = T_world_base * T_slam_base⁻¹
        """
        poses = self.mapping_poses.get(entry.name, {})
        if 'global' not in poses or 'slam' not in poses:
            return False, 'SLAM pozu henüz yok'
        base = os.path.join(self.maps_dir, name)
        # Haritayı doğrudan robotun /<robot>/map konusundan yazıyorum: slam_toolbox'ın
        # kayıt servisi haritayı /map'te arıyor, filoda ad alanlı haritayı bulamıyordu.
        grid = poses.get('grid')
        if grid is None:
            return False, 'SLAM haritası henüz gelmedi'
        write_map(base, grid)
        g = poses['global'].pose.pose
        s = poses['slam'].pose.pose
        tw = (g.position.x, g.position.y, quat_yaw(g.orientation))
        ts = (s.position.x, s.position.y, quat_yaw(s.orientation))
        dyaw = tw[2] - ts[2]
        c, sn = math.cos(dyaw), math.sin(dyaw)
        tx = tw[0] - (c * ts[0] - sn * ts[1])
        ty = tw[1] - (sn * ts[0] + c * ts[1])
        with open(base + '.json', 'w') as f:
            json.dump({'map_yaml': base + '.yaml', 'world_from_map': {'x': tx, 'y': ty, 'yaw': dyaw},
                       'robot': entry.name, 'saved': time.time()}, f, indent=1)
        self.map_file = base + '.json'
        return True, f'harita kaydedildi: {base}.pgm'

    def destroy_node(self):
        procs = [p for e in self.robots.values() for p in (e.mapping_process, e.process)]
        stop_processes(procs)
        super().destroy_node()


def write_map(base, grid):
    """OccupancyGrid'i map_server biçiminde (base.pgm + base.yaml) yazar."""
    import numpy as np
    w, h = grid.info.width, grid.info.height
    data = np.asarray(grid.data, dtype=np.int16).reshape(h, w)
    img = np.full((h, w), 205, dtype=np.uint8)          # bilinmiyor: gri
    img[(data >= 0) & (data < 25)] = 254                 # boş
    img[data >= 65] = 0                                  # dolu
    img = img[::-1]                                      # PGM üstten başlar
    with open(base + '.pgm', 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode())
        f.write(img.tobytes())
    o = grid.info.origin.position
    with open(base + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(base)}.pgm\nmode: trinary\n'
                f'resolution: {grid.info.resolution}\norigin: [{o.x}, {o.y}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')


def stop_process(proc):
    stop_processes([proc])


def stop_processes(procs, timeout=12.0):
    """
    Alt süreç gruplarını kapatır: hepsine aynı anda Ctrl+C, toplu bekleme, kalanı
    zorla. Robot yığınları ayrı oturumda başladığı için (start_new_session) launch
    kapanınca kendiliğinden ölmüyorlar; tek tek beklerken yönetici öldürülüyor ve
    robotlar sahipsiz kalıp sonraki simülasyona karışıyordu.
    """
    alive = [p for p in procs if p is not None and p.poll() is None]
    for p in alive:
        try:
            os.killpg(p.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    deadline = time.time() + timeout
    for p in alive:
        try:
            p.wait(timeout=max(0.1, deadline - time.time()))
        except subprocess.TimeoutExpired:
            pass
    for p in alive:
        if p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def to_time(t):
    sec = int(t)
    return Time(sec=sec, nanosec=int((t - sec) * 1e9))


def main():
    rclpy.init()
    node = FleetManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
