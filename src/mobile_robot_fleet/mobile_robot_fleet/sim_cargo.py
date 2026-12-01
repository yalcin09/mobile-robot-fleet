#!/usr/bin/env python3
"""
Simde yüklerin fiziksel olarak alınıp bırakılması (sadece simülasyon).

Yük (palet + koli) istasyondaki sehpanın raylarında duruyor. Robot sehpanın
altına girip tepsiyi kaldırınca yük tepsiyle birlikte yükseliyor, robot onu
taşıyor; bırakma sehpasında tepsi inince yük raylara oturuyor. Her aşama
Gazebo'da görünüyor, yük hiçbir yere ışınlanmıyor.

Yük çarpışmasız bir görsel model; konumunu robotun gerçek pozu (ground truth)
ve gerçek tepsi eklemi (joint_states) belirliyor. Fizikle tepsi üstünde taşımak
kayma/sekme yüzünden kararsız oluyordu, bu yöntem hem kararlı hem birebir görünür.

Yükün yaşam döngüsü:
  sehpada (pickup)  -> robot altında + tepsi kalkıyor -> robotta -> bırakma sehpasında
  tepsi inince      -> sehpada (dropoff) -> bir süre sonra kaldırılıyor (hat tüketti)

Yalçın OLGAÇ
"""

import json
import math
import os
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from mobile_robot_interfaces.msg import FleetStatus, FleetTask
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Entity, EntityFactory
from ros_gz_interfaces.srv import DeleteEntity, SetEntityPose, SpawnEntity
from mobile_robot_interfaces.srv import EditPlan
import yaml

from mobile_robot_fleet.graph import STAND_TYPES
from sensor_msgs.msg import JointState

# Palet uzun ekseni robota dik: sehpanın iki rayına (±0.6 m) birden oturuyor
CARGO_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <visual name="pallet">
        <pose>0 0 0.06 0 0 0</pose>
        <geometry><box><size>1.0 1.36 0.12</size></box></geometry>
        <material><diffuse>0.55 0.4 0.25 1</diffuse><ambient>0.55 0.4 0.25 1</ambient></material>
      </visual>
      <visual name="box">
        <pose>0 0 0.36 0 0 0</pose>
        <geometry><box><size>0.8 0.9 0.48</size></box></geometry>
        <material><diffuse>1 1 1 1</diffuse><pbr><metal>
          <albedo_map>model://factory_textures/materials/textures/carton_1.png</albedo_map>
        </metal></pbr></material>
      </visual>
    </link>
  </model>
</sdf>"""

# Sehpa (fabrika üreticisiyle aynı ölçüler): editörde sonradan eklenen sehpalı istasyon
# için simde kuruluyor. Marker panosu yok; robot sehpaya ayaklarına göre hizalanıyor.
STAND_LEN, STAND_RAIL_Y, STAND_RAIL_TOP, STAND_RAIL_W, STAND_RAIL_T = 1.7, 0.6, 0.56, 0.08, 0.03


def stand_sdf(name):
    leg_h = STAND_RAIL_TOP - STAND_RAIL_T
    parts = []
    k = 0
    for dx in (-STAND_LEN / 2 + 0.04, STAND_LEN / 2 - 0.04):
        for dy in (-STAND_RAIL_Y, STAND_RAIL_Y):
            k += 1
            geo = '<geometry><box><size>0.06 0.06 %.3f</size></box></geometry>' % leg_h
            pose = '<pose>%.3f %.3f %.3f 0 0 0</pose>' % (dx, dy, leg_h / 2)
            parts.append(f'<collision name="c{k}">{pose}{geo}</collision><visual name="v{k}">{pose}{geo}'
                         '<material><diffuse>0.25 0.25 0.28 1</diffuse></material></visual>')
    for dy in (-STAND_RAIL_Y, STAND_RAIL_Y):
        k += 1
        geo = '<geometry><box><size>%.3f %.3f %.3f</size></box></geometry>' % (
            STAND_LEN, STAND_RAIL_W, STAND_RAIL_T)
        pose = '<pose>0 %.3f %.3f 0 0 0</pose>' % (dy, STAND_RAIL_TOP - STAND_RAIL_T / 2)
        parts.append(f'<collision name="c{k}">{pose}{geo}</collision><visual name="v{k}">{pose}{geo}'
                     '<material><diffuse>0.95 0.6 0.1 1</diffuse></material></visual>')
    return (f'<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><static>true</static>'
            f'<link name="link">{"".join(parts)}</link></model></sdf>')


TRAY_TOP_LOWERED = 0.508    # tepsi üst yüzeyi, tepsi aşağıdayken (zemin + base + gövde)
UNDER_STAND = 0.25          # m, robot merkezi sehpa merkezine bu kadar yakınsa altında
TRAY_UP = 0.01              # m, bundan fazla kalkıksa tepsi "kalkık"
REMOVE_AFTER = 30.0         # s, bırakılan yük bu süre sonra kaldırılır


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Cargo:
    """Tek bir yükün durumu."""

    def __init__(self, name, station, pose):
        self.name = name
        self.task = ''              # bu yükü taşıyan görev
        self.robot = ''             # yükü taşıyan robot (görevsiz taşımada da)
        self.where = station        # istasyon adı ya da 'robot'
        self.pose = pose            # (x, y, z, yaw)
        self.dropped_at = None
        self.picked_at = None       # alındığı sehpa (çıkana kadar oraya bırakılmaz)


class SimCargo(Node):

    def __init__(self):
        super().__init__('sim_cargo')
        world = self.declare_parameter('world', 'factory').value
        layout_file = self.declare_parameter('layout_file', os.path.join(
            get_package_share_directory('mobile_robot_fleet'), 'config', 'factory_layout.json')).value
        with open(layout_file) as f:
            layout = json.load(f)
        self.stands = {s['name']: (s['load_pose'], s['yaw']) for s in layout['stations']
                       if 'load_pose' in s}

        self.cli_create = self.create_client(SpawnEntity, f'/world/{world}/create')
        self.cli_pose = self.create_client(SetEntityPose, f'/world/{world}/set_pose')
        self.cli_remove = self.create_client(DeleteEntity, f'/world/{world}/remove')

        self.cargo = {}             # yük adı -> Cargo
        self.counter = 0
        self.robot_pose = {}        # robot -> (x, y, yaw) gerçek poz
        self.tray = {}              # robot -> tepsi konumu (m)
        self.subs = {}
        self.tasks = {}
        self.plan_version = None
        self.cli_plan = self.create_client(EditPlan, '/fleet/edit_plan')
        self.create_subscription(FleetStatus, '/fleet/status', self.on_status, 10)
        self.create_timer(0.05, self.update)
        self.create_timer(5.0, self.cleanup)

    # Gazebo servisleri
    def spawn(self, c):
        x, y, z, yaw = c.pose
        req = SpawnEntity.Request()
        req.entity_factory = EntityFactory(name=c.name, sdf=CARGO_SDF.format(name=c.name))
        req.entity_factory.pose = self.pose_msg(x, y, z, yaw)
        self.cli_create.call_async(req)

    def move(self, c, x, y, z, yaw):
        if all(abs(a - b) < 0.003 for a, b in zip((x, y, z, yaw), c.pose)):
            return
        c.pose = (x, y, z, yaw)
        req = SetEntityPose.Request()
        req.entity = Entity(name=c.name, type=Entity.MODEL)
        req.pose = self.pose_msg(x, y, z, yaw)
        self.cli_pose.call_async(req)

    def remove(self, c):
        req = DeleteEntity.Request()
        req.entity = Entity(name=c.name, type=Entity.MODEL)
        self.cli_remove.call_async(req)

    @staticmethod
    def pose_msg(x, y, z, yaw):
        p = Pose()
        p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
        p.orientation.z, p.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        return p

    # Girdiler
    def watch_robot(self, name):
        """Robotun gerçek pozunu ve tepsi eklemini dinlemeye başla."""
        if name in self.subs:
            return
        self.subs[name] = (
            self.create_subscription(Odometry, f'/{name}/ground_truth_odom',
                                     lambda m, n=name: self.on_gt(n, m), qos_profile_sensor_data),
            self.create_subscription(JointState, f'/{name}/joint_states',
                                     lambda m, n=name: self.on_joints(n, m), qos_profile_sensor_data))

    def on_gt(self, name, msg):
        p = msg.pose.pose
        self.robot_pose[name] = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_joints(self, name, msg):
        if 'trayJoint' in msg.name:
            i = msg.name.index('trayJoint')
            if i < len(msg.position):
                self.tray[name] = msg.position[i]

    def on_status(self, msg):
        for r in msg.robots:
            self.watch_robot(r.name)
        if msg.plan_version != self.plan_version and self.cli_plan.service_is_ready():
            self.plan_version = msg.plan_version
            fut = self.cli_plan.call_async(EditPlan.Request(command='get'))
            fut.add_done_callback(lambda f: f.result() and self.sync_stands(f.result().plan_yaml))
        self.tasks = {t.id: t for t in msg.tasks}
        assigned = {c.task for c in self.cargo.values() if c.task}
        for t in msg.tasks:
            if t.id not in assigned and t.state in (
                    FleetTask.QUEUED, FleetTask.ASSIGNED, FleetTask.TO_PICKUP) \
                    and t.pickup in self.stands:
                self.attach_task(t)
            elif t.id in assigned and t.state in (FleetTask.FAILED, FleetTask.CANCELED):
                c = next(c for c in self.cargo.values() if c.task == t.id)
                if c.where == 'robot':
                    c.task = ''             # görev iptal ama yük robotun üstünde: robotla gider
                else:
                    self.remove(self.cargo.pop(c.name))

    def sync_stands(self, plan_yaml):
        """Planda olup dünyada sehpası olmayan sehpalı istasyonlar için sehpa kur."""
        nodes = (yaml.safe_load(plan_yaml) or {}).get('nodes', {})
        for name, d in nodes.items():
            if d.get('type') not in STAND_TYPES or name in self.stands:
                continue
            yaw = float(d.get('yaw', 0.0))
            req = SpawnEntity.Request()
            req.entity_factory = EntityFactory(name=f'stand_{name.lower()}', sdf=stand_sdf(name))
            req.entity_factory.pose = self.pose_msg(d['x'], d['y'], 0.0, yaw)
            self.cli_create.call_async(req)
            self.stands[name] = ([float(d['x']), float(d['y']), STAND_RAIL_TOP], yaw)
            self.get_logger().info(f'yeni istasyon sehpası kuruldu: {name} ({d["x"]}, {d["y"]})')

    def attach_task(self, t):
        """
        Görevi bir yüke bağla. Alma sehpasında daha önce bırakılmış sahipsiz yük varsa
        o devralınıyor (istasyon envanteri), yoksa sehpaya yeni yük konuyor.
        """
        for c in self.cargo.values():
            if c.where == t.pickup and not c.task:
                c.task = t.id
                c.dropped_at = None
                return
        self.counter += 1
        (x, y, z), yaw = self.stands[t.pickup]
        c = Cargo(f'yuk_{self.counter}', t.pickup, (x, y, z, yaw))
        c.task = t.id
        self.cargo[c.name] = c
        self.spawn(c)

    # Durum makinesi
    def under(self, robot, station):
        """Robot bu istasyonun sehpasının altında mı?"""
        pose = self.robot_pose.get(robot)
        if pose is None or station not in self.stands:
            return False
        (sx, sy, _), _ = self.stands[station]
        return math.hypot(pose[0] - sx, pose[1] - sy) < UNDER_STAND

    def stand_under(self, robot):
        """Robotun altında bulunduğu sehpalı istasyon (yoksa None)."""
        return next((st for st in self.stands if self.under(robot, st)), None)

    def update(self):
        """
        Yükün durumu: sehpada, robotta. Görevli taşımada da elle "yük al / yük bırak"
        ile de çalışıyor: herhangi bir sehpanın altında tepsi kalkınca o sehpadaki
        yük robota geçiyor, herhangi bir sehpanın altında tepsi inince yük oraya kalıyor.
        """
        for c in self.cargo.values():
            t = self.tasks.get(c.task)
            if c.where != 'robot':
                # sehpadaki yük: altına girip tepsiyi kaldıran robot alır
                lifter = next((r for r in self.robot_pose
                               if self.under(r, c.where) and self.tray.get(r, 0.0) > TRAY_UP), None)
                if lifter is not None and (t is None or not t.robot or t.robot == lifter):
                    # aldığı sehpaya, oradan çıkmadan geri bırakmasın (tepsi titreşimi)
                    c.picked_at = c.where
                    c.where, c.robot = 'robot', lifter
                continue
            robot = c.robot or (t.robot if t is not None else '')
            if robot not in self.robot_pose:
                continue
            tray = self.tray.get(robot, 0.0)
            stand = self.stand_under(robot)
            if stand is not None and tray < TRAY_UP and stand != c.picked_at:
                (sx, sy, sz), _ = self.stands[stand]
                x, y, yaw = self.robot_pose[robot]
                self.move(c, x, y, sz, yaw)   # tepsi indi, yük raylarda
                c.where, c.robot = stand, ''
                c.dropped_at = time.time()
                c.task = ''                   # artık bu istasyonun envanterinde
                continue
            if stand is None:
                c.picked_at = None            # sehpadan çıktı: bir sonraki sehpada bırakılabilir
            x, y, yaw = self.robot_pose[robot]
            # sehpanın altındayken yük raydan aşağı inemez
            rail = self.stands[stand][0][2] if stand is not None else 0.0
            self.move(c, x, y, max(rail, TRAY_TOP_LOWERED + tray), yaw)

    def cleanup(self):
        now = time.time()
        for name in [n for n, c in self.cargo.items()
                     if c.dropped_at and not c.task and now - c.dropped_at > REMOVE_AFTER]:
            self.remove(self.cargo.pop(name))


def main():
    rclpy.init()
    node = SimCargo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
