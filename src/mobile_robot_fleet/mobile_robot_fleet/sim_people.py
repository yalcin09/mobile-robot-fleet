#!/usr/bin/env python3
"""
Simde sahada yürüyen işçiler ve şeride düşen engeller (sadece simülasyon).

İşçiler kinematik modeller: güzergahlarında yürüyor, uçlarda bekliyor. Önlerinde
(yürüme yönünde) bir robot yakınsa duruyorlar; gerçek sahada da insanlar robotun
önüne atlamaz, ama robotun asıl görevi onları görüp durmak. Robotlar insanları
lidarda engel olarak görüyor (ayrı bir "insan" bilgisi yok), emniyet alanıyla
duruyor; insan hareket ettiği için etrafından dolaşmaya kalkmıyor, bekliyor.

Engeller (düşen palet) belirli bir sim zamanında şeride konuyor: robotlar sabit
engelin etrafından dolaşıp şeride dönüyor.

Arayüz için konumlar /sim/people ve /sim/obstacles (PoseArray, map) yayınlanıyor.

Yalçın OLGAÇ
"""

import math
import os
import random

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseArray
from mobile_robot_interfaces.msg import FleetStatus
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Entity, EntityFactory
from ros_gz_interfaces.srv import DeleteEntity, SetEntityPose, SpawnEntity

# Yelekli, baretli işçi: bacaklar, gövde (turuncu yelek), kollar, kafa, sarı baret.
# Lidar yüksekliğinde (~0.3 m) iki bacak görünüyor, gerçek insan gibi.
PERSON_SDF = """<?xml version="1.0"?>
<sdf version="1.9"><model name="{name}"><static>true</static><link name="link">
  <visual name="leg_l"><pose>0 0.11 0.42 0 0 0</pose><geometry><cylinder><radius>0.075</radius><length>0.84</length></cylinder></geometry>
    <material><diffuse>0.15 0.18 0.3 1</diffuse><ambient>0.15 0.18 0.3 1</ambient></material></visual>
  <visual name="leg_r"><pose>0 -0.11 0.42 0 0 0</pose><geometry><cylinder><radius>0.075</radius><length>0.84</length></cylinder></geometry>
    <material><diffuse>0.15 0.18 0.3 1</diffuse><ambient>0.15 0.18 0.3 1</ambient></material></visual>
  <visual name="torso"><pose>0 0 1.12 0 0 0</pose><geometry><box><size>0.26 0.44 0.58</size></box></geometry>
    <material><diffuse>1 0.45 0.05 1</diffuse><ambient>1 0.45 0.05 1</ambient></material></visual>
  <visual name="stripe"><pose>0 0 1.05 0 0 0</pose><geometry><box><size>0.27 0.45 0.05</size></box></geometry>
    <material><diffuse>0.9 0.9 0.9 1</diffuse><ambient>0.9 0.9 0.9 1</ambient></material></visual>
  <visual name="arm_l"><pose>0 0.27 1.1 0 0 0</pose><geometry><cylinder><radius>0.05</radius><length>0.56</length></cylinder></geometry>
    <material><diffuse>1 0.45 0.05 1</diffuse><ambient>1 0.45 0.05 1</ambient></material></visual>
  <visual name="arm_r"><pose>0 -0.27 1.1 0 0 0</pose><geometry><cylinder><radius>0.05</radius><length>0.56</length></cylinder></geometry>
    <material><diffuse>1 0.45 0.05 1</diffuse><ambient>1 0.45 0.05 1</ambient></material></visual>
  <visual name="head"><pose>0 0 1.55 0 0 0</pose><geometry><sphere><radius>0.11</radius></sphere></geometry>
    <material><diffuse>0.85 0.65 0.5 1</diffuse><ambient>0.85 0.65 0.5 1</ambient></material></visual>
  <visual name="helmet"><pose>0 0 1.63 0 0 0</pose><geometry><cylinder><radius>0.13</radius><length>0.08</length></cylinder></geometry>
    <material><diffuse>1 0.85 0 1</diffuse><ambient>1 0.85 0 1</ambient></material></visual>
</link></model></sdf>"""

OBSTACLE_SDF = """<?xml version="1.0"?>
<sdf version="1.9"><model name="{name}"><static>true</static><link name="link">
  <collision name="c"><pose>0 0 {hz} 0 0 0</pose><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
  <visual name="pallet"><pose>0 0 0.07 0 0 0</pose><geometry><box><size>{sx} {sy} 0.14</size></box></geometry>
    <material><diffuse>0.55 0.4 0.25 1</diffuse><ambient>0.55 0.4 0.25 1</ambient></material></visual>
  <visual name="load"><pose>0 0 {lz} 0 0.0 0.12</pose><geometry><box><size>{bx} {by} {bz}</size></box></geometry>
    <material><diffuse>0.7 0.55 0.35 1</diffuse><ambient>0.7 0.55 0.35 1</ambient></material></visual>
</link></model></sdf>"""

UPDATE = 0.15               # s, konum güncelleme periyodu (sim); 14 işçi Gazebo'ya yük
YIELD_DIST = 2.0            # m, yürüme yönünde bu mesafede robot varsa işçi bekler
YIELD_MAX = 4.0             # s, işçi robotu en fazla bu kadar bekler, sonra yürür


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Walker:
    """Güzergahında gidip gelen tek işçi."""

    def __init__(self, cfg):
        self.name = cfg['name']
        self.path = [tuple(map(float, p)) for p in cfg['path']]
        self.speed = float(cfg.get('speed', 1.0))
        self.pause = cfg.get('pause', [5, 10])
        self.i = 0                  # şu an bulunduğu nokta
        self.step = 1               # yön (+1 ileri, -1 geri)
        self.x, self.y = self.path[0]
        self.yaw = 0.0
        self.wait_until = 0.0
        self.yield_since = None
        self.spawned = False

    def target(self):
        j = self.i + self.step
        if not 0 <= j < len(self.path):
            self.step = -self.step
            j = self.i + self.step
        return j

    def update(self, now, dt, robots):
        if now < self.wait_until:
            return
        j = self.target()
        tx, ty = self.path[j]
        dx, dy = tx - self.x, ty - self.y
        d = math.hypot(dx, dy)
        heading = math.atan2(dy, dx)
        # Yürüme yönünde robot varsa dur. Ama en fazla YIELD_MAX s: robot da insanı görüp
        # durduğu için ikisi karşılıklı sonsuza kadar bekleyebilirdi; insan önceliklidir.
        ahead = False
        for rx, ry in robots:
            ax, ay = rx - self.x, ry - self.y
            along = ax * math.cos(heading) + ay * math.sin(heading)
            side = -ax * math.sin(heading) + ay * math.cos(heading)
            if 0.0 < along < YIELD_DIST and abs(side) < 1.0:
                ahead = True
        if ahead:
            self.yield_since = self.yield_since or now
            if now - self.yield_since < YIELD_MAX:
                return
        else:
            self.yield_since = None
        self.yaw = heading
        if d <= self.speed * dt:
            self.x, self.y, self.i = tx, ty, j
            if j in (0, len(self.path) - 1):
                self.wait_until = now + random.uniform(*self.pause)
            return
        self.x += self.speed * dt * dx / d
        self.y += self.speed * dt * dy / d


class Wanderer(Walker):
    """
    Yürüyüş ağında rastgele dolaşan işçi: kavşakta geldiği yöne dönmemeye çalışarak
    rastgele komşu seçiyor, ara sıra duruyor (telefon, sohbet, iş).
    """

    def __init__(self, name, net, start, speed, pause_prob, pause):
        self.net = net
        self.node = start
        self.prev = None
        super().__init__({'name': name, 'path': [net['nodes'][start]] * 2, 'speed': speed,
                          'pause': pause})
        self.pause_prob = pause_prob
        self.pick_next()

    def pick_next(self):
        options = [n for n in self.net['adj'][self.node] if n != self.prev] or self.net['adj'][self.node]
        nxt = random.choice(options)
        self.path = [tuple(self.net['nodes'][self.node]), tuple(self.net['nodes'][nxt])]
        self.prev, self.node = self.node, nxt
        self.i, self.step = 0, 1

    def update(self, now, dt, robots):
        if now < self.wait_until:
            return
        super().update(now, dt, robots)
        if self.i == 1:                              # bir sonraki kavşağa vardı
            if random.random() < self.pause_prob:
                self.wait_until = now + random.uniform(*self.pause)
            else:
                self.wait_until = 0.0
            self.pick_next()


class SimPeople(Node):

    def __init__(self):
        super().__init__('sim_people')
        world = self.declare_parameter('world', 'factory').value
        cfg_file = self.declare_parameter('people_file', os.path.join(
            get_package_share_directory('mobile_robot_fleet'), 'config', 'factory_people.yaml')).value
        random.seed(self.declare_parameter('seed', 7).value)
        self.spawn_delay = self.declare_parameter('spawn_delay', 25.0).value    # s (sim)
        with open(cfg_file) as f:
            cfg = yaml.safe_load(f) or {}
        self.walkers = [Walker(p) for p in cfg.get('people', [])]
        self.walkers += self.make_wanderers(cfg)
        self.obstacles = list(cfg.get('obstacles', []))
        self.obstacle_state = {o['name']: 'waiting' for o in self.obstacles}

        self.cli_create = self.create_client(SpawnEntity, f'/world/{world}/create')
        self.cli_pose = self.create_client(SetEntityPose, f'/world/{world}/set_pose')
        self.cli_remove = self.create_client(DeleteEntity, f'/world/{world}/remove')
        self.pub_people = self.create_publisher(PoseArray, '/sim/people', 5)
        self.pub_obst = self.create_publisher(PoseArray, '/sim/obstacles', 5)

        self.robot_pose = {}
        self.subs = {}
        self.create_subscription(FleetStatus, '/fleet/status', self.on_status, 10)
        self.t0 = None
        self.last = None
        self.create_timer(UPDATE, self.update)
        self.get_logger().info(f'{len(self.walkers)} işçi, {len(self.obstacles)} engel')

    @staticmethod
    def make_wanderers(cfg):
        net_cfg, w = cfg.get('walkways'), cfg.get('wanderers')
        if not net_cfg or not w:
            return []
        adj = {n: [] for n in net_cfg['nodes']}
        for a, b in net_cfg['edges']:
            adj[a].append(b)
            adj[b].append(a)
        net = {'nodes': net_cfg['nodes'], 'adj': adj}
        starts = random.sample(sorted(adj), min(w.get('count', 0), len(adj)))
        return [Wanderer(f'isci_{k + 1}', net, start, random.uniform(*w.get('speed', [0.8, 1.3])),
                         w.get('pause_prob', 0.3), w.get('pause', [2, 10]))
                for k, start in enumerate(starts)]

    def on_status(self, msg):
        for r in msg.robots:
            if r.name not in self.subs:
                self.subs[r.name] = self.create_subscription(
                    Odometry, f'/{r.name}/ground_truth_odom',
                    lambda m, n=r.name: self.robot_pose.__setitem__(
                        n, (m.pose.pose.position.x, m.pose.pose.position.y)),
                    qos_profile_sensor_data)

    @staticmethod
    def pose_msg(x, y, z, yaw):
        p = Pose()
        p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
        p.orientation.z, p.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        return p

    def spawn(self, name, sdf, x, y, yaw, on_done=None):
        """Modeli ekle; on_done(başarılı) ile sonucu bildir (istek kaybolabiliyor)."""
        req = SpawnEntity.Request()
        req.entity_factory = EntityFactory(name=name, sdf=sdf)
        req.entity_factory.pose = self.pose_msg(x, y, 0.0, yaw)
        fut = self.cli_create.call_async(req)
        if on_done is not None:
            fut.add_done_callback(lambda f: on_done(f.result() is not None and f.result().success))

    def update(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0 or not self.cli_create.service_is_ready():
            return
        if self.t0 is None:
            self.t0, self.last = now, now
        # Gazebo penceresi büyük dünyayı yüklerken eklenen modeller pencereye düşmüyor;
        # işçileri robotlar gibi biraz sonra ekle
        if now - self.t0 < self.spawn_delay:
            self.last = now
            return
        dt = min(0.5, now - self.last)
        self.last = now
        robots = list(self.robot_pose.values())
        people = PoseArray()
        people.header.frame_id = 'map'
        people.header.stamp = self.get_clock().now().to_msg()
        for w in self.walkers:
            if w.spawned != 'ok':
                # Eklenene kadar dene: tek istek bazen kayboluyor (14 işçiden 2'si hiç
                # eklenmemişti, Gazebo her konum güncellemesinde hata basıyordu)
                if w.spawned is False or (isinstance(w.spawned, float) and now - w.spawned > 5.0):
                    w.spawned = now
                    self.spawn(w.name, PERSON_SDF.format(name=w.name), w.x, w.y, w.yaw,
                               lambda ok, w=w: setattr(w, 'spawned', 'ok' if ok else False))
                continue
            w.update(now, dt, robots)
            req = SetEntityPose.Request()
            req.entity = Entity(name=w.name, type=Entity.MODEL)
            req.pose = self.pose_msg(w.x, w.y, 0.0, w.yaw)
            self.cli_pose.call_async(req)
            people.poses.append(self.pose_msg(w.x, w.y, 0.0, w.yaw))
        self.pub_people.publish(people)
        self.update_obstacles(now - self.t0)

    def update_obstacles(self, elapsed):
        out = PoseArray()
        out.header.frame_id = 'map'
        out.header.stamp = self.get_clock().now().to_msg()
        for o in self.obstacles:
            st = self.obstacle_state[o['name']]
            sx, sy, sz = o.get('size', [1.0, 1.2, 0.7])
            if st == 'waiting' and elapsed >= o.get('appear', 0):
                sdf = OBSTACLE_SDF.format(name=o['name'], sx=sx, sy=sy, sz=sz, hz=sz / 2,
                                          lz=0.14 + (sz - 0.14) / 2, bx=sx * 0.8, by=sy * 0.75,
                                          bz=sz - 0.14)
                self.spawn(o['name'], sdf, o['x'], o['y'], o.get('yaw', 0.3))
                self.obstacle_state[o['name']] = 'placed'
                self.get_logger().info(f"engel konuldu: {o['name']} ({o['x']}, {o['y']})")
            elif st == 'placed' and o.get('duration', 0) > 0 and \
                    elapsed >= o.get('appear', 0) + o['duration']:
                req = DeleteEntity.Request()
                req.entity = Entity(name=o['name'], type=Entity.MODEL)
                self.cli_remove.call_async(req)
                self.obstacle_state[o['name']] = 'removed'
            if self.obstacle_state[o['name']] == 'placed':
                p = self.pose_msg(o['x'], o['y'], 0.0, o.get('yaw', 0.3))
                out.poses.append(p)
        self.pub_obst.publish(out)


def main():
    rclpy.init()
    node = SimPeople()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
