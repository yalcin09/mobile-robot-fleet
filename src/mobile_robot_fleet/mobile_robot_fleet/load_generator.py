#!/usr/bin/env python3
"""
Otomatik yük üretici: fabrikanın kendi kendine çalışması için.

Her kaynak istasyon (üretim hattı çıkışı, mal kabul, yedek parça rafı) belirli
aralıklarla "yük hazır" diyor ve filo yöneticisine görev açıyor. Boştaki robot
gidip alıyor, akıştaki hedeflerden birine götürüyor. Kaynaktaki yük alınınca
(görev o istasyondan ayrılınca) bir sonraki yük için yeni süre başlıyor.

Akışlar (fabrika mantığı):
  URETIM-n  -> SEVK-*   bitmiş ürün sevkiyata
  KABUL-n   -> DEPO-*   gelen hammadde depoya
  DEPO-n    -> URETIM-* hatlara hammadde besleme (daha seyrek)
  YEDEK-n   -> KALITE-1 odadaki parçalar kalite kontrole
  KALITE-1  -> SEVK-*   kontrolü biten parça sevkiyata

Süreler sim zamanında. Sırada bekleyen görev sayısı robot sayısını geçmiyor;
filo yetişemezse üretim kendiliğinden yavaşlıyor.

Yalçın OLGAÇ
"""

import os
import random

import rclpy
from ament_index_python.packages import get_package_share_directory
from mobile_robot_interfaces.msg import FleetStatus, FleetTask
from mobile_robot_interfaces.srv import AddTask
from rclpy.node import Node

from mobile_robot_fleet.graph import STAND_TYPES, RoadGraph

# kaynak öneki -> (hedef önekleri, ortalama üretim aralığı s)
FLOWS = {
    'URETIM': (('SEVK',), 60.0),
    'KABUL': (('DEPO',), 90.0),
    'DEPO': (('URETIM',), 150.0),
    'YEDEK': (('KALITE',), 120.0),
    'KALITE': (('SEVK',), 120.0),
}

SETTLE = 20.0       # s (sim), filo hazır olduktan sonra ilk yüke kadar
READY_WAIT = 60.0   # s (sim), bütün robotları en fazla bu kadar bekle

ACTIVE = (FleetTask.QUEUED, FleetTask.ASSIGNED, FleetTask.TO_PICKUP, FleetTask.LOADING,
          FleetTask.TO_DROPOFF, FleetTask.UNLOADING)
WAITING = (FleetTask.QUEUED, FleetTask.ASSIGNED, FleetTask.TO_PICKUP, FleetTask.LOADING)


class LoadGenerator(Node):

    def __init__(self):
        super().__init__('load_generator')
        self.enabled = self.declare_parameter('enabled', True).value
        self.scale = self.declare_parameter('interval_scale', 1.0).value
        random.seed(self.declare_parameter('seed', 0).value or None)
        graph_file = self.declare_parameter('graph_file', os.path.join(
            get_package_share_directory('mobile_robot_fleet'), 'config', 'factory_graph.yaml')).value
        graph = RoadGraph.from_yaml(graph_file)
        self.stations = [n for k in STAND_TYPES for n in graph.stations(k)]
        self.cli = self.create_client(AddTask, '/fleet/add_task')
        self.status = None
        self.ready_since = None
        self.first_seen = None
        self.sources = {}           # istasyon -> sıradaki yükün hazır olacağı sim zamanı
        self.pending = set()        # servis cevabı beklenen kaynaklar
        self.create_subscription(FleetStatus, '/fleet/status', self.on_status, 10)
        self.create_timer(1.0, self.step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_status(self, msg):
        self.status = msg
        if not self.sources:
            # ilk yükler dağınık zamanlarda gelsin, hepsi birden değil
            t = self.now()
            for n in self.stations:
                prefix = n.split('-')[0]
                if prefix in FLOWS:
                    self.sources[n] = t + random.uniform(5.0, FLOWS[prefix][1] * self.scale)
            self.get_logger().info(f'{len(self.sources)} kaynak istasyon: '
                                   f'{", ".join(sorted(self.sources))}')

    def occupied(self):
        """
        Üzerinde yük olan ya da yük gelecek sehpalar. Bir sehpada tek yük olabilir:
        alınmayı bekleyen görevin kaynağı ve devam eden görevin hedefi dolu sayılıyor.
        """
        out = set()
        for t in self.status.tasks:
            if t.state in WAITING:
                out.add(t.pickup)
            if t.state in ACTIVE:
                out.add(t.dropoff)
        return out

    def fleet_ready(self):
        """
        Filo hazır mı: bütün robotlar çevrimiçi ve konumunu biliyor. Hazır olduktan sonra
        SETTLE s daha bekleniyor; açılışta yük üretmeye başlayınca robotlar daha
        lokalizasyonu oturmadan yola çıkıyordu.
        """
        rs = self.status.robots
        ready = [r for r in rs if r.state != r.STATE_OFFLINE and r.position_std > 0.0]
        self.first_seen = self.first_seen or self.now()
        # Hepsi hazır ya da en az bir robot hazır ve READY_WAIT s geçti: tek bir robotun
        # açılamaması (bekçi onu yeniden başlatıyor) bütün fabrikayı bekletmesin.
        ok = bool(rs) and (len(ready) == len(rs) or
                           (ready and self.now() - self.first_seen > READY_WAIT))
        if not ok:
            self.ready_since = None
            return False
        if self.ready_since is None:
            self.ready_since = self.now()
            for n in self.sources:
                prefix = n.split('-')[0]
                self.sources[n] = self.ready_since + SETTLE + random.uniform(
                    0.0, FLOWS[prefix][1] * self.scale)
            self.get_logger().info(f'filo hazır, yük üretimi {SETTLE:.0f} s sonra başlıyor')
        return self.now() - self.ready_since >= SETTLE

    def step(self):
        if not self.enabled or self.status is None or not self.fleet_ready():
            return
        robots = sum(r.state != r.STATE_OFFLINE for r in self.status.robots)
        queued = sum(t.state == FleetTask.QUEUED for t in self.status.tasks)
        if robots == 0 or queued >= robots:
            return
        busy = self.occupied()
        t = self.now()
        for src, ready_at in self.sources.items():
            if src in busy or src in self.pending:
                # sehpa dolu (yük bekliyor ya da yük geliyor): sıradaki süre boşalınca başlar
                self.sources[src] = max(ready_at, t + 1.0)
                continue
            if t < ready_at:
                continue
            self.create_task(src)
            return              # saniyede en fazla bir yeni görev

    def create_task(self, src):
        dests_prefix, period = FLOWS[src.split('-')[0]]
        busy = self.occupied()
        dests = [n for n in self.stations if n.split('-')[0] in dests_prefix and n != src]
        free = [n for n in dests if n not in busy]
        if not free:
            return              # tüm hedefler dolu: yük kaynakta bekler, sonra tekrar denenir
        req = AddTask.Request(pickup=src, dropoff=random.choice(free), priority=0)
        self.pending.add(src)
        fut = self.cli.call_async(req)

        def done(f, src=src, period=period):
            self.pending.discard(src)
            res = f.result()
            if res is not None and res.ok:
                self.get_logger().info(f'yük hazır: {req.pickup} -> {req.dropoff} ({res.task_id})')
            # bir sonraki yük: üstel dağılımlı aralık, çok kısa olmasın
            self.sources[src] = self.now() + max(15.0, random.expovariate(1.0 / (period * self.scale)))
        fut.add_done_callback(done)


def main():
    rclpy.init()
    node = LoadGenerator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
