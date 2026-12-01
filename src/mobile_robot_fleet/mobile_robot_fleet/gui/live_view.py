"""
Canlı algı katmanı: robotların lidar taramaları ve gördükleri nesneler.

Arayüz sahadaki insanları ve engelleri robotların sensörlerinden çiziyor
(perception.py). Lidar noktaları seçili robot için ya da bütün filo için
gösterilebiliyor. "Sim gerçeği" sadece hata ayıklama: simülasyonun bildiği
gerçek insan konumları (gerçek sistemde böyle bir bilgi yok).

Yalçın OLGAÇ
"""

import time

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QBrush, QColor, QPainterPath, QPen
from PyQt5.QtWidgets import (QGraphicsEllipseItem, QGraphicsPathItem, QGraphicsRectItem,
                             QGraphicsSimpleTextItem)

from mobile_robot_fleet.perception import Tracker, scan_to_map

S = 100.0
ROBOT_COLORS = ['#5dade2', '#58d68d', '#f5b041', '#af7ac5', '#ec7063', '#48c9b0', '#f4d03f',
                '#eb984e', '#85c1e9', '#d7bde2']


def sp(x, y):
    return QPointF(x * S, -y * S)


class LiveLayer:
    """Lidar noktaları + algılanan nesneler (+ isteğe bağlı sim gerçeği)."""

    def __init__(self, scene):
        self.scene = scene
        self.tracker = Tracker()
        self.scan_mode = 'secili'           # kapali | secili | hepsi
        self.raw = False                    # ham lidar görünümü (geçici, karşılaştırma için)
        self.show_truth = False
        self.scan_item = QGraphicsPathItem()
        self.scan_item.setZValue(22)
        scene.addItem(self.scan_item)
        self.items = []
        self.truth_items = []
        self.colors = {}

    def color(self, robot):
        if robot not in self.colors:
            self.colors[robot] = QColor(ROBOT_COLORS[len(self.colors) % len(ROBOT_COLORS)])
        return self.colors[robot]

    def update(self, status, scans, detections, selected):
        """
        status: FleetStatus, scans: robot -> LaserScan (sadece çizim için, poz durum
        mesajından), detections: robot -> {tür: [(x, y, boyut)]} robotların kendi
        algısı (harita çerçevesinde).
        """
        now = time.time()
        for name, by_kind in detections.items():
            dets = [(k, x, y, sz, sz) for k, items in by_kind.items() for x, y, sz in items]
            self.tracker.update(now, dets, name)
        poses = {r.name: (r.x, r.y, r.yaw) for r in status.robots if r.position_std > 0.0}
        path = QPainterPath()
        for name, scan in scans.items():
            pose = poses.get(name)
            if pose is None:
                continue
            if self.raw or self.scan_mode == 'hepsi' or (self.scan_mode == 'secili' and name == selected):
                pts = scan_to_map(scan.ranges, scan.angle_min, scan.angle_increment, pose)
                for x, y in pts[::2]:
                    path.addEllipse(sp(x, y), 3.5, 3.5)
        self.scan_item.setPath(path)
        if self.raw:
            c = QColor('#2ecc71')
        else:
            c = self.color(selected) if self.scan_mode == 'secili' and selected else QColor('#e74c3c')
        c.setAlpha(230 if self.raw else 200)
        self.scan_item.setBrush(QBrush(c))
        self.scan_item.setPen(QPen(Qt.NoPen))
        self.draw_tracks([] if self.raw else self.tracker.alive(now), now)

    def draw_tracks(self, tracks, now):
        for it in self.items:
            self.scene.removeItem(it)
        self.items = []
        for t in tracks:
            ttl = 6.0 if t['kind'] == 'engel' else 1.5
            fade = max(0.25, 1.0 - (now - t['seen']) / ttl)
            if t['kind'] == 'engel':
                item = QGraphicsRectItem(QRectF(-t['sx'] * S / 2, -t['sy'] * S / 2, t['sx'] * S, t['sy'] * S))
                item.setBrush(QBrush(QColor(142, 91, 46, int(200 * fade))))
                item.setPen(QPen(QColor(231, 76, 60, int(255 * fade)), 5, Qt.DashLine))
                label = 'engel'
            else:
                r = 30 if t['kind'] == 'insan' else 24
                item = QGraphicsEllipseItem(-r, -r, 2 * r, 2 * r)
                base = QColor('#ff7f11') if t['kind'] == 'insan' else QColor('#f8c471')
                base.setAlpha(int(230 * fade))
                item.setBrush(QBrush(base))
                item.setPen(QPen(QColor(253, 254, 254, int(255 * fade)), 5))
                label = 'insan' if t['kind'] == 'insan' else 'insan?'
            item.setPos(sp(t['x'], t['y']))
            item.setZValue(26)
            item.setToolTip(f"{label} · gören: {t['by']} · {now - t['seen']:.1f} s önce")
            self.scene.addItem(item)
            self.items.append(item)
            txt = QGraphicsSimpleTextItem(label)
            f = txt.font()
            f.setPixelSize(20)
            f.setBold(True)
            txt.setFont(f)
            txt.setBrush(QBrush(QColor(255, 255, 255, int(230 * fade))))
            txt.setPos(sp(t['x'], t['y']) + QPointF(34, -34))
            txt.setZValue(27)
            self.scene.addItem(txt)
            self.items.append(txt)

    def draw_truth(self, people, obstacles):
        """Simülasyonun bildiği gerçek konumlar (hata ayıklama, varsayılan kapalı)."""
        for it in self.truth_items:
            self.scene.removeItem(it)
        self.truth_items = []
        if not self.show_truth:
            return
        for x, y in list(people) + list(obstacles):
            e = QGraphicsEllipseItem(-14, -14, 28, 28)
            e.setPos(sp(x, y))
            e.setBrush(QBrush(Qt.NoBrush))
            e.setPen(QPen(QColor('#bb8fce'), 4, Qt.DotLine))
            e.setZValue(28)
            e.setToolTip('sim gerçeği')
            self.scene.addItem(e)
            self.truth_items.append(e)
