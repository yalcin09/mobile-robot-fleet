"""
Lidar emniyet alanı.

Robotun önünde, gövde genişliğinde bir koridor tanımlıyorum. Koridorda nokta
varsa en yakın mesafeye göre hızı kısıyor ya da duruyor. Endüstriyel emniyet
lidarlarındaki "uyarı alanı / koruma alanı" mantığının yazılım karşılığı.
Gerçek robotta asıl emniyeti sertifikalı lidarın kendi alanları sağlamalı.

Yalçın OLGAÇ
"""

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class SafetyConfig:
    half_width: float = 0.55        # m, gövde yarı genişliği + pay
    front_offset: float = 0.78      # m, base'den gövde önüne
    rear_offset: float = 0.78       # m, base'den gövde arkasına
    stop_distance: float = 0.35     # m, gövde önünden itibaren koruma alanı
    slow_distance: float = 1.5      # m, uyarı alanı
    # Yanaşma alanı: istasyona son metrede ekipmana yaklaşmak gerekiyor, normal
    # koruma alanıyla robot istasyonun önünde duruyordu.
    dock_stop_distance: float = 0.08
    dock_slow_distance: float = 0.45
    # Yanaşırken yan sınır gövdenin kendisi (0.475 m) + 2.5 cm: sehpa ayaklarının iç
    # kenarı 0.57 m'de, normal alanın 0.55 m sınırına 2 cm kalıyordu ve hizalama
    # hatasıyla ayak alana girip robotu durduruyordu.
    dock_half_width: float = 0.50
    min_range: float = 0.12


class SafetyField:

    def __init__(self, cfg=None):
        self.cfg = cfg or SafetyConfig()

    def nearest_ahead(self, points, docking=False):
        """
        points: base frame'de (x, y) noktalar. Önde, koridor içindeki en yakın
        engelin gövde önüne mesafesi (yoksa inf). docking: dar yan sınır.
        """
        cfg = self.cfg
        half = cfg.dock_half_width if docking else cfg.half_width
        pts = np.asarray(points, dtype=float).reshape(-1, 2)
        sel = (pts[:, 0] > cfg.front_offset - 0.05) & (np.abs(pts[:, 1]) < half)
        if not sel.any():
            return math.inf
        return float(pts[sel, 0].min() - cfg.front_offset)

    def nearest_behind(self, points, docking=False):
        """
        Geri giderken arkadaki koridorda en yakın engelin gövde arkasına mesafesi.
        docking: sehpadan geri çıkarken dar yan sınır (arka ayaklar gövdenin yanında).
        """
        cfg = self.cfg
        half = cfg.dock_half_width if docking else cfg.half_width
        pts = np.asarray(points, dtype=float).reshape(-1, 2)
        sel = (pts[:, 0] < -(cfg.rear_offset - 0.05)) & (np.abs(pts[:, 1]) < half)
        if not sel.any():
            return math.inf
        return float(-pts[sel, 0].max() - cfg.rear_offset)

    def speed_scale(self, distance, docking=False):
        """Engele mesafeye göre 0..1 hız çarpanı. docking: istasyona yanaşırken küçük alan."""
        cfg = self.cfg
        stop = cfg.dock_stop_distance if docking else cfg.stop_distance
        slow = cfg.dock_slow_distance if docking else cfg.slow_distance
        if distance <= stop:
            return 0.0
        if distance >= slow:
            return 1.0
        return 0.25 + 0.75 * (distance - stop) / (slow - stop)


def scan_to_points(ranges, angle_min, angle_inc, sensor_x, sensor_y, sensor_yaw, min_range=0.12,
                   max_range=6.0, step=2):
    """LaserScan'i base frame noktalarına çevirir (her 'step' ışından biri). numpy ile;
    Python döngüsü her taramada robot ajanını gereksiz yere yoruyordu."""
    r = np.asarray(ranges, dtype=np.float32)[::step]
    a = angle_min + np.arange(0, len(ranges), step, dtype=np.float32)[:len(r)] * angle_inc
    ok = (r > min_range) & (r < max_range)
    r, a = r[ok], a[ok] + sensor_yaw
    xs = sensor_x + r * np.cos(a)
    ys = sensor_y + r * np.sin(a)
    return np.column_stack([xs, ys])
