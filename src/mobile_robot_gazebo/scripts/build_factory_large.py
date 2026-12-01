#!/usr/bin/env python3
"""
Büyük fabrika: 80 x 44 m ana hol + dar koridorla bağlı küçük oda. Filo
simülasyonunun varsayılan dünyası.

Tek yerleşim tanımından üretir:
  worlds/factory.sdf                                    Gazebo dünyası
  mobile_robot_localization/config/marker_map_factory.yaml
  mobile_robot_fleet/config/factory_graph.yaml          filo yol ağı
  mobile_robot_fleet/config/factory_layout.json         arayüzün çizdiği plan

Alanlar:
  ANA DEPO        kuzeybatı   raf sıraları, koridor ağızlarında yük sehpaları (DEPO-n)
  SEVKİYAT        kuzeydoğu   yükleme kapıları, sevk sehpaları (SEVK-n)
  ÜRETİM          güneydoğu   konveyör hatları + robot kolu hücreleri, hat sonu sehpaları (URETIM-n)
  HAMMADDE KABUL  güneybatı   kabul sehpaları (KABUL-n), gelen paletler
  ŞARJ / PARK     güney orta  şarj (SARJ-1, 2), güney park (PARK-1..4)
  KUZEY PARK      kuzey orta  depo ile sevkiyat arası (PARK-5..7)
  YEDEK PARÇA & KALİTE (oda)  doğuda, kendi şerit döngüsü, sehpalar, SARJ-3, PARK-8..10

Oda ana hole tek araç genişliğinde (1.8 m) çift yönlü bir koridorla bağlı:
aynı anda tek robot geçebiliyor, karşıdan gelen ağızda değil daha geride bekliyor.

Ortadaki ana şerit döngüsü (y=+2 doğuya, y=-2 batıya, uçlarda birleşiyor) bütün
alanları bağlıyor; her istasyon şeride dik bir kolla bağlı. Konveyör ve kollar
temsili, hareket etmiyor.

Marker yerleşim kuralı (kamera önde, 87° FOV): şeride yanal ≤ ~2.5 m, yüzü geliş
yönüne dönük; kolonlar şeritlerden 2.5 m yanda.

Yalçın OLGAÇ
"""

import math

import numpy as np
import os
import random

from factory_lib import (STAND_RAIL_TOP, Composite, WorldBuilder, rect, sign_texture,
                         write_graph)

WORLD = 'factory'
HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.abspath(os.path.join(HERE, '..', '..'))
WORLD_OUT = os.path.join(SRC, 'mobile_robot_gazebo', 'worlds', f'{WORLD}.sdf')
MARKER_OUT = os.path.join(SRC, 'mobile_robot_localization', 'config', f'marker_map_{WORLD}.yaml')
GRAPH_OUT = os.path.join(SRC, 'mobile_robot_fleet', 'config', f'{WORLD}_graph.yaml')
LAYOUT_OUT = os.path.join(SRC, 'mobile_robot_fleet', 'config', f'{WORLD}_layout.json')

X_MIN, X_MAX, Y_MIN, Y_MAX = -40.0, 40.0, -22.0, 22.0          # ana hol
ROOM_X0, ROOM_X1, ROOM_Y0, ROOM_Y1 = 46.0, 64.0, -10.0, 10.0  # küçük oda
ROOM_WALL_H = 4.5
# Dar koridor 1.8 m: tek robot emniyet alanıyla (2 x 0.55 m + pay) geçiyor, iki robot
# yan yana sığmıyor (2 x 0.95 m gövde). 1.4 m'de robot yan duvarları engel görüyordu.
CORRIDOR_HALF = 0.9
CORRIDOR_XS = (41.0, 43.0, 45.0)
ROOM_HUB = (48.0, 0.0)
CROSSOVER_XS = (-20, -4, 12, 28)   # A <-> B şerit geçişleri
# Yaya geçitleri: işçiler şeritleri sadece buradan geçiyor. Plan bölgesi (robot
# yavaşlar, geçidin ortasında durmaz), zeminde zebra çizgisi.
PEDESTRIAN_XS = (-28, 6, 22)
PEDESTRIAN_HALF = 1.0               # geçit yarı genişliği (x yönünde)
PEDESTRIAN_Y = 4.0                  # geçidin iki şeridi de kapsayan yarı boyu
ROOM_A_Y, ROOM_B_Y = 2.0, -2.0
ROOM_A_XS = (50.0, 52.0, 56.0, 60.0)
ROOM_B_XS = (60.0, 56.0, 54.0, 52.0, 50.0)
WALL_H, WALL_T, WALL_SEG = 6.0, 0.25, 4.0
LANE_A_Y, LANE_B_Y, LANE_END = 2.0, -2.0, 36.0
COLUMN_XS = [-36, -28, -20, -12, -4, 4, 12, 20, 28, 36]
COLUMN_YS = (4.5, -4.5)
COLUMN_HALF = 0.25
STAND_Y = 7.5                     # kuzey/güney sehpa merkezleri ±7.5
NORTH, SOUTH = math.pi / 2, -math.pi / 2

# İstasyonlar: ad, tür, x, y, yaw (robotun istasyonda bakacağı yön), bağlandığı düğüm
STATIONS = (
    [(f'DEPO-{i + 1}', 'rack', x, STAND_Y, NORTH, f'A_{x}') for i, x in enumerate((-32, -24, -16, -8))]
    + [(f'SEVK-{i + 1}', 'shipping', x, STAND_Y, NORTH, f'A_{x}') for i, x in enumerate((10, 18, 26, 34))]
    + [(f'URETIM-{i + 1}', 'production', x, -STAND_Y, SOUTH, f'B_{x}')
       for i, x in enumerate((10, 18, 26, 34))]
    + [(f'KABUL-{i + 1}', 'receiving', x, -STAND_Y, SOUTH, f'B_{x}') for i, x in enumerate((-32, -24))]
    + [('SARJ-1', 'charger', -18, -6.4, SOUTH, 'B_-18'), ('SARJ-2', 'charger', -15, -6.4, SOUTH, 'B_-15')]
    # güney park 4, kuzey park 3, oda parkı 3 (10 robot 4+3+3 dağılıyor)
    + [(f'PARK-{i + 1}', 'parking', x, -6.5, SOUTH, f'B_{x}') for i, x in enumerate((-10, -8, -6, -1))]
    + [(f'PARK-{i + 5}', 'parking', x, 6.5, NORTH, f'A_{x}') for i, x in enumerate((-2, 0, 2))]
    + [(f'PARK-{i + 8}', 'parking', x, -6.5, SOUTH, f'RB_{x}') for i, x in enumerate((52, 54, 56))]
    + [('SARJ-3', 'charger', 60, -6.4, SOUTH, 'RB_60')]
    + [('YEDEK-1', 'rack', 52, 6.5, NORTH, 'RA_52'), ('YEDEK-2', 'rack', 56, 6.5, NORTH, 'RA_56'),
       ('KALITE-1', 'transfer', 60, 6.5, NORTH, 'RA_60')]
)

AREAS = [  # ad, x0, y0, x1, y1, renk (zemin çerçevesi), tabela rengi
    ('ANA DEPO', -39, 5.5, -3.6, 21.5, '0.2 0.5 0.9 1', (40, 90, 170)),
    ('SEVKIYAT', 3.6, 5.5, 39, 21.5, '0.2 0.75 0.4 1', (30, 130, 70)),
    ('URETIM ALANI', 3, -21.5, 39, -5.5, '0.95 0.55 0.1 1', (200, 110, 20)),
    ('HAMMADDE KABUL', -39, -21.5, -21, -5.5, '0.6 0.4 0.85 1', (110, 70, 160)),
    ('SARJ / PARK', -20.5, -10.5, 2.5, -5.5, '0.2 0.7 0.85 1', (30, 120, 150)),
    ('KUZEY PARK', -3.2, 5.5, 3.2, 9.8, '0.2 0.7 0.85 1', (30, 120, 150)),
    ('YEDEK PARCA & KALITE', 46.5, -9.5, 63.5, 9.5, '0.85 0.3 0.5 1', (150, 40, 90)),
]

random.seed(11)


def wall_line(w, name, x0, y0, x1, y1, height, openings=(), seg=WALL_SEG, lintel=2.8):
    """
    (x0,y0)-(x1,y1) boyunca dokulu duvar; openings: hat üzerindeki [başlangıç, bitiş]
    aralıkları (m, x0'dan itibaren). Açıklıkların üstüne lento konuyor.
    """
    length = math.hypot(x1 - x0, y1 - y0)
    yaw = math.atan2(y1 - y0, x1 - x0)
    c = Composite(name, (x0 + x1) / 2, (y0 + y1) / 2, yaw)
    cuts = sorted(openings)
    pieces, pos = [], 0.0
    for a, b in cuts:
        pieces.append((pos, a))
        pos = b
    pieces.append((pos, length))
    tex = abs(hash(name)) % 6
    for a, b in pieces:
        t = a
        while t < b - 1e-6:
            e = min(b, t + seg)
            c.box((t + e) / 2 - length / 2, 0, height / 2, e - t, WALL_T, height,
                  '0.75 0.75 0.72 1', texture=f'wall_{tex % 6}')
            tex += 1
            t = e
    for a, b in cuts:
        c.box((a + b) / 2 - length / 2, 0, (lintel + height) / 2, b - a, WALL_T, height - lintel,
              '0.6 0.6 0.58 1')
    w.add(c)
    w.layout['walls'].append(rect((x0 + x1) / 2, (y0 + y1) / 2, length + WALL_T, WALL_T, yaw))


def build_walls(w):
    """Ana hol, küçük oda ve aralarındaki dar koridorun duvarları."""
    h, t = WALL_H, WALL_T / 2
    wall_line(w, 'wall_south', X_MIN - t, Y_MIN - t, X_MAX + t, Y_MIN - t, h)
    wall_line(w, 'wall_north', X_MIN - t, Y_MAX + t, X_MAX + t, Y_MAX + t, h)
    wall_line(w, 'wall_west', X_MIN - t, Y_MIN, X_MIN - t, Y_MAX, h)
    # doğu duvarında koridor ağzı
    wall_line(w, 'wall_east', X_MAX + t, Y_MIN, X_MAX + t, Y_MAX, h,
              openings=[(-Y_MIN - CORRIDOR_HALF, -Y_MIN + CORRIDOR_HALF)])
    rh = ROOM_WALL_H
    wall_line(w, 'room_south', ROOM_X0 - t, ROOM_Y0 - t, ROOM_X1 + t, ROOM_Y0 - t, rh)
    wall_line(w, 'room_north', ROOM_X0 - t, ROOM_Y1 + t, ROOM_X1 + t, ROOM_Y1 + t, rh)
    wall_line(w, 'room_east', ROOM_X1 + t, ROOM_Y0, ROOM_X1 + t, ROOM_Y1, rh)
    wall_line(w, 'room_west', ROOM_X0 - t, ROOM_Y0, ROOM_X0 - t, ROOM_Y1, rh,
              openings=[(-ROOM_Y0 - CORRIDOR_HALF, -ROOM_Y0 + CORRIDOR_HALF)])
    # koridor yan duvarları
    for side, y in (('n', CORRIDOR_HALF + t), ('s', -CORRIDOR_HALF - t)):
        wall_line(w, f'corridor_{side}', X_MAX + WALL_T, y, ROOM_X0 - WALL_T, y, 3.0, seg=2.0)
    # Koridor duvarlarında düzensiz aralıklı ayaklar: iki düz paralel duvar her
    # konumda aynı görünüyor, lidar eşleştirmesi (ICP) koridor boyunca hareketi
    # göremiyor ve robot tahminde yerinde kalıyordu. Aralıklar bilerek eşit değil.
    pil = Composite('corridor_pilasters', 0, 0)
    for k, (px, side) in enumerate([(41.1, 1), (41.8, -1), (42.9, 1), (43.4, -1),
                                    (44.6, 1), (45.0, -1)]):
        py = side * (CORRIDOR_HALF - 0.05)
        pil.box(px, py, 1.5, 0.2, 0.1, 3.0, '0.55 0.55 0.52 1')
    w.add(pil)
    w.layout['rooms'] = [rect((X_MIN + X_MAX) / 2, 0, X_MAX - X_MIN, Y_MAX - Y_MIN, label='ANA HOL'),
                         rect((ROOM_X0 + ROOM_X1) / 2, 0, ROOM_X1 - ROOM_X0, ROOM_Y1 - ROOM_Y0,
                              label='ODA'),
                         rect((X_MAX + ROOM_X0) / 2, 0, ROOM_X0 - X_MAX, 2 * CORRIDOR_HALF,
                              label='DAR KORIDOR')]
    w.layout['corridors'] = [rect((X_MAX + ROOM_X0) / 2, 0, ROOM_X0 - X_MAX, 2 * CORRIDOR_HALF,
                                  label='DAR KORİDOR (tek araç)')]
    # koridora yaklaşırken ve odadan çıkarken görülen marker'lar
    w.marker(X_MAX - 0.003, 1.6, math.pi, 'koridor ağzı kuzey')
    w.marker(X_MAX - 0.003, -1.6, math.pi, 'koridor ağzı güney')
    w.marker(ROOM_X0 + 0.003, 1.6, 0.0, 'oda içi koridor ağzı kuzey')
    w.marker(ROOM_X0 + 0.003, -1.6, 0.0, 'oda içi koridor ağzı güney')
    w.marker(ROOM_X1 - 0.003, 2.0, math.pi, 'oda doğu duvarı')
    w.marker(ROOM_X1 - 0.003, -2.0, math.pi, 'oda doğu duvarı')


def build_columns(w):
    """
    Kolon ızgarası. Kuzey sırasının batı yüzleri doğuya giden (A) şeritten,
    güney sırasının doğu yüzleri batıya giden (B) şeritten görülüyor.
    """
    k = 0
    for y in COLUMN_YS:
        for x in COLUMN_XS:
            w.box(f'column_{x}_{int(y * 10)}', x, y, WALL_H / 2, 2 * COLUMN_HALF, 2 * COLUMN_HALF,
                  WALL_H, '0.85 0.65 0.1 1', texture=f'column_{k % 6}')
            w.layout['columns'].append(rect(x, y, 2 * COLUMN_HALF, 2 * COLUMN_HALF, label=f'C{k + 1}'))
            k += 1
    for x in COLUMN_XS:
        w.marker(x - COLUMN_HALF - 0.003, COLUMN_YS[0], math.pi, f'kolon ({x},{COLUMN_YS[0]}) bati')
    for x in COLUMN_XS:
        w.marker(x + COLUMN_HALF + 0.003, COLUMN_YS[1], 0.0, f'kolon ({x},{COLUMN_YS[1]}) dogu')


def rack_row(name, x, y0, y1, levels=(0.15, 1.3, 2.45, 3.6)):
    """Kuzey-güney uzanan çift derinlikli raf sırası (tek bileşik model)."""
    c = Composite(name, x, (y0 + y1) / 2)
    length = y1 - y0
    depth = 1.2
    for k in range(int(length / 2.7) + 1):
        yy = -length / 2 + k * length / int(length / 2.7)
        for dx in (-depth / 2, depth / 2):
            c.box(dx, yy, 2.25, 0.09, 0.09, 4.5, '0.1 0.3 0.7 1')
    for lvl, z in enumerate(levels):
        c.box(0, 0, z, depth, length, 0.06, '0.9 0.45 0.1 1')
        if lvl == 0:
            continue
        for b in range(int(length / 1.35)):
            sz = random.uniform(0.4, 0.9)
            c.box(0, -length / 2 + 0.7 + b * 1.35, z + 0.03 + sz / 2, depth * 0.85,
                  random.uniform(0.8, 1.15), sz, '0.65 0.5 0.3 1', texture=f'carton_{b % 4}')
    return c


def build_warehouse(w):
    """Ana depo: 5 raf sırası, aralarındaki koridorların ağzında yük sehpaları."""
    for i, x in enumerate((-36, -28, -20, -12, -4)):
        w.add(rack_row(f'rack_{i}', x, 9.6, 20.8))
        w.layout['racks'].append(rect(x, 15.2, 1.2, 11.2, label=f'R{i + 1}'))


def conveyor(name, x, y0, y1, width=0.9):
    """Kuzey-güney uzanan konveyör: ayaklar, yan raylar, bant, makaralar, üstünde koliler."""
    c = Composite(name, x, (y0 + y1) / 2)
    length = y1 - y0
    top = 0.85
    for k in range(int(length / 1.5) + 1):
        yy = -length / 2 + k * length / int(length / 1.5)
        for dx in (-width / 2, width / 2):
            c.box(dx, yy, top / 2, 0.07, 0.07, top, '0.3 0.3 0.33 1')
    for dx in (-width / 2 - 0.04, width / 2 + 0.04):
        c.box(dx, 0, top + 0.04, 0.06, length, 0.12, '0.85 0.85 0.85 1')
    c.box(0, 0, top, width, length, 0.04, '0.12 0.12 0.12 1')
    for k in range(int(length / 0.3)):
        c.cylinder(0, -length / 2 + 0.15 + k * 0.3, top + 0.025, 0.03, width * 0.95,
                   '0.6 0.6 0.62 1', collide=False, pitch=0.0, roll=0.0)
    for k in range(int(length / 2.2)):
        sz = random.uniform(0.3, 0.5)
        c.box(random.uniform(-0.1, 0.1), -length / 2 + 1.0 + k * 2.2, top + 0.02 + sz / 2,
              0.55, 0.45, sz, '0.65 0.45 0.28 1', texture=f'carton_{k % 4}', collide=False)
    return c


def robot_arm(name, x, y, yaw):
    """Temsili endüstriyel robot kol (taban, gövde, iki kol parçası, bilek)."""
    c = Composite(name, x, y, yaw)
    orange = '0.95 0.45 0.05 1'
    c.cylinder(0, 0, 0.25, 0.35, 0.5, '0.2 0.2 0.22 1')
    c.cylinder(0, 0, 0.75, 0.25, 0.5, orange)
    c.box(0.25, 0, 1.25, 0.25, 0.3, 1.0, orange, collide=False)
    c.box(0.7, 0, 1.8, 1.0, 0.22, 0.22, orange, collide=False)
    c.box(1.2, 0, 1.55, 0.18, 0.18, 0.5, '0.25 0.25 0.27 1', collide=False)
    c.box(1.2, 0, 1.25, 0.25, 0.25, 0.1, '0.15 0.15 0.15 1', collide=False)
    return c


def fence(w, name, x0, y0, x1, y1):
    """Güvenlik çiti (sarı direkler + gri panel), dikdörtgen hücre."""
    for k, (ax, ay, bx, by) in enumerate([(x0, y0, x1, y0), (x1, y0, x1, y1),
                                          (x1, y1, x0, y1), (x0, y1, x0, y0)]):
        length = math.hypot(bx - ax, by - ay)
        yaw = math.atan2(by - ay, bx - ax)
        c = Composite(f'{name}_{k}', (ax + bx) / 2, (ay + by) / 2, yaw)
        c.box(0, 0, 0.9, length, 0.03, 1.6, '0.55 0.57 0.6 1')
        for p in range(int(length / 1.5) + 1):
            c.box(-length / 2 + p * length / max(1, int(length / 1.5)), 0, 0.95, 0.06, 0.06, 1.9,
                  '0.95 0.8 0.1 1')
        w.add(c)
    w.layout['fences'].append(rect((x0 + x1) / 2, (y0 + y1) / 2, abs(x1 - x0), abs(y1 - y0)))


def build_production(w):
    """Üretim: 4 hat. Hat başında makine, ortada çitli iki robot kolu hücresi, sonda sehpa."""
    for i, x in enumerate((10, 18, 26, 34)):
        w.add(conveyor(f'conveyor_{i}', x, -19.5, -9.2))
        w.layout['conveyors'].append(rect(x, -14.35, 1.0, 10.3, label=f'HAT {i + 1}'))
        w.box(f'machine_{i}', x, -20.6, 1.1, 3.0, 1.6, 2.2, '0.35 0.45 0.55 1')
        w.layout['equipment'].append(rect(x, -20.6, 3.0, 1.6, label='MAKİNE', kind='machine'))
        for j, ya in enumerate((-12.0, -16.5)):
            side = -1 if j == 0 else 1
            ax = x + side * 1.9
            w.add(robot_arm(f'arm_{i}_{j}', ax, ya, 0.0 if side < 0 else math.pi))
            w.layout['arms'].append({'x': ax, 'y': ya, 'r': 1.3})
            # çit kolun dış tarafında; konveyör tarafı 0.6 m açık (kol banda uzanıyor)
            fx0, fx1 = (ax - 1.4, ax + 0.6) if side < 0 else (ax - 0.6, ax + 1.4)
            fence(w, f'fence_{i}_{j}', fx0, ya - 1.6, fx1, ya + 1.6)


def build_shipping(w):
    """Sevkiyat: kuzey duvarında yükleme kapıları, önlerinde bekleme alanı ve paletler."""
    for i, x in enumerate((10, 18, 26, 34)):
        c = Composite(f'dock_door_{i}', x, Y_MAX - 0.02)
        c.box(0, 0, 2.0, 3.2, 0.05, 4.0, '0.3 0.32 0.35 1', collide=False)
        for dz in range(8):
            c.box(0, -0.03, 0.25 + dz * 0.5, 3.1, 0.02, 0.06, '0.5 0.52 0.55 1', collide=False)
        c.box(0, -0.06, 4.15, 3.6, 0.04, 0.3, '0.95 0.8 0.1 1', collide=False)
        w.add(c)
        w.layout['docks'].append(rect(x, Y_MAX - 0.5, 3.2, 1.0, label=f'KAPI {i + 1}'))
        w.floor_frame(f'staging_{i}', x, 17.0, 3.0, 6.0, '0.95 0.95 0.95 1')


def build_stations(w):
    """İstasyon ekipmanı, sehpalar, yanaşma marker'ları."""
    for name, kind, x, sy, yaw, _ in STATIONS:
        north = yaw > 0
        st = {'name': name, 'type': kind, 'x': x, 'y': sy, 'yaw': yaw}
        out_dir = 1 if north else -1          # istasyonun şeritten uzak yönü
        if kind in ('rack', 'shipping', 'production', 'receiving', 'transfer'):
            w.stand(name, x, sy, yaw)
            st['load_pose'] = [x, sy, STAND_RAIL_TOP]
            # robot sehpanın altındayken önünde (1 m) görülecek marker panosu
            by = -9.2 if kind == 'production' else sy + out_dir * 1.8
            w.box(f'board_{name.lower()}', x, by + out_dir * 0.03, 0.5, 0.5, 0.04, 1.0,
                  '0.2 0.2 0.2 1')
            # Marker sehpanın altındaki açıklık hizasında (kamera 0.34 m): 0.6 m'deyken
            # sehpadaki yük paleti marker'ı kapatıyor, yanaşmada konum düzeltmesi çıkmıyordu.
            w.marker(x, by, SOUTH if north else NORTH, f'{name} panosu', z=0.33)
        elif kind == 'charger':
            uy = sy + out_dir * 1.2
            w.box(f'charger_{name.lower()}', x, uy, 0.25, 0.6, 0.3, 0.5, '0.15 0.35 0.15 1')
            w.layout['equipment'].append(rect(x, uy, 0.6, 0.3, label='⚡', kind='charger'))
            w.marker(x, uy - out_dir * 0.153, SOUTH if north else NORTH, f'{name} ünitesi', z=0.35)
        elif kind == 'parking':
            py = sy + out_dir * 1.75
            w.box(f'park_post_{name.lower()}', x, py, 0.5, 0.4, 0.04, 1.0, '0.2 0.2 0.2 1')
            w.marker(x, py - out_dir * 0.03, SOUTH if north else NORTH, f'{name} panosu', z=0.6)
        w.floor_frame(f'st_{name}', x, sy, 1.3, 1.9, '0.92 0.92 0.92 1', width=0.05)
        w.layout['stations'].append(st)


def build_areas(w):
    """Alan sınırları (zemin çerçevesi) ve büyük tabelalar."""
    for name, x0, y0, x1, y1, color, sign_rgb in AREAS:
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        w.floor_frame(f'area_{name}', cx, cy, x1 - x0, y1 - y0, color, width=0.15)
        w.layout['areas'].append(rect(cx, cy, x1 - x0, y1 - y0, label=name, color=color))
        tex = sign_texture('sign_' + name.lower().replace(' ', '_').replace('/', ''), name,
                           bg=sign_rgb)
        # Tabela şeritten uzak tarafta: şerit tarafında istasyonlar var, küçük alanlarda
        # tabela park yerinin üstüne düşüyordu. Duvara dayalı alanda duvara asılı.
        north = cy > 0
        if y1 >= Y_MAX - 1.0 and x1 <= X_MAX:
            c = Composite(f'sign_{tex}', cx, Y_MAX - WALL_T / 2 - 0.06)
            c.box(0, 0, 4.0, 4.0, 0.06, 1.0, '1 1 1 1', texture=tex, collide=False)
        elif y0 <= Y_MIN + 1.0:
            c = Composite(f'sign_{tex}', cx, Y_MIN + WALL_T / 2 + 0.06, math.pi)
            c.box(0, 0, 4.0, 4.0, 0.06, 1.0, '1 1 1 1', texture=tex, collide=False)
        else:
            sy = y1 - 0.4 if north else y0 + 0.4
            c = Composite(f'sign_{tex}', cx, sy, 0.0 if north else math.pi)
            c.box(0, 0, 3.0, 3.2, 0.06, 0.8, '1 1 1 1', texture=tex, collide=False)
            for dx in (-1.4, 1.4):
                c.box(dx, 0, 1.3, 0.08, 0.08, 2.6, '0.3 0.3 0.3 1')
        w.add(c)


def build_clutter(w):
    """Palet yığınları: sevkiyat bekleme alanı, kabul alanı, depo kenarları."""
    spots = ([(x + dx, y) for x in (10, 18, 26, 34) for dx in (-0.8, 0.8) for y in (15.5, 18.5)]
             + [(-34 + 3.2 * i, -15.0 - 3.0 * j) for i in range(4) for j in range(2)]
             + [(-38.0, -3.0 + 2.0 * k) for k in range(0)])
    for n, (x, y) in enumerate(spots):
        if random.random() < 0.25:
            continue
        w.include(f'pallet_{n}', 'model://pallet_plate', x - 0.8, y - 0.8, 0.0, 0.0)
        w.layout['pallets'].append(rect(x, y, 1.6, 1.6))
        c = Composite(f'cartons_{n}', x, y)
        for k, (ox, oy) in enumerate(random.sample([(-0.4, -0.4), (0.4, -0.4), (-0.4, 0.4),
                                                    (0.4, 0.4)], random.randint(1, 4))):
            sz = random.uniform(0.3, 0.7)
            c.box(ox, oy, 0.021 + sz / 2, 0.7, 0.7, sz, '0.65 0.45 0.28 1',
                  yaw=random.uniform(-0.15, 0.15), texture=f'carton_{(n + k) % 4}')
            w.layout['cartons'].append(rect(x + ox, y + oy, 0.7, 0.7))
        w.add(c)
    # şerit üzerinde kaygan zemin (kayma tespiti)
    # Kaygan ama tutunulabilir: hızlanma/frenlemede tekerlek kayar (kayma tespiti için),
    # 0.05'te robot üstünde saplanıp tekerlekleri boşa dönüyordu.
    # Üst yüzü zeminle aynı hizada (0.3 mm): 2 mm'lik kutu kenarına sarhoş teker
    # takılıyor, robot lekenin girişinde tekerlekleri boşa dönerek kalıyordu.
    w.box('oil_patch', -26.0, LANE_A_Y, -0.0007, 2.0, 1.6, 0.002, '0.15 0.15 0.12 1', mu=0.35)
    w.layout['zones'].append(rect(-26.0, LANE_A_Y, 2.0, 1.6, label='YAĞLI ZEMİN', kind='hazard'))


def build_floor_marks(w):
    """Şerit kenar çizgileri ve orta kesikli çizgi."""
    length = 2 * LANE_END + 1.4
    for y in (LANE_A_Y + 1.2, LANE_B_Y - 1.2):
        w.floor_line(f'lane_edge_{int(y * 10)}', 0, y, length, 0.12)
    x, k = -LANE_END, 0
    while x < LANE_END:
        w.floor_line(f'lane_mid_{k}', x + 0.6, 0, 1.2, 0.1, '0.95 0.95 0.95 1')
        x += 2.4
        k += 1
    for x in CROSSOVER_XS:
        w.floor_line(f'crossover_{x}', x, 0.0, 0.12, 2 * LANE_A_Y, '0.95 0.95 0.95 1')
    for x in PEDESTRIAN_XS:
        for k, y in enumerate(np.arange(-PEDESTRIAN_Y + 0.25, PEDESTRIAN_Y, 0.5)):
            w.floor_line(f'zebra_{x}_{k}', x, float(y), 2 * PEDESTRIAN_HALF, 0.25, '0.95 0.95 0.95 1')
        w.layout.setdefault('crossings', []).append(
            rect(x, 0.0, 2 * PEDESTRIAN_HALF, 2 * PEDESTRIAN_Y, label='YAYA GEÇİDİ'))
    for y in (ROOM_A_Y + 1.2, ROOM_B_Y - 1.2):
        w.floor_line(f'room_edge_{int(y * 10)}', 55.0, y, 12.0, 0.12)
    w.floor_line('corridor_mid', (X_MAX + ROOM_X0) / 2, 0, ROOM_X0 - X_MAX, 0.08, '0.9 0.2 0.2 1')
    w.layout['lanes'].append({'name': 'O-A', 'y': ROOM_A_Y, 'x0': 50, 'x1': 60, 'dir': 1})
    w.layout['lanes'].append({'name': 'O-B', 'y': ROOM_B_Y, 'x0': 50, 'x1': 60, 'dir': -1})
    w.layout['lanes'].append({'name': 'A', 'y': LANE_A_Y, 'x0': -LANE_END, 'x1': LANE_END, 'dir': 1})
    w.layout['lanes'].append({'name': 'B', 'y': LANE_B_Y, 'x0': -LANE_END, 'x1': LANE_END, 'dir': -1})


def road_graph():
    """
    Ana döngü (A doğuya, B batıya; doğu dönüşünün ortasında M düğümü), M'den dar
    koridor (K*, type corridor, çift yönlü), oda girişi (RIN) ve odanın küçük döngüsü
    (RA doğuya, RB batıya). İstasyon kolları iki yönlü.
    """
    a_xs = {float(x) for x in range(-36, 37, 4)}
    b_xs = set(a_xs)
    for _, _, x, _, _, link in STATIONS:
        if link.startswith('A_'):
            a_xs.add(float(x))
        elif link.startswith('B_'):
            b_xs.add(float(x))
    a_xs, b_xs = sorted(a_xs), sorted(b_xs, reverse=True)
    nodes, edges = {}, []
    for x in a_xs:
        nodes[f'A_{x:g}'] = {'x': x, 'y': LANE_A_Y, 'type': 'lane'}
    for x in b_xs:
        nodes[f'B_{x:g}'] = {'x': x, 'y': LANE_B_Y, 'type': 'lane'}
    edges += [[f'A_{a:g}', f'A_{b:g}'] for a, b in zip(a_xs, a_xs[1:])]
    edges += [[f'B_{a:g}', f'B_{b:g}'] for a, b in zip(b_xs, b_xs[1:])]
    nodes['M'] = {'x': LANE_END, 'y': 0.0, 'type': 'lane'}
    edges += [[f'A_{a_xs[-1]:g}', 'M'], ['M', f'B_{b_xs[0]:g}']]       # doğu dönüşü
    edges.append([f'B_{b_xs[-1]:g}', f'A_{a_xs[0]:g}'])                   # batı dönüşü
    # Karşı şeride geçişler: dönüş için şeridin sonuna kadar gitmesin. Ortada bir
    # geçiş düğümü (X_x) var; iki yönde kullanılıyor, aynı anda tek robot.
    for x in CROSSOVER_XS:
        nodes[f'X_{x:g}'] = {'x': float(x), 'y': 0.0, 'type': 'lane'}
        edges += [[f'A_{x:g}', f'X_{x:g}'], [f'X_{x:g}', f'B_{x:g}'],
                  [f'B_{x:g}', f'X_{x:g}'], [f'X_{x:g}', f'A_{x:g}']]
    # dar koridor (çift yönlü)
    chain = ['M'] + [f'K{i}' for i in range(len(CORRIDOR_XS))] + ['RIN']
    for i, x in enumerate(CORRIDOR_XS):
        nodes[f'K{i}'] = {'x': x, 'y': 0.0, 'type': 'corridor'}
    nodes['RIN'] = {'x': ROOM_HUB[0], 'y': ROOM_HUB[1], 'type': 'lane'}
    for a, b in zip(chain, chain[1:]):
        edges += [[a, b], [b, a]]
    # oda döngüsü
    for x in ROOM_A_XS:
        nodes[f'RA_{x:g}'] = {'x': x, 'y': ROOM_A_Y, 'type': 'lane'}
    for x in ROOM_B_XS:
        nodes[f'RB_{x:g}'] = {'x': x, 'y': ROOM_B_Y, 'type': 'lane'}
    loop = ['RIN'] + [f'RA_{x:g}' for x in ROOM_A_XS] + [f'RB_{x:g}' for x in ROOM_B_XS] + ['RIN']
    edges += [[a, b] for a, b in zip(loop, loop[1:])]
    for name, kind, x, y, yaw, link in STATIONS:
        nodes[name] = {'x': float(x), 'y': y, 'type': kind, 'yaw': yaw}
        link = link if link.startswith(('RA_', 'RB_')) else f'{link[:2]}{float(x):g}'
        link = f'{link.split("_")[0]}_{float(x):g}'
        edges += [[link, name], [name, link]]
    return nodes, edges


def main():
    w = WorldBuilder((X_MIN, Y_MIN, ROOM_X1 + 2.0, Y_MAX))
    build_walls(w)
    build_columns(w)
    build_warehouse(w)
    build_production(w)
    build_shipping(w)
    build_stations(w)
    build_areas(w)
    build_clutter(w)
    build_floor_marks(w)
    # Seyrek ama geniş menzilli lambalar: her sensör render'ı tüm ışıkları işliyor,
    # 45 lamba 10 robotta render'ı belirgin yavaşlatıyordu
    # 8 ms adım: 10 robotta fizik adımı başına maliyet simi yavaşlatıyordu; diferansiyel
    # sürüş ve tepsi kontrolü bu adımda kararlı
    w.write_world(WORLD_OUT, WORLD, step=0.008, tile=8.0, light_spacing=16.0, light_height=8.0)
    w.write_marker_map(MARKER_OUT, os.path.basename(__file__))
    nodes, edges = road_graph()
    zones = [{'name': f'yaya_gecidi_{x}', 'type': 'crossing',
              'polygon': [[x - PEDESTRIAN_HALF, -PEDESTRIAN_Y], [x + PEDESTRIAN_HALF, -PEDESTRIAN_Y],
                          [x + PEDESTRIAN_HALF, PEDESTRIAN_Y], [x - PEDESTRIAN_HALF, PEDESTRIAN_Y]]}
             for x in PEDESTRIAN_XS]
    write_graph(GRAPH_OUT, nodes, edges, os.path.basename(__file__), zones)
    w.write_layout(LAYOUT_OUT)
    print(f'{WORLD}: {len(w.models)} model, {len(w.markers)} marker '
          f'(en büyük id {max(m[0] for m in w.markers)}), {len(nodes)} düğüm')


if __name__ == '__main__':
    main()
