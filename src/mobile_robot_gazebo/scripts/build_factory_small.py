#!/usr/bin/env python3
"""
Küçük fabrika (tek hol, 30 x 18 m): odometri testleri ve değerlendirme rotası için.
Büyük tesis build_factory_large.py'de. Tek yerleşim tanımından üretir:

  worlds/factory_small.sdf                                    Gazebo dünyası
  mobile_robot_localization/config/marker_map_factory_small.yaml   marker haritası
  mobile_robot_fleet/config/factory_small_graph.yaml          filo yol ağı
  mobile_robot_fleet/config/factory_small_layout.json         arayüzün çizdiği plan

Bunları elle ayrı ayrı tutunca biri mutlaka kayıyordu (marker yeri, istasyon
koordinatı...). Değişiklik sadece buradan yapılmalı.

Yerleşim (30 x 18 m hol, robotlar (0,0) çevresinde değil park yerlerinde başlar):
  - İki tek yönlü şerit: y=0 doğuya, y=-2.5 batıya; uçlarda birleşip döngü oluşturur.
    Karşılıklı geliş olmadığı için trafik sadece kavşak/kol düğümlerinde çözülür.
  - Kuzey: 3 raf + önlerinde raf istasyonları (yük alma)
  - Güney: 2 aktarma istasyonu, 2 şarj, 3 park yeri
  - Kolonlar şeritlerden 2 m yanda; marker'lar kolonlarda, duvarlarda, istasyon önlerinde
  - Palet/koli yığınları yolların dışında; şerit üstünde yağlı zemin (kayma testi)

Marker yerleşim kuralı (kamera önde, 87° FOV): şeride yanal ≤ ~2 m, yüzü geliş
yönüne dönük, 30 cm marker için faydalı mesafe 1.5-5 m.

Yalçın OLGAÇ
"""

import math
import os
import random

from factory_lib import STAND_RAIL_TOP, WorldBuilder, rect, write_graph

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.abspath(os.path.join(HERE, '..', '..'))
WORLD = 'factory_small'
WORLD_OUT = os.path.join(SRC, 'mobile_robot_gazebo', 'worlds', f'{WORLD}.sdf')
MARKER_OUT = os.path.join(SRC, 'mobile_robot_localization', 'config', f'marker_map_{WORLD}.yaml')
GRAPH_OUT = os.path.join(SRC, 'mobile_robot_fleet', 'config', f'{WORLD}_graph.yaml')
LAYOUT_OUT = os.path.join(SRC, 'mobile_robot_fleet', 'config', f'{WORLD}_layout.json')

# Hol ve yapı
X_MIN, X_MAX, Y_MIN, Y_MAX = -3.0, 27.0, -9.0, 9.0
WALL_H, WALL_T, SEG = 4.0, 0.2, 3.0
COLUMN_XS, COLUMN_YS, COLUMN_HALF = [4.0, 12.0, 20.0], [2.0, -4.5], 0.2
RACKS_X0, RACK_LEN, RACK_Y0, RACK_D = [-1.0, 6.5, 14.0], 6.5, 7.0, 1.1
MARKER_SIZE, MARKER_Z = 0.30, 0.55

# Şeritler
LANE_A_Y, LANE_B_Y = 0.0, -2.5
LANE_A_XS = [-1.5, 2.0, 5.5, 9.5, 13.5, 17.0, 20.5, 23.5]                 # doğuya
LANE_B_XS = [23.5, 20.5, 17.5, 15.5, 13.5, 11.0, 8.5, 6.5, 4.0, 1.5, -1.5]  # batıya

# İstasyonlar: ad, tür, (x, y), yaw (robotun istasyonda bakacağı yön), bağlandığı şerit düğümü
NORTH, SOUTH = math.pi / 2, -math.pi / 2
STATIONS = [
    ('RAF-1', 'rack', (2.0, 5.0), NORTH, 'A_2.0'),
    ('RAF-2', 'rack', (9.5, 5.0), NORTH, 'A_9.5'),
    ('RAF-3', 'rack', (17.0, 5.0), NORTH, 'A_17.0'),
    # yerinde dönüşte gövde köşesi 0.9 m yarıçap süpürüyor, önlerindeki ekipmana
    # en az 10 cm pay kalacak şekilde
    ('AKTARMA-1', 'transfer', (23.5, -5.8), SOUTH, 'B_23.5'),
    ('AKTARMA-2', 'transfer', (1.5, -5.8), SOUTH, 'B_1.5'),
    ('SARJ-1', 'charger', (6.5, -6.4), SOUTH, 'B_6.5'),
    ('SARJ-2', 'charger', (8.5, -6.4), SOUTH, 'B_8.5'),
    ('PARK-1', 'parking', (13.5, -6.5), SOUTH, 'B_13.5'),
    ('PARK-2', 'parking', (15.5, -6.5), SOUTH, 'B_15.5'),
    ('PARK-3', 'parking', (17.5, -6.5), SOUTH, 'B_17.5'),
]

# Dağınıklık bölgeleri (xa, xb, ya, yb): palet merkezleri bu aralıkta
CLUTTER_ZONES = [(4.8, 7.6, 3.4, 5.6), (12.0, 15.0, 3.4, 5.6), (19.2, 21.5, 3.4, 5.6),
                 (25.7, 26.2, -5.0, 5.5), (19.5, 21.4, -7.6, -6.2), (10.0, 11.5, -7.6, -6.2)]
# kollar (x = 1.5, 6.5, 8.5, 13.5, 15.5, 17.5, 23.5 güneyde; 2.0, 9.5, 17.0 kuzeyde) boş kalmalı
LOOSE_CARTONS = [(6.0, 1.0), (14.5, -3.7), (21.0, 1.0), (3.0, -3.6)]
OIL_PATCH = (9.0, 0.0, 2.0, 1.6)     # x, y, sx, sy

random.seed(7)


def marker(w, mid, x, y, yaw, note, z=0.55):
    """Sabit numaralı marker (bu dünyada id'ler elle verilmiş)."""
    w.marker(x, y, yaw, note, z=z, mid=mid)


def build_walls(w):
    """Duvarlar 3 m'lik dokulu panellerden."""
    tex = 0
    for side, y in (('south', Y_MIN - WALL_T / 2), ('north', Y_MAX + WALL_T / 2)):
        for k in range(int((X_MAX - X_MIN) / SEG)):
            w.box(f'wall_{side}_{k}', X_MIN + (k + 0.5) * SEG, y, WALL_H / 2, SEG, WALL_T, WALL_H,
                  '0.75 0.75 0.72 1', texture=f'wall_{tex % 6}')
            tex += 1
        w.layout['walls'].append(rect((X_MIN + X_MAX) / 2, y, X_MAX - X_MIN + 2 * WALL_T, WALL_T))
    for side, x in (('west', X_MIN - WALL_T / 2), ('east', X_MAX + WALL_T / 2)):
        for k in range(int((Y_MAX - Y_MIN) / SEG)):
            w.box(f'wall_{side}_{k}', x, Y_MIN + (k + 0.5) * SEG, WALL_H / 2, WALL_T, SEG, WALL_H,
                  '0.75 0.75 0.72 1', texture=f'wall_{tex % 6}')
            tex += 1
        w.layout['walls'].append(rect(x, (Y_MIN + Y_MAX) / 2, WALL_T, Y_MAX - Y_MIN))


def build_columns(w):
    """Kolonlar ve üzerlerindeki marker'lar (0-11)."""
    cols = [(x, y) for x in COLUMN_XS for y in COLUMN_YS]
    for k, (xc, yc) in enumerate(cols):
        w.box(f'column_{int(xc)}_{int(yc)}', xc, yc, WALL_H / 2, 2 * COLUMN_HALF, 2 * COLUMN_HALF,
              WALL_H, '0.85 0.65 0.1 1', texture=f'column_{k % 6}')
        w.layout['columns'].append(rect(xc, yc, 2 * COLUMN_HALF, 2 * COLUMN_HALF, label=f'C{k + 1}'))
    # batı yüzleri doğuya giderken, doğu yüzleri dönüşte görülüyor
    for k, (xc, yc) in enumerate(cols):
        marker(w, k, xc - COLUMN_HALF - 0.003, yc, math.pi, f'kolon ({xc:g},{yc:g}) bati yuzu')
    for k, (xc, yc) in enumerate(cols):
        marker(w, 6 + k, xc + COLUMN_HALF + 0.003, yc, 0.0, f'kolon ({xc:g},{yc:g}) dogu yuzu')
    marker(w, 12, X_MAX - 0.003, -1.5, math.pi, 'dogu duvari')
    marker(w, 13, X_MAX - 0.003, 1.5, math.pi, 'dogu duvari')
    marker(w, 14, X_MIN + 0.003, -1.5, 0.0, 'bati duvari')
    marker(w, 15, X_MIN + 0.003, 1.5, 0.0, 'bati duvari')


def build_racks(w):
    """Kuzeydeki raflar. Lidar ayakları, kamera raftaki kolileri görüyor."""
    for i, x0 in enumerate(RACKS_X0):
        for k in range(4):
            xl = x0 + k * RACK_LEN / 3
            for yl in (RACK_Y0, RACK_Y0 + RACK_D):
                w.box(f'rack{i}_leg{k}_{int(yl * 10)}', xl, yl, 1.5, 0.08, 0.08, 3.0, '0.1 0.3 0.7 1')
        for lvl, z in enumerate([0.15, 1.2, 2.3]):
            w.box(f'rack{i}_beam{lvl}', x0 + RACK_LEN / 2, RACK_Y0 + RACK_D / 2, z, RACK_LEN,
                  RACK_D, 0.05, '0.9 0.45 0.1 1')
            if lvl > 0:
                for b in range(5):
                    sx = random.uniform(0.4, 0.9)
                    w.box(f'rack{i}_box{lvl}_{b}', x0 + 0.6 + b * 1.25, RACK_Y0 + RACK_D / 2,
                          z + 0.275, sx, 0.7, 0.5, '0.65 0.5 0.3 1', texture=f'carton_{b % 4}')
        w.layout['racks'].append(rect(x0 + RACK_LEN / 2, RACK_Y0 + RACK_D / 2, RACK_LEN, RACK_D,
                                      label=f'RAF BLOĞU {i + 1}'))


def build_stations(w):
    """İstasyon ekipmanı (aktarıcı, şarj ünitesi), önlerindeki marker'lar ve zemin işaretleri."""
    mid = 16
    for name, kind, (x, y), yaw, _ in STATIONS:
        station = {'name': name, 'type': kind, 'x': x, 'y': y, 'yaw': yaw}
        if kind == 'transfer':
            # aktarici.STL orijini köşede, 2.0 x 1.6 m
            w.include(f'station_{name.lower()}', 'model://transfer_station', x - 1.0, -8.5, 0.0, 0.0)
            w.layout['equipment'].append(rect(x, -7.7, 2.0, 1.6, label=name, kind='transfer'))
            w.box(f'post_{name.lower()}', x, -6.88, 0.45, 0.5, 0.05, 0.9, '0.2 0.2 0.2 1')
            marker(w, mid, x, -6.85, NORTH, f'{name} onu', z=0.75)
            station['marker'] = mid
            mid += 1
            w.stand(name, x, y, yaw)
            station['load_pose'] = [x, y, STAND_RAIL_TOP]
        elif kind == 'rack':
            # raf önünde marker panosu
            w.box(f'board_{name.lower()}', x, RACK_Y0 - 0.04, 0.55, 0.5, 0.04, 0.5,
                  '0.2 0.2 0.2 1')
            w.stand(name, x, y, yaw)
            station['load_pose'] = [x, y, STAND_RAIL_TOP]
        elif kind == 'charger':
            w.box(f'charger_{name.lower()}', x, -7.6, 0.25, 0.6, 0.3, 0.5, '0.15 0.35 0.15 1')
            w.layout['equipment'].append(rect(x, -7.6, 0.6, 0.3, label='⚡', kind='charger'))
        w.layout['stations'].append(station)
        # istasyon zemin çerçevesi
        for k, (dx, dy, sx, sy) in enumerate([(0, 0.85, 1.1, 0.05), (0, -0.85, 1.1, 0.05),
                                              (0.55, 0, 0.05, 1.7), (-0.55, 0, 0.05, 1.7)]):
            c, s = math.cos(yaw - NORTH), math.sin(yaw - NORTH)
            w.floor_line(f'st_{name}_{k}', x + c * dx - s * dy, y + s * dx + c * dy,
                         sx if abs(c) > 0.5 else sy, sy if abs(c) > 0.5 else sx,
                         '0.9 0.9 0.9 1')
    # rack istasyonlarının marker'ları ayrı numaralanıyor (18-20), şarj 21-22
    for name, kind, (x, y), yaw, _ in STATIONS:
        if kind == 'rack':
            marker(w, mid, x, RACK_Y0 - 0.065, SOUTH, f'{name} panosu')
            mid += 1
    for name, kind, (x, y), yaw, _ in STATIONS:
        if kind == 'charger':
            marker(w, mid, x, -7.6 + 0.153, NORTH, f'{name} ünitesi', z=0.35)
            mid += 1
    # park yerlerinde robot güney duvarına bakıyor: açılışta global konum için duvarda marker
    for name, kind, (x, y), yaw, _ in STATIONS:
        if kind == 'parking':
            marker(w, mid, x, Y_MIN + 0.003, NORTH, f'{name} duvarı')
            mid += 1
    return mid


def build_clutter(w):
    """Palet ve koli yığınları: yolların dışında, birbirine girmeden. Hepsi statik:
    dinamik ~70 koli fiziği boşuna yoruyor, simülasyon gerçek zamanın %37'sine düşüyordu."""
    placed = []

    def free_spot(xa, xb, ya, yb, min_gap=1.8, tries=60):
        for _ in range(tries):
            x, y = random.uniform(xa, xb), random.uniform(ya, yb)
            if all(math.hypot(x - px, y - py) > min_gap for px, py in placed):
                placed.append((x, y))
                return x, y
        return None

    n = 0
    for (xa, xb, ya, yb) in CLUTTER_ZONES:
        for _ in range(3):
            spot = free_spot(xa, xb, ya, yb)
            if spot is None:
                continue
            x, y = spot
            w.include(f'pallet_{n}', 'model://pallet_plate', x - 0.8, y - 0.8, 0.0, 0.0)
            w.layout['pallets'].append(rect(x, y, 1.6, 1.6))
            cells = random.sample([(-0.4, -0.4), (0.4, -0.4), (-0.4, 0.4), (0.4, 0.4)],
                                  random.randint(1, 4))
            for s_i, (ox, oy) in enumerate(cells):
                sx, sy, sz = (random.uniform(0.4, 0.7), random.uniform(0.4, 0.7),
                              random.uniform(0.25, 0.6))
                yaw = random.uniform(-0.2, 0.2)
                w.box(f'carton_{n}_{s_i}', x + ox, y + oy, 0.021 + sz / 2, sx, sy, sz,
                      '0.65 0.45 0.28 1', yaw=yaw,
                      texture=f'carton_{(n + s_i) % 4}')
                w.layout['cartons'].append(rect(x + ox, y + oy, sx, sy, yaw))
            n += 1
    for k, (x, y) in enumerate(LOOSE_CARTONS):
        yaw = random.uniform(-0.6, 0.6)
        w.box(f'loose_carton_{k}', x, y, 0.2, 0.5, 0.4, 0.4, '0.6 0.45 0.28 1', yaw=yaw, texture=f'carton_{k % 4}')
        w.layout['cartons'].append(rect(x, y, 0.5, 0.4, yaw))
    ox, oy, sx, sy = OIL_PATCH
    w.box('oil_patch', ox, oy, 0.001, sx, sy, 0.002, '0.15 0.15 0.12 1', mu=0.05)
    w.layout['zones'].append(rect(ox, oy, sx, sy, label='YAĞLI ZEMİN', kind='hazard'))


def build_floor_marks(w):
    """Şerit kenar çizgileri, orta kesikli çizgi."""
    cx = (LANE_A_XS[0] + LANE_A_XS[-1]) / 2
    length = LANE_A_XS[-1] - LANE_A_XS[0] + 1.4
    for y in (LANE_A_Y + 1.0, LANE_B_Y - 1.0):
        w.floor_line(f'lane_edge_{int(y * 10)}', cx, y, length, 0.10)
    x = LANE_A_XS[0]
    k = 0
    while x < LANE_A_XS[-1]:
        w.floor_line(f'lane_mid_{k}', x + 0.5, (LANE_A_Y + LANE_B_Y) / 2, 1.0, 0.08,
                     '0.95 0.95 0.95 1')
        x += 2.0
        k += 1
    w.layout['lanes'].append({'name': 'A', 'y': LANE_A_Y, 'x0': LANE_A_XS[0],
                              'x1': LANE_A_XS[-1], 'dir': 1})
    w.layout['lanes'].append({'name': 'B', 'y': LANE_B_Y, 'x0': LANE_B_XS[-1],
                              'x1': LANE_B_XS[0], 'dir': -1})


def road_graph():
    """Yol ağı: düğümler + yönlü kenarlar. Kollar iki yönlü."""
    nodes, edges = {}, []
    for x in LANE_A_XS:
        nodes[f'A_{x}'] = {'x': x, 'y': LANE_A_Y, 'type': 'lane'}
    for x in LANE_B_XS:
        nodes[f'B_{x}'] = {'x': x, 'y': LANE_B_Y, 'type': 'lane'}
    for a, b in zip(LANE_A_XS, LANE_A_XS[1:]):
        edges.append([f'A_{a}', f'A_{b}'])
    for a, b in zip(LANE_B_XS, LANE_B_XS[1:]):
        edges.append([f'B_{a}', f'B_{b}'])
    edges.append([f'A_{LANE_A_XS[-1]}', f'B_{LANE_B_XS[0]}'])      # doğu dönüşü
    edges.append([f'B_{LANE_B_XS[-1]}', f'A_{LANE_A_XS[0]}'])      # batı dönüşü
    for name, kind, (x, y), yaw, link in STATIONS:
        nodes[name] = {'x': x, 'y': y, 'type': kind, 'yaw': round(yaw, 5)}
        edges.append([link, name])
        edges.append([name, link])
    return {'nodes': nodes, 'edges': edges}


def main():
    w = WorldBuilder((X_MIN, Y_MIN, X_MAX, Y_MAX))
    build_walls(w)
    build_columns(w)
    build_racks(w)
    build_stations(w)
    build_clutter(w)
    build_floor_marks(w)
    w.write_world(WORLD_OUT, WORLD, tile=SEG, light_spacing=6.0, light_height=3.8)
    w.write_marker_map(MARKER_OUT, os.path.basename(__file__))
    g = road_graph()
    write_graph(GRAPH_OUT, g['nodes'], g['edges'], os.path.basename(__file__))
    w.write_layout(LAYOUT_OUT)
    print(f'{WORLD}: {len(w.models)} model, {len(w.markers)} marker')


if __name__ == '__main__':
    main()
