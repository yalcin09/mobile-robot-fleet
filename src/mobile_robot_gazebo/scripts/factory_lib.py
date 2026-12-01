"""
Fabrika dünyası üretimi için ortak yapı taşları.

Bir dünya üreticisi (build_factory_*.py) yerleşimi tanımlıyor; bu modül:
  - SDF parçalarını (kutu, bileşik model, include, marker, zemin) topluyor,
  - aynı anda arayüzün çizdiği plan öğelerini (layout) dolduruyor,
  - dünya / marker haritası / yol ağı / plan dosyalarını yazıyor.

Bileşik model: bir raf sırası ya da konveyör onlarca kutudan oluşuyor. Her kutu
ayrı model olunca Gazebo'da varlık sayısı ve güncelleme yükü artıyor; birbirine
bağlı statik parçaları tek modelin altında topluyorum.

Yalçın OLGAÇ
"""

import json
import math
import os
import random

import cv2
import numpy as np

TEX = 'model://factory_textures/materials/textures/'
TEX_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'models',
                       'factory_textures', 'materials', 'textures')

# Yük sehpası: robot altına girip tepsiyi kaldırarak yükü alıyor.
#   robot genişliği 0.95 m, üst yüzeyi 0.51 m; tepsi 12 cm kalkıyor
# Zemin görselleri (karo, boya çizgileri) 2. görünürlük bitinde. Filodaki robot
# sensörleri sadece 1. biti görüyor (sensors.xacro visibility_mask): yerdeki ~550
# parçayı her lidar/kamera karesinde çizmek render'ın yarısını yiyordu.
FLOOR_FLAGS = '<visibility_flags>2</visibility_flags>'

STAND_LEN = 1.7          # robot yönünde
STAND_RAIL_Y = 0.60      # ray ekseninin merkeze uzaklığı (iç açıklık 1.14 m)
STAND_RAIL_TOP = 0.56    # yük bu yüksekliğe oturuyor
STAND_RAIL_W, STAND_RAIL_T = 0.08, 0.03
MARKER_SIZE = 0.30
STATION_TYPES = ('rack', 'transfer', 'charger', 'parking', 'production', 'shipping',
                 'receiving')
STAND_TYPES = ('rack', 'transfer', 'production', 'shipping', 'receiving')


def material(color, texture=None):
    """Düz renk ya da dokulu malzeme."""
    if texture is None:
        return f'<material><diffuse>{color}</diffuse><ambient>{color}</ambient></material>'
    return ('<material><diffuse>1 1 1 1</diffuse><ambient>0.9 0.9 0.9 1</ambient>'
            '<specular>0.05 0.05 0.05 1</specular><pbr><metal>'
            f'<albedo_map>{TEX}{texture}.png</albedo_map><roughness>0.9</roughness>'
            '<metalness>0.0</metalness></metal></pbr></material>')


def rect(x, y, sx, sy, yaw=0.0, **extra):
    """Arayüz için döndürülmüş dikdörtgen tanımı."""
    d = {'x': round(x, 3), 'y': round(y, 3), 'sx': round(sx, 3), 'sy': round(sy, 3),
         'yaw': round(yaw, 4)}
    d.update(extra)
    return d


def sign_texture(name, text, bg=(40, 90, 160), fg=(255, 255, 255), size=(1024, 256)):
    """Tabela dokusu üretir (alan adları). Dosya adı döner (uzantısız)."""
    w, h = size
    img = np.full((h, w, 3), bg[::-1], np.uint8)
    cv2.rectangle(img, (8, 8), (w - 9, h - 9), (255, 255, 255), 6)
    font, scale, thick = cv2.FONT_HERSHEY_DUPLEX, 3.2, 8
    ascii_text = text.translate(str.maketrans('ÇĞİÖŞÜçğıöşü', 'CGIOSUcgiosu'))
    (tw, th), _ = cv2.getTextSize(ascii_text, font, scale, thick)
    while tw > w - 60:
        scale *= 0.9
        (tw, th), _ = cv2.getTextSize(ascii_text, font, scale, thick)
    cv2.putText(img, ascii_text, ((w - tw) // 2, (h + th) // 2), font, scale, fg[::-1], thick,
                cv2.LINE_AA)
    os.makedirs(TEX_DIR, exist_ok=True)
    cv2.imwrite(os.path.join(TEX_DIR, f'{name}.png'), img)
    return name


class Composite:
    """Tek statik model altında birden çok kutu (raf sırası, konveyör, kol...)."""

    def __init__(self, name, x, y, yaw=0.0):
        self.name, self.x, self.y, self.yaw = name, x, y, yaw
        self.parts = []
        self.footprints = []      # (dx, dy, sx, sy, yaw, z_alt, z_üst) model frame'inde
        self.k = 0

    def box(self, dx, dy, z, sx, sy, sz, color, yaw=0.0, texture=None, collide=True):
        """Model frame'inde (dx, dy, z merkez) kutu."""
        self.k += 1
        self.footprints.append((dx, dy, sx, sy, yaw, z - sz / 2, z + sz / 2))
        geo = f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
        pose = f'<pose>{dx:.3f} {dy:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>'
        col = f'<collision name="c{self.k}">{pose}{geo}</collision>' if collide else ''
        self.parts.append(f'{col}<visual name="v{self.k}">{pose}{geo}'
                          f'{material(color, texture)}</visual>')

    def cylinder(self, dx, dy, z, r, length, color, collide=True, roll=0.0, pitch=0.0):
        self.k += 1
        if abs(roll) < 1e-3 and abs(pitch) < 1e-3:          # dik silindir
            self.footprints.append((dx, dy, 2 * r, 2 * r, 0.0, z - length / 2, z + length / 2))
        else:                                               # yatık: kabaca uzunluk x çap
            self.footprints.append((dx, dy, length, 2 * r, 0.0, z - r, z + r))
        geo = f'<geometry><cylinder><radius>{r}</radius><length>{length}</length></cylinder></geometry>'
        pose = f'<pose>{dx:.3f} {dy:.3f} {z:.3f} {roll:.4f} {pitch:.4f} 0</pose>'
        col = f'<collision name="c{self.k}">{pose}{geo}</collision>' if collide else ''
        self.parts.append(f'{col}<visual name="v{self.k}">{pose}{geo}{material(color)}</visual>')

    def to_world(self, dx, dy):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * dx - s * dy, self.y + s * dx + c * dy

    def sdf(self):
        return f"""
    <model name="{self.name}">
      <static>true</static>
      <pose>{self.x:.3f} {self.y:.3f} 0 0 0 {self.yaw:.4f}</pose>
      <link name="link">
        {''.join(self.parts)}
      </link>
    </model>"""


class WorldBuilder:
    """SDF parçalarını ve arayüz yerleşim öğelerini birlikte toplar."""

    def __init__(self, bounds):
        self.bounds = bounds          # (x_min, y_min, x_max, y_max)
        self.models = []
        self.floor_visuals = []
        self.markers = []             # (id, x, y, z, yaw, not)
        self.next_marker = 0
        self.footprints = []          # dünya: (x, y, sx, sy, yaw, z_alt, z_üst), sabit harita için
        self.layout = {'bounds': list(bounds), 'walls': [], 'columns': [], 'racks': [],
                       'pallets': [], 'cartons': [], 'stations': [], 'markers': [],
                       'lanes': [], 'zones': [], 'equipment': [], 'stands': [],
                       'areas': [], 'conveyors': [], 'arms': [], 'fences': [], 'docks': []}

    def box(self, name, x, y, z, sx, sy, sz, color, yaw=0.0, mu=None, texture=None,
            collide=True):
        """Tek kutudan statik model (sürtünme katsayısı ayrı olacaksa)."""
        surface = ''
        if mu is not None:
            surface = f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>'
        geo = f'<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
        col = f'<collision name="c">{geo}{surface}</collision>' if collide else ''
        self.footprints.append((x, y, sx, sy, yaw, z - sz / 2, z + sz / 2))
        self.models.append(f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
      <link name="link">{col}<visual name="v">{geo}{material(color, texture)}</visual></link>
    </model>""")

    def add(self, composite):
        self.models.append(composite.sdf())
        c, s = math.cos(composite.yaw), math.sin(composite.yaw)
        for dx, dy, sx, sy, yaw, z0, z1 in composite.footprints:
            self.footprints.append((composite.x + c * dx - s * dy, composite.y + s * dx + c * dy,
                                    sx, sy, composite.yaw + yaw, z0, z1))

    def include(self, name, uri, x, y, z, yaw):
        self.models.append(f"""
    <include>
      <name>{name}</name>
      <uri>{uri}</uri>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose>
    </include>""")

    def marker(self, x, y, yaw, note, z=0.55, mid=None):
        """Marker koyar; id verilmezse sıradaki."""
        if mid is None:
            mid = self.next_marker
        self.next_marker = max(self.next_marker, mid + 1)
        self.include(f'aruco_{mid}', f'model://aruco_{mid}', x, y, z, yaw)
        self.markers.append((mid, x, y, z, yaw, note))
        self.layout['markers'].append({'id': mid, 'x': x, 'y': y, 'yaw': yaw})
        return mid

    def floor_line(self, name, x, y, sx, sy, color='0.95 0.75 0.05 1', yaw=0.0):
        """Zemine boyalı çizgi (sadece görsel)."""
        self.floor_visuals.append(
            f'<visual name="{name}"><pose>{x:.3f} {y:.3f} 0.0003 0 0 {yaw:.4f}</pose>'
            f'<geometry><box><size>{sx:.3f} {sy:.3f} 0.0004</size></box></geometry>'
            f'{material(color)}{FLOOR_FLAGS}</visual>')

    def floor_frame(self, name, x, y, sx, sy, color, width=0.08):
        """Zemine boyalı dikdörtgen çerçeve (alan sınırı)."""
        for k, (dx, dy, lx, ly) in enumerate([(0, sy / 2, sx, width), (0, -sy / 2, sx, width),
                                              (sx / 2, 0, width, sy), (-sx / 2, 0, width, sy)]):
            self.floor_line(f'{name}_{k}', x + dx, y + dy, lx, ly, color)

    def stand(self, name, x, y, yaw):
        """
        İstasyon noktasına, uzun ekseni robotun geliş yönünde olan dört ayaklı yük sehpası.
        Robot altına girer, tepsiyi kaldırır, yük raylardan kalkar; robot geri geri çıkar.
        Ayaklar raylarla aynı hizada ve lidar koridorunun dışında.
        """
        c = Composite(f'stand_{name.lower()}', x, y, yaw)
        leg_h = STAND_RAIL_TOP - STAND_RAIL_T
        for dx in (-STAND_LEN / 2 + 0.04, STAND_LEN / 2 - 0.04):
            for dy in (-STAND_RAIL_Y, STAND_RAIL_Y):
                c.box(dx, dy, leg_h / 2, 0.06, 0.06, leg_h, '0.25 0.25 0.28 1')
        for dy in (-STAND_RAIL_Y, STAND_RAIL_Y):
            c.box(0, dy, STAND_RAIL_TOP - STAND_RAIL_T / 2, STAND_LEN, STAND_RAIL_W,
                  STAND_RAIL_T, '0.95 0.6 0.1 1')
        self.add(c)
        self.layout['stands'].append(rect(x, y, STAND_LEN, 2 * STAND_RAIL_Y + STAND_RAIL_W, yaw,
                                          label=name))

    def floor_tiles(self, seg=4.0):
        """Dokulu beton karolar (görsel). Çarpışma için düz plane var."""
        x0, y0, x1, y1 = self.bounds
        tiles, k = [], 0
        for xi in np.arange(x0 - seg, x1 + seg, seg):
            for yi in np.arange(y0 - seg, y1 + seg, seg):
                tiles.append(f'<visual name="tile_{k}"><pose>{xi + seg / 2:.2f} {yi + seg / 2:.2f} '
                             f'-0.0005 0 0 {random.choice([0, 1.5708, 3.1416, -1.5708])}</pose>'
                             f'<geometry><box><size>{seg} {seg} 0.001</size></box></geometry>'
                             f'{material("0.5 0.5 0.5 1", f"concrete_{k % 4}")}{FLOOR_FLAGS}'
                             '</visual>')
                k += 1
        return '\n        '.join(tiles + self.floor_visuals)

    def lights(self, spacing=8.0, height=6.0, rng=16):
        x0, y0, x1, y1 = self.bounds
        out = []
        rng = max(rng, spacing * 1.6)
        for i, x in enumerate(np.arange(x0 + spacing / 2, x1, spacing)):
            for j, y in enumerate(np.arange(y0 + spacing / 2, y1, spacing)):
                out.append(f"""
    <light name="lamp_{i}_{j}" type="point">
      <pose>{x:.1f} {y:.1f} {height} 0 0 0</pose>
      <diffuse>0.5 0.5 0.46 1</diffuse><specular>0.1 0.1 0.1 1</specular>
      <attenuation><range>{rng}</range><constant>0.3</constant><linear>{0.64 / spacing:.3f}</linear><quadratic>{2.0 / spacing ** 2:.4f}</quadratic></attenuation>
      <cast_shadows>false</cast_shadows>
    </light>""")
        return ''.join(out)

    def write_world(self, path, world_name, step=0.004, tile=4.0, light_spacing=8.0,
                    light_height=6.0):
        x0, y0, x1, y1 = self.bounds
        size = f'{x1 - x0 + 20} {y1 - y0 + 20}'
        world = f"""<?xml version="1.0"?>
<!-- Bu dosya scripts/ altındaki fabrika üreticisiyle üretildi, elle düzenleme. -->
<sdf version="1.9">
  <world name="{world_name}">
    <!-- 4 ms: diferansiyel sürüş için yeterli, fizik yükünü yarıya indiriyor -->
    <physics name="sim" type="ignored">
      <max_step_size>{step}</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <scene>
      <ambient>0.45 0.45 0.45 1</ambient>
      <background>0.7 0.7 0.7 1</background>
      <shadows>false</shadows>
    </scene>
    <light name="sun" type="directional">
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.5 0.5 0.5 1</diffuse><specular>0.1 0.1 0.1 1</specular>
      <direction>-0.4 0.2 -1</direction>
      <cast_shadows>false</cast_shadows>
    </light>
{self.lights(light_spacing, light_height)}

    <model name="floor">
      <static>true</static>
      <pose>{(x0 + x1) / 2} {(y0 + y1) / 2} 0 0 0 0</pose>
      <link name="link">
        <collision name="c">
          <geometry><plane><normal>0 0 1</normal><size>{size}</size></plane></geometry>
          <surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface>
        </collision>
      </link>
    </model>
    <model name="floor_visual">
      <static>true</static>
      <link name="link">
        {self.floor_tiles(tile)}
      </link>
    </model>
{''.join(self.models)}
  </world>
</sdf>
"""
        with open(path, 'w') as f:
            f.write(world)

    def write_marker_map(self, path, source):
        with open(path, 'w') as f:
            f.write(f'# Marker haritası. scripts/{source} üretiyor.\n')
            f.write('# position: marker merkezi [x, y, z] (map)\n')
            f.write('# orientation: marker gövde çerçevesi [qx, qy, qz, qw], x ekseni = yüzey normali\n')
            f.write('# size: siyah karenin kenarı (m)\n\nmarkers:\n')
            for (mid, x, y, z, yaw, note) in sorted(self.markers):
                f.write(f'  - id: {mid}   # {note}\n')
                f.write(f'    position: [{x:.4f}, {y:.4f}, {z:.3f}]\n')
                f.write(f'    orientation: [0.0, 0.0, {math.sin(yaw / 2):.6f}, {math.cos(yaw / 2):.6f}]\n')
                f.write(f'    size: {MARKER_SIZE}\n')

    def write_layout(self, path):
        with open(path, 'w') as f:
            json.dump(self.layout, f, indent=1, ensure_ascii=False)
        self.write_static_map(os.path.splitext(path)[0].replace('_layout', '') + '_static.npz')

    def write_static_map(self, path, res=0.05, band=(0.12, 0.65)):
        """
        Lidar yüksekliğinde görünen sabit yapı ızgarası: dünyadaki her kutu/silindirin
        dikey aralığı band ile kesişiyorsa ayak izi işaretleniyor. Robotların algısı bu
        haritada olmayan noktaları "bilinmeyen nesne" sayıyor; yerleşim dosyasında kaydı
        olmayan pano, direk, tabela ayağı da böylece atlanmıyor.
        """
        import numpy as np
        x0, y0, x1, y1 = self.bounds
        for fx, fy, sx, sy, *_ in self.footprints:
            r = math.hypot(sx, sy) / 2
            x0, x1 = min(x0, fx - r), max(x1, fx + r)
            y0, y1 = min(y0, fy - r), max(y1, fy + r)
        x0, y0, x1, y1 = x0 - 1.0, y0 - 1.0, x1 + 1.0, y1 + 1.0
        w, h = int((x1 - x0) / res) + 1, int((y1 - y0) / res) + 1
        grid = np.zeros((h, w), dtype=np.uint8)
        for fx, fy, sx, sy, yaw, z0, z1 in self.footprints:
            if z1 < band[0] or z0 > band[1] or sx * sy > 400.0:   # zemin plakası vb. değil
                continue
            r = math.hypot(sx, sy) / 2
            gx, gy = np.meshgrid(np.arange(fx - r, fx + r + res, res / 2),
                                 np.arange(fy - r, fy + r + res, res / 2))
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy = gx - fx, gy - fy
            inside = (np.abs(dx * c + dy * s) <= sx / 2) & (np.abs(-dx * s + dy * c) <= sy / 2)
            cols = ((gx[inside] - x0) / res).astype(int)
            rows = ((gy[inside] - y0) / res).astype(int)
            ok = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
            grid[rows[ok], cols[ok]] = 1
        np.savez_compressed(path, grid=grid, origin=np.array([x0, y0]), resolution=res)


def write_graph(path, nodes, edges, source, zones=()):
    """
    Yol ağı dosyası. nodes: ad -> {x, y, type, [yaw]}, edges: [nereden, nereye],
    zones: varsayılan plan bölgeleri [{name, type, polygon, [speed]}].
    """
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        f.write(f'# Fabrika yol ağı. scripts/{source} üretiyor, elle düzenleme.\n')
        f.write('# edges yönlü: [nereden, nereye]\n\nnodes:\n')
        for name, n in nodes.items():
            extra = f", yaw: {round(n['yaw'], 5)}" if 'yaw' in n else ''
            f.write(f"  {name}: {{x: {n['x']}, y: {n['y']}, type: {n['type']}{extra}}}\n")
        f.write('\nedges:\n')
        for a, b in edges:
            f.write(f'  - [{a}, {b}]\n')
        if zones:
            f.write('\nzones:\n')
            for z in zones:
                poly = ', '.join(f'[{x}, {y}]' for x, y in z['polygon'])
                speed = f", speed: {z['speed']}" if 'speed' in z else ''
                f.write(f"  - {{name: {z['name']}, type: {z['type']}, polygon: [{poly}]{speed}}}\n")
