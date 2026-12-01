#!/usr/bin/env python3
"""
Gazebo modellerini üretir (models/ altına):
  aruco_<id>        : beyaz kenarlı ArUco levhası (DICT_6X6_250)
  pallet_plate      : palet.STL (mm -> m)
  transfer_station  : aktarici.STL (mm -> m), yük alma/bırakma istasyonu

Marker boyutu siyah karenin kenarıdır (marker_map.yaml'daki size ile aynı olmalı).
Etrafına bir hücre genişliğinde beyaz kenar ekliyorum, kenarsız marker'ı
koyu zeminde detector bulamıyor.

  python3 generate_models.py --ids 0-59 --size 0.30
"""

import argparse
import os
import shutil

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, '..', 'models')
SRC = os.path.join(MODELS, '_src')

MODEL_CONFIG = """<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author><name>Yalçın OLGAÇ</name></author>
  <description>{desc}</description>
</model>
"""

MARKER_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="aruco_{id}">
    <static>true</static>
    <!-- Model x ekseni marker yüzeyinin normali, levha x=0 düzleminde.
         Duvara koyarken yaw = marker'ın baktığı yön. -->
    <link name="link">
      <visual name="plate">
        <pose>0 0 0 0 0 0</pose>
        <geometry><box><size>0.004 {plate} {plate}</size></box></geometry>
        <material>
          <diffuse>1 1 1 1</diffuse>
          <specular>0.05 0.05 0.05 1</specular>
          <pbr><metal>
            <albedo_map>model://aruco_{id}/materials/textures/aruco_{id}.png</albedo_map>
            <roughness>0.9</roughness>
            <metalness>0.0</metalness>
          </metal></pbr>
        </material>
      </visual>
      <collision name="col">
        <geometry><box><size>0.004 {plate} {plate}</size></box></geometry>
      </collision>
    </link>
  </model>
</sdf>
"""

MESH_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>{static}</static>
    <link name="link">
      {inertial}
      <visual name="visual">
        <geometry><mesh><uri>model://{name}/meshes/{mesh}</uri><scale>0.001 0.001 0.001</scale></mesh></geometry>
        <material><diffuse>{color}</diffuse><ambient>{color}</ambient></material>
      </visual>
      {collision}
    </link>
  </model>
</sdf>
"""


def write_marker(mid, size, px=600):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
    cells = 8  # 6x6 veri + 1 hücre siyah çerçeve
    marker_px = px * cells // (cells + 2)
    img = cv2.aruco.generateImageMarker(d, mid, marker_px)
    pad = (px - marker_px) // 2
    img = cv2.copyMakeBorder(img, pad, px - marker_px - pad, pad, px - marker_px - pad,
                             cv2.BORDER_CONSTANT, value=255)
    name = f'aruco_{mid}'
    root = os.path.join(MODELS, name)
    os.makedirs(os.path.join(root, 'materials', 'textures'), exist_ok=True)
    cv2.imwrite(os.path.join(root, 'materials', 'textures', f'{name}.png'), img)
    plate = size * (cells + 2) / cells
    with open(os.path.join(root, 'model.sdf'), 'w') as f:
        f.write(MARKER_SDF.format(id=mid, plate=f'{plate:.4f}'))
    with open(os.path.join(root, 'model.config'), 'w') as f:
        f.write(MODEL_CONFIG.format(name=name, desc=f'ArUco DICT_6X6_250 id={mid}, {size} m'))


def write_mesh_model(name, mesh, color, static, desc, mass=None, box=None, box_collision=False):
    """
    STL'den model yazar. box_collision=True ise çarpışma için mesh yerine kutu
    kullanır; mesh-mesh temas fizik motorunu çok yavaşlatıyor (palet üstünde koli gibi).
    """
    root = os.path.join(MODELS, name)
    os.makedirs(os.path.join(root, 'meshes'), exist_ok=True)
    shutil.copy(os.path.join(SRC, mesh), os.path.join(root, 'meshes', mesh))
    inertial = ''
    if mass:
        lx, ly, lz = box
        inertial = (f'<inertial><pose>{lx/2} {ly/2} {lz/2} 0 0 0</pose><mass>{mass}</mass><inertia>'
                    f'<ixx>{mass*(ly*ly+lz*lz)/12:.4f}</ixx><iyy>{mass*(lx*lx+lz*lz)/12:.4f}</iyy>'
                    f'<izz>{mass*(lx*lx+ly*ly)/12:.4f}</izz></inertia></inertial>')
    if box_collision:
        lx, ly, lz = box
        collision = (f'<collision name="collision"><pose>{lx/2} {ly/2} {lz/2} 0 0 0</pose>'
                     f'<geometry><box><size>{lx} {ly} {lz}</size></box></geometry></collision>')
    else:
        collision = ('<collision name="collision"><geometry><mesh>'
                     f'<uri>model://{name}/meshes/{mesh}</uri><scale>0.001 0.001 0.001</scale>'
                     '</mesh></geometry></collision>')
    with open(os.path.join(root, 'model.sdf'), 'w') as f:
        f.write(MESH_SDF.format(name=name, mesh=mesh, color=color, static=static,
                                inertial=inertial, collision=collision))
    with open(os.path.join(root, 'model.config'), 'w') as f:
        f.write(MODEL_CONFIG.format(name=name, desc=desc))


def parse_ids(s):
    out = []
    for part in s.split(','):
        if '-' in part:
            a, b = part.split('-')
            out += list(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--ids', default='0-59')
    ap.add_argument('--size', type=float, default=0.30)
    a = ap.parse_args()
    for i in parse_ids(a.ids):
        write_marker(i, a.size)
    write_mesh_model('pallet_plate', 'palet.STL', '0.55 0.4 0.25 1', 'true',
                     'Yük paleti (1.6 x 1.6 m)', box=(1.6, 1.6, 0.02), box_collision=True)
    write_mesh_model('transfer_station', 'aktarici.STL', '0.3 0.3 0.35 1', 'true',
                     'Yük aktarma istasyonu (2.0 x 1.6 m)')
    print('modeller yazıldı:', sorted(os.listdir(MODELS)))
