#!/usr/bin/env python3
"""
Arayüz için robot ve yük ikonlarını üretir (resources/):

  robot_top.png   robotun kuşbakışı görüntüsü, CAD mesh'lerinden render edildi.
                  Gri tonlu gölgeli + saydam arka plan; arayüz duruma göre renklendiriyor.
  robot_mask.png  gövde maskesi (renklendirme için)
  load_top.png    palet + koli, yukarıdan

Mesh'ler URDF'teki konumlarına yerleştirilip yukarıdan ortografik olarak
z-buffer ile çiziliyor, yüzey normaline göre gölgeleniyor. Robot +x yönüne
(sağa) bakıyor, ölçek SCALE piksel/metre.

  python3 render_icons.py

Yalçın OLGAÇ
"""

import os
import struct

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MESHES = os.path.join(HERE, '..', '..', 'mobile_robot_description', 'meshes')
OUT = os.path.join(HERE, '..', 'resources')
SCALE = 200                    # piksel / metre
LIGHT = np.array([-0.35, 0.45, 0.82])
LIGHT /= np.linalg.norm(LIGHT)

# (mesh, base_link'e göre xyz, rpy, renk 0-1) - body.xacro ile aynı
PARTS = [
    ('base_link.STL', (0, 0, 0), (0, 0, 0), 0.80),
    ('leftWheelLink.STL', (0, 0.331235, 0.037), (np.pi / 2, 0, 0), 0.25),
    ('rightWheelLink.STL', (0, -0.331235, 0.037), (np.pi / 2, 0, 0), 0.25),
    ('frontCasterLink.STL', (0.5, 0, -0.04875), (0, 0, 0), 0.5),
    ('backCasterLink.STL', (-0.5, 0, -0.04875), (0, 0, 0), 0.5),
    ('outerBodyLink.STL', (0.56025, 0, 0.19001), (0, 0, 0), 0.92),
    ('trayLink.STL', (0, 0, 0.41), (0, 0, 0), 0.70),
]


def read_stl(path):
    data = open(path, 'rb').read()
    if data[:5] == b'solid' and b'facet' in data[:300]:
        v = [list(map(float, l.split()[1:])) for l in data.decode().splitlines()
             if l.strip().startswith('vertex')]
        return np.array(v, np.float64).reshape(-1, 3, 3)
    n = struct.unpack('<I', data[80:84])[0]
    rec = np.frombuffer(data[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return rec['v'].reshape(-1, 3, 3).astype(np.float64)


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def to_px(x, y, x0, y1):
    return int(round((x - x0) * SCALE)), int(round((y1 - y) * SCALE))


def add_details(img, mask, x0, y1):
    """
    Kuşbakışında ön/arka ayırt edilsin diye: önde sensör başlığı (stereo kamera +
    lidar penceresi), tepsi üstünde yön oku, tepsi kenar çizgisi.
    """
    out = img.copy()
    # tepsi kenarı (1.3 x 0.75 m)
    a, b = to_px(-0.62, 0.36, x0, y1), to_px(0.62, -0.36, x0, y1)
    cv2.rectangle(out, a, b, 0.55, 2)
    # yön oku
    pts = np.array([to_px(0.35, 0, x0, y1), to_px(0.05, 0.16, x0, y1), to_px(0.12, 0, x0, y1),
                    to_px(0.05, -0.16, x0, y1)], np.int32)
    cv2.fillPoly(out, [pts], 0.45)
    # sensör başlığı: kamera gövdesi + iki IR lens + lidar penceresi
    a, b = to_px(0.69, 0.10, x0, y1), to_px(0.76, -0.10, x0, y1)
    cv2.rectangle(out, a, b, 0.12, -1)
    for yy in (0.0475, -0.0475):
        cv2.circle(out, to_px(0.735, yy, x0, y1), 3, 0.6, -1)
    cv2.ellipse(out, to_px(0.66, 0, x0, y1), (8, 26), 0, 0, 360, 0.2, -1)
    out[~mask] = 0
    return out


def render_robot():
    tris, shades = [], []
    for mesh, xyz, rpy, tone in PARTS:
        t = read_stl(os.path.join(MESHES, mesh)) @ rpy_matrix(*rpy).T + np.array(xyz)
        tris.append(t)
        shades.append(np.full(len(t), tone))
    tris, shades = np.concatenate(tris), np.concatenate(shades)
    xs, ys = tris[..., 0], tris[..., 1]
    x0, x1, y0, y1 = xs.min() - 0.03, xs.max() + 0.03, ys.min() - 0.03, ys.max() + 0.03
    w, h = int((x1 - x0) * SCALE), int((y1 - y0) * SCALE)
    zbuf = np.full((h, w), -np.inf)
    img = np.zeros((h, w))
    for tri, tone in zip(tris, shades):
        n = np.cross(tri[1] - tri[0], tri[2] - tri[0])
        norm = np.linalg.norm(n)
        if norm < 1e-12:
            continue
        n /= norm
        if n[2] < 0:
            n = -n
        px = (tri[:, 0] - x0) * SCALE
        py = (y1 - tri[:, 1]) * SCALE          # görüntüde y aşağı
        bx0, bx1 = int(max(0, px.min())), int(min(w - 1, px.max() + 1))
        by0, by1 = int(max(0, py.min())), int(min(h - 1, py.max() + 1))
        if bx1 < bx0 or by1 < by0:
            continue
        gx, gy = np.meshgrid(np.arange(bx0, bx1 + 1) + 0.5, np.arange(by0, by1 + 1) + 0.5)
        d = (py[1] - py[2]) * (px[0] - px[2]) + (px[2] - px[1]) * (py[0] - py[2])
        if abs(d) < 1e-9:
            continue
        a = ((py[1] - py[2]) * (gx - px[2]) + (px[2] - px[1]) * (gy - py[2])) / d
        b = ((py[2] - py[0]) * (gx - px[2]) + (px[0] - px[2]) * (gy - py[2])) / d
        c = 1 - a - b
        inside = (a >= 0) & (b >= 0) & (c >= 0)
        if not inside.any():
            continue
        z = a * tri[0, 2] + b * tri[1, 2] + c * tri[2, 2]
        sub_z = zbuf[by0:by1 + 1, bx0:bx1 + 1]
        upd = inside & (z > sub_z)
        sub_z[upd] = z[upd]
        shade = tone * (0.35 + 0.65 * max(0.0, float(n @ LIGHT)))
        img[by0:by1 + 1, bx0:bx1 + 1][upd] = shade
    mask = np.isfinite(zbuf)
    img = add_details(img, mask, x0, y1)
    # kenarlara ince kontur: ikonda gövde sınırı net görünsün
    edge = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8)) > 0
    gray = (np.clip(img, 0, 1) * 255).astype(np.uint8)
    gray[edge] = 40
    rgba = cv2.merge([gray, gray, gray, (mask * 255).astype(np.uint8)])
    cv2.imwrite(os.path.join(OUT, 'robot_top.png'), rgba)
    cv2.imwrite(os.path.join(OUT, 'robot_mask.png'), (mask * 255).astype(np.uint8))
    # base_footprint'in ikondaki yeri ve ölçek: arayüz ikonu doğru yere oturtsun
    with open(os.path.join(OUT, 'robot_top.txt'), 'w') as f:
        f.write(f'scale {SCALE}\norigin_px {-x0 * SCALE:.1f} {y1 * SCALE:.1f}\n')
    return w, h


def render_load():
    """Palet (ahşap lata) + üstünde etiketli koli, yukarıdan."""
    s = int(1.0 * SCALE)
    img = np.zeros((int(0.8 * SCALE), s, 4), np.uint8)
    h = img.shape[0]
    for k in range(5):                                     # palet lataları
        y = int(k * (h - 18) / 4)
        cv2.rectangle(img, (0, y), (s - 1, y + 17), (60, 105, 150, 255), -1)
        cv2.rectangle(img, (0, y), (s - 1, y + 17), (40, 70, 100, 255), 1)
    m = int(0.1 * SCALE)
    cv2.rectangle(img, (m, m // 2), (s - m, h - m // 2), (70, 140, 190, 255), -1)    # koli
    cv2.rectangle(img, (m, m // 2), (s - m, h - m // 2), (40, 85, 120, 255), 3)
    cv2.rectangle(img, (s // 2 - 12, m // 2), (s // 2 + 12, h - m // 2), (150, 180, 200, 255), -1)
    cv2.rectangle(img, (m + 12, h - m // 2 - 45), (m + 80, h - m // 2 - 10), (245, 245, 245, 255), -1)
    for i in range(10):
        cv2.line(img, (m + 16 + i * 6, h - m // 2 - 40), (m + 16 + i * 6, h - m // 2 - 22),
                 (20, 20, 20, 255), 1 + i % 2)
    cv2.imwrite(os.path.join(OUT, 'load_top.png'), img)


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    w, h = render_robot()
    render_load()
    print(f'robot_top.png {w}x{h}, load_top.png')
