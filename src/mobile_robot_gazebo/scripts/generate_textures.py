#!/usr/bin/env python3
"""
Fabrika dünyası için prosedürel dokular üretir:
  models/factory_textures/materials/textures/*.png

Görsel odometri (VIO) köşe/özellik noktası takip ediyor; düz renkli yüzeylerde
takip edecek bir şey kalmıyor ve takip sürekli kopuyordu. Gerçek fabrikadaki gibi
lekeli beton, panel duvar, etiketli koli ve uyarı bantlı kolon dokuları üretiyorum.
Rastgelelik sabit tohumla, her çalıştırmada aynı dokular çıkıyor.

  python3 generate_textures.py

Yalçın OLGAÇ
"""

import os

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'models', 'factory_textures', 'materials', 'textures')
RNG = np.random.default_rng(11)

MODEL_CONFIG = """<?xml version="1.0"?>
<model>
  <name>factory_textures</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author><name>Yalçın OLGAÇ</name></author>
  <description>Fabrika dünyası dokuları (sadece kaynak, tek başına model değil)</description>
</model>
"""
MODEL_SDF = """<?xml version="1.0"?>
<sdf version="1.9"><model name="factory_textures"><static>true</static><link name="l"/></model></sdf>
"""


def smooth_noise(size, scale, amplitude):
    """Kaba gürültüyü büyütüp yumuşatarak doğal görünümlü leke dokusu üretir."""
    small = RNG.normal(0, 1, (max(2, size // scale), max(2, size // scale))).astype(np.float32)
    big = cv2.resize(small, (size, size), interpolation=cv2.INTER_CUBIC)
    return big * amplitude


def concrete(size=1024):
    """Lekeli, çatlaklı beton zemin."""
    base = np.full((size, size), 128.0, np.float32)
    for scale, amp in ((256, 14), (64, 9), (16, 6), (4, 5)):
        base += smooth_noise(size, scale, amp)
    base += RNG.normal(0, 7, (size, size))                        # agrega/kum
    for _ in range(RNG.integers(4, 9)):                           # yağ/lastik lekeleri
        c = tuple(int(v) for v in RNG.integers(0, size, 2))
        axes = tuple(int(v) for v in RNG.integers(20, 140, 2))
        stain = np.zeros_like(base)
        cv2.ellipse(stain, c, axes, float(RNG.uniform(0, 180)), 0, 360, 1.0, -1)
        stain = cv2.GaussianBlur(stain, (0, 0), 15)
        base -= stain * RNG.uniform(15, 45)
    for _ in range(RNG.integers(2, 5)):                           # çatlaklar
        p = RNG.integers(0, size, 2).astype(float)
        ang = RNG.uniform(0, 2 * np.pi)
        for _ in range(RNG.integers(20, 60)):
            ang += RNG.normal(0, 0.4)
            q = p + 8 * np.array([np.cos(ang), np.sin(ang)])
            cv2.line(base, tuple(int(v) for v in p), tuple(int(v) for v in q), 70, 1)
            p = q
    for _ in range(RNG.integers(40, 90)):                         # ufak döküntü
        c = tuple(int(v) for v in RNG.integers(0, size, 2))
        cv2.circle(base, c, int(RNG.integers(1, 4)), float(RNG.uniform(60, 200)), -1)
    img = np.clip(base, 0, 255).astype(np.uint8)
    return cv2.merge([img, img, (img * 0.98).astype(np.uint8)])


def wall_panel(size=1024, sign=None):
    """Dikey oluklu sac panel, perçin sırası, bazen işaret levhası."""
    img = np.full((size, size, 3), (178, 182, 176), np.uint8).astype(np.float32)
    x = np.arange(size)
    corr = (np.sin(x / size * 2 * np.pi * 24) * 18)[None, :, None]
    img += corr
    img += smooth_noise(size, 128, 8)[:, :, None]
    for y in (int(size * 0.08), int(size * 0.92)):                # yatay bant + perçin
        cv2.rectangle(img, (0, y - 10), (size, y + 10), (120, 125, 120), -1)
        for xr in range(20, size, 64):
            cv2.circle(img, (xr, y), 5, (70, 70, 70), -1)
    for _ in range(RNG.integers(2, 6)):                           # pas/kir izi
        c = (int(RNG.integers(0, size)), int(RNG.integers(size // 2, size)))
        streak = np.zeros((size, size), np.float32)
        cv2.line(streak, c, (c[0], size), 1.0, int(RNG.integers(8, 30)))
        streak = cv2.GaussianBlur(streak, (0, 0), 9)
        img -= streak[:, :, None] * np.array([40, 55, 70], np.float32)
    if sign:
        text, bg, fg = sign
        x0, y0 = int(size * 0.3), int(size * 0.3)
        cv2.rectangle(img, (x0, y0), (x0 + 420, y0 + 200), bg, -1)
        cv2.rectangle(img, (x0, y0), (x0 + 420, y0 + 200), (30, 30, 30), 6)
        cv2.putText(img, text, (x0 + 30, y0 + 135), cv2.FONT_HERSHEY_SIMPLEX, 3.0, fg, 10,
                    cv2.LINE_AA)
    return np.clip(img, 0, 255).astype(np.uint8)


def carton(size=512, idx=0):
    """Bantlı, etiketli karton koli yüzü."""
    tone = np.array([70, 125, 170], np.float32) + RNG.normal(0, 8, 3)
    img = np.ones((size, size, 3), np.float32) * tone
    img += smooth_noise(size, 64, 10)[:, :, None]
    for y in range(0, size, 6):                                   # oluklu karton izi
        img[y, :, :] -= 6
    cv2.rectangle(img, (size // 2 - 40, 0), (size // 2 + 40, size), (150, 175, 190), -1)
    lx, ly = int(RNG.integers(40, 200)), int(RNG.integers(260, 360))
    cv2.rectangle(img, (lx, ly), (lx + 220, ly + 120), (245, 245, 245), -1)
    for i in range(30):                                           # barkod
        if RNG.random() < 0.6:
            xb = lx + 15 + i * 6
            cv2.rectangle(img, (xb, ly + 15), (xb + int(RNG.integers(1, 4)), ly + 75), (20, 20, 20), -1)
    cv2.putText(img, f'PN-{1000 + idx * 37}', (lx + 15, ly + 105), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                (30, 30, 30), 2, cv2.LINE_AA)
    cv2.putText(img, 'THIS SIDE UP', (30, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (40, 40, 160), 3,
                cv2.LINE_AA)
    return np.clip(img, 0, 255).astype(np.uint8)


def column(size=1024, label='C1'):
    """Alt kısmı sarı-siyah uyarı bantlı, üstü numaralı kolon yüzeyi."""
    img = np.full((size, size, 3), (165, 168, 170), np.float32)
    img += smooth_noise(size, 128, 10)[:, :, None]
    band = size // 4
    for k in range(-size, size * 2, 80):
        pts = np.array([[k, size], [k + 40, size], [k + 40 + band, size - band],
                        [k + band, size - band]], np.int32)
        cv2.fillPoly(img, [pts], (20, 20, 20))
    stripe = img[size - band:, :, :]
    mask = np.all(stripe > 100, axis=2)
    stripe[mask] = (0, 200, 250)
    cv2.putText(img, label, (size // 2 - 150, size // 3), cv2.FONT_HERSHEY_SIMPLEX, 6.0,
                (40, 40, 40), 18, cv2.LINE_AA)
    return np.clip(img, 0, 255).astype(np.uint8)


def write(name, img):
    cv2.imwrite(os.path.join(OUT, name + '.png'), img)


def main():
    os.makedirs(OUT, exist_ok=True)
    root = os.path.abspath(os.path.join(OUT, '..', '..'))
    with open(os.path.join(root, 'model.config'), 'w') as f:
        f.write(MODEL_CONFIG)
    with open(os.path.join(root, 'model.sdf'), 'w') as f:
        f.write(MODEL_SDF)

    for i in range(4):
        write(f'concrete_{i}', concrete())
    signs = [None, ('ZONE A', (0, 180, 255), (20, 20, 20)), None,
             ('EXIT', (40, 150, 40), (255, 255, 255)), None, ('NO 12', (200, 80, 30), (255, 255, 255))]
    for i, sign in enumerate(signs):
        write(f'wall_{i}', wall_panel(sign=sign))
    for i in range(4):
        write(f'carton_{i}', carton(idx=i))
    for i in range(6):
        write(f'column_{i}', column(label=f'C{i + 1}'))
    print('dokular yazıldı:', sorted(os.listdir(OUT)))


if __name__ == '__main__':
    main()
