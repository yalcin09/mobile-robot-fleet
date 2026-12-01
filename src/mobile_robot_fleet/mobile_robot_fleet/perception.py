"""
Filonun lidar taramalarından sahadaki bilinmeyen nesneler (insan, engel).

Her robot kendi taramasını kendi o anki pozuyla işleyip gördüğü insan/engelleri
yayınlıyor (robot_agent); arayüz bunları birleştirip çiziyor. Simülasyonun bildiği
konumlar kullanılmıyor: gerçek sistemde merkez de ancak robotların gördüğünü bilir.

  1. Her robotun taraması harita çerçevesinde (robot pozu + lidar konumu).
  2. Fabrikanın sabit yapısına (dünyadan üretilen lidar yüksekliği ızgarası: duvar,
     kolon, raf, sehpa ayağı, pano, direk...) ve diğer robotlara denk gelen noktalar
     atılıyor.
  3. Kalan noktalar kümeleniyor. İki küçük kümenin bacak arası mesafede yan yana
     olması (bacak çifti) "insan"; tek küçük küme "olası insan" (bir bacak öbürünü
     kapatıyor); büyük küme "engel".
  4. Tespitler zaman içinde birleştiriliyor; bir nesne ancak bir robot onu görmeye
     devam ettikçe haritada kalıyor, görünmez olunca solup siliniyor.

Kamera ile sınıflandırma (RGB + nesne tespit modeli) bunun üstüne eklenebilir;
filoda şu an kamera sadece marker için.

Yalçın OLGAÇ
"""

import math

import numpy as np

STATIC_MARGIN = 0.25        # m, sabit yapı kenarına bu kadar yakın nokta yapıya ait
ROBOT_HALF = (0.88, 0.58)   # m, robot ayak izi yarı boyları (+ pay): gövde noktalarını sil
COLLINEAR_RMS = 0.012       # m, iki küme tek doğruya bu kadar iyi oturuyorsa düz yüzey
CLUSTER_GAP = 0.13          # m, aynı kümedeki komşu noktalar arası en fazla (iki bacak ayrı kalsın)
LEG_MAX = 0.3               # m, bacak kümesinin en büyük boyutu
LEG_PAIR = (0.1, 0.6)       # m, iki bacak merkezi arası
PERSON_TTL = 1.5            # s, görülmeyen insan bu kadar sonra silinir
OBJECT_TTL = 6.0            # s, görülmeyen engel
MATCH_DIST = 0.8            # m, yeni tespit eski izle bu kadar yakınsa aynı nesne


class StaticMap:
    """
    Lidar yüksekliğindeki sabit yapı ızgarası (fabrika üreticisi dünyadan üretiyor:
    config/<dünya>_static.npz). Kenarları STATIC_MARGIN kadar genişletiliyor: robot
    konumundaki birkaç santimlik hata duvar yüzeyini "nesne" yapmasın.
    """

    def __init__(self, grid, origin, resolution, margin=STATIC_MARGIN):
        self.res = float(resolution)
        self.origin = (float(origin[0]), float(origin[1]))
        g = np.asarray(grid, dtype=bool)
        k = int(round(margin / self.res))
        if k > 0:                               # kare genişletme (ikili dilation)
            pad = np.pad(g, k)
            out = np.zeros_like(g)
            for dy in range(-k, k + 1):
                for dx in range(-k, k + 1):
                    out |= pad[k + dy:k + dy + g.shape[0], k + dx:k + dx + g.shape[1]]
            g = out
        self.grid = g
        self.h, self.w = g.shape

    @classmethod
    def from_file(cls, path, margin=STATIC_MARGIN):
        d = np.load(path)
        return cls(d['grid'], d['origin'], float(d['resolution']), margin)

    def is_static(self, xy):
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        cols = np.floor((xy[:, 0] - self.origin[0]) / self.res).astype(int)
        rows = np.floor((xy[:, 1] - self.origin[1]) / self.res).astype(int)
        out = np.ones(len(xy), dtype=bool)                  # harita dışı: yapı say
        ok = (rows >= 0) & (rows < self.h) & (cols >= 0) & (cols < self.w)
        out[ok] = self.grid[rows[ok], cols[ok]]
        return out


def scan_to_map(ranges, angle_min, angle_inc, pose, lidar_offset=(0.71, 0.0), max_range=12.0,
                step=1):
    """LaserScan -> harita noktaları (numpy Nx2)."""
    r = np.asarray(ranges, dtype=float)[::step]
    a = angle_min + np.arange(0, len(ranges), step)[:len(r)] * angle_inc
    ok = np.isfinite(r) & (r > 0.12) & (r < max_range)
    r, a = r[ok], a[ok]
    x, y, yaw = pose
    lx = lidar_offset[0] + r * np.cos(a)
    ly = lidar_offset[1] + r * np.sin(a)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack([x + lx * c - ly * s, y + lx * s + ly * c])


def clusters(points, gap=CLUSTER_GAP):
    """Tarama sırasındaki noktaları ardışık komşuluk ile kümele (lidar sırası korunuyor)."""
    out, cur = [], []
    for p in points:
        if cur and math.hypot(p[0] - cur[-1][0], p[1] - cur[-1][1]) > gap:
            out.append(np.array(cur))
            cur = []
        cur.append(p)
    if cur:
        out.append(np.array(cur))
    return [c for c in out if len(c) >= 2]


def _line_rms(points):
    """Noktaların en iyi doğruya uzaklıklarının RMS'i (PCA)."""
    c = points - points.mean(axis=0)
    if len(c) < 3:
        return 0.0
    _, sv, _ = np.linalg.svd(c, full_matrices=False)
    return float(sv[-1] / math.sqrt(len(c)))


def classify(cluster_list):
    """
    Kümelerden tespitler: [(tür, x, y, boyut_x, boyut_y)], tür insan|olası_insan|engel.
    Bacak çifti: iki küçük küme bacak arası mesafede ve tek bir düz yüzeyin parçası
    değil (bir kutunun ön yüzü ortası kapanınca iki uç parça bacak gibi görünüyordu).
    """
    small, dets = [], []
    for c in cluster_list:
        size = np.ptp(c, axis=0)
        center = c.mean(axis=0)
        if max(size) <= LEG_MAX:
            small.append((center, c))
        else:
            dets.append(('engel', float(center[0]), float(center[1]),
                         float(max(size[0], 0.3)), float(max(size[1], 0.3))))
    used = set()
    for i, (a, pa) in enumerate(small):
        if i in used:
            continue
        best = None
        for j in range(i + 1, len(small)):
            if j in used:
                continue
            b, pb = small[j]
            d = math.hypot(*(b - a))
            if not LEG_PAIR[0] <= d <= LEG_PAIR[1]:
                continue
            if _line_rms(np.vstack([pa, pb])) < COLLINEAR_RMS:
                continue                    # aynı düz yüzeyin iki parçası
            if best is None or d < best[0]:
                best = (d, j)
        if best is not None:
            used.update((i, best[1]))
            m = (a + small[best[1]][0]) / 2
            dets.append(('insan', float(m[0]), float(m[1]), 0.5, 0.5))
        else:
            dets.append(('olası_insan', float(a[0]), float(a[1]), 0.4, 0.4))
    return dets


class Tracker:
    """
    Tespitleri zaman içinde birleştirir; görülmeyen nesne TTL sonunda düşer. Tür son
    tespitlerin çoğunluğuyla belirleniyor (tek bir yanlış karede etiket değişmiyor).
    """

    def __init__(self, votes=8):
        self.tracks = []        # dict: kind, x, y, sx, sy, seen, by, hits, votes
        self.votes = votes

    def update(self, now, detections, robot):
        for kind, x, y, sx, sy in detections:
            best, bd = None, MATCH_DIST
            for t in self.tracks:
                d = math.hypot(t['x'] - x, t['y'] - y)
                if d < bd:
                    best, bd = t, d
            if best is None:
                self.tracks.append({'kind': kind, 'x': x, 'y': y, 'sx': sx, 'sy': sy,
                                    'seen': now, 'by': robot, 'hits': 1, 'votes': [kind]})
                continue
            a = 0.5
            best['x'] += a * (x - best['x'])
            best['y'] += a * (y - best['y'])
            best['votes'] = (best['votes'] + [kind])[-self.votes:]
            counts = {k: best['votes'].count(k) for k in set(best['votes'])}
            # eşitlikte daha temkinli olan (insan) seçilsin
            order = {'insan': 0, 'olası_insan': 1, 'engel': 2}
            best['kind'] = min(counts, key=lambda k: (-counts[k], order[k]))
            best['sx'], best['sy'] = max(best['sx'] * 0.8, sx), max(best['sy'] * 0.8, sy)
            best['seen'], best['by'] = now, robot
            best['hits'] += 1

    def alive(self, now):
        keep = []
        for t in self.tracks:
            ttl = OBJECT_TTL if t['kind'] == 'engel' else PERSON_TTL
            if now - t['seen'] < ttl:
                keep.append(t)
        self.tracks = keep
        # tek karede görülüp kaybolan gürültüyü gösterme
        return [t for t in keep if t['hits'] >= 2]


def in_footprint(pts, pose, half=ROBOT_HALF):
    """Noktalar (Nx2) verilen robot pozunun ayak izi dikdörtgeninde mi?"""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = pts[:, 0] - x, pts[:, 1] - y
    return (np.abs(dx * c + dy * s) < half[0]) & (np.abs(-dx * s + dy * c) < half[1])


def detect(points_map, static, robots, own):
    """
    Bir robotun haritadaki tarama noktalarından tespitler. robots / own: (x, y, yaw)
    pozlar; gövde noktaları ayak izi dikdörtgeniyle siliniyor. (Eskiden merkez etrafında
    0.95 m'lik daire kesiyordum; robot bir kutuya yaklaşınca kutunun ön yüzünün ortası
    da siliniyor, kalan iki uç parça bacak çifti gibi "insan" görünüyordu.)
    """
    pts = np.asarray(points_map, dtype=float).reshape(-1, 2)
    if len(pts) == 0:
        return []
    keep = ~static.is_static(pts)
    for pose in list(robots) + [own]:
        if len(pose) == 2:                      # yönü bilinmiyor: güvenli tarafta daire
            keep &= np.hypot(pts[:, 0] - pose[0], pts[:, 1] - pose[1]) > ROBOT_HALF[0] + 0.1
        else:
            keep &= ~in_footprint(pts, pose)
    return classify(clusters(pts[keep]))
