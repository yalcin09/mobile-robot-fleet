"""
Lidar taramasını bilinen sabit haritaya oturtarak mutlak konum ölçümü.

Marker'lar sadece belirli noktalarda; aralarında global EKF'nin belirsizliği büyüyor
ve uzun şeritte robot "lokalizasyon güvenilmez" deyip duruyordu. Fabrikanın sabit
yapısı (duvar, kolon, raf, sehpa ayağı) ise neredeyse her yerden görünüyor.

Yöntem (olabilirlik alanı + ızgara arama, AMCL'nin ölçüm modeli gibi):
  - Sabit ızgaradan her hücrenin en yakın engele uzaklığı (distance transform).
  - Bir pozun puanı: tarama noktalarının bu alandaki exp(-d² / 2σ²) ortalaması.
  - Tahmin edilen pozun çevresinde (x, y, yaw) ızgarasında en iyi puan aranıyor.
  - Belirsizlik, puanların yumuşatılmış dağılımından (ağırlıklı kovaryans): uzun
    koridorda boyuna yönde puan düz olduğundan o yönde belirsizlik kendiliğinden büyük.

Yalçın OLGAÇ
"""

import math

import numpy as np


class MapMatcher:

    def __init__(self, grid, origin, resolution, sigma=0.08, search_xy=0.4, step_xy=0.05,
                 search_yaw=math.radians(4.0), step_yaw=math.radians(1.0), temperature=0.01,
                 min_score=0.35, min_points=40):
        from scipy.ndimage import distance_transform_edt
        g = np.asarray(grid, dtype=bool)
        self.res = float(resolution)
        self.origin = np.asarray(origin, dtype=float)
        # her hücrenin en yakın sabit yapıya uzaklığı [m]
        dist = distance_transform_edt(~g) * self.res
        self.field = np.exp(-dist ** 2 / (2 * sigma ** 2)).astype(np.float32)
        self.h, self.w = g.shape
        r = np.arange(-search_xy, search_xy + 1e-9, step_xy)
        a = np.arange(-search_yaw, search_yaw + 1e-9, step_yaw)
        self.dx, self.dy, self.dyaw = (v.ravel() for v in np.meshgrid(r, r, a, indexing='ij'))
        self.temperature = temperature
        self.min_score = min_score
        self.min_points = min_points

    @classmethod
    def from_file(cls, path, **kw):
        d = np.load(path)
        return cls(d['grid'], d['origin'], float(d['resolution']), **kw)

    def score_points(self, xy):
        """Harita noktalarının olabilirlik alanındaki değerleri (dışarısı 0)."""
        cols = np.floor((xy[..., 0] - self.origin[0]) / self.res).astype(np.int64)
        rows = np.floor((xy[..., 1] - self.origin[1]) / self.res).astype(np.int64)
        ok = (rows >= 0) & (rows < self.h) & (cols >= 0) & (cols < self.w)
        out = np.zeros(xy.shape[:-1], dtype=np.float32)
        out[ok] = self.field[rows[ok], cols[ok]]
        return out

    def match(self, points, pose):
        """
        points: robot çerçevesinde tarama noktaları (Nx2), pose: tahmin (x, y, yaw).
        Dönüş: ((x, y, yaw), 3x3 kovaryans, puan) ya da None (yetersiz yapı / kötü eşleşme).
        """
        pts = np.asarray(points, dtype=float).reshape(-1, 2)
        if len(pts) < self.min_points:
            return None
        if len(pts) > 300:                      # hız için seyrelt
            pts = pts[np.linspace(0, len(pts) - 1, 300).astype(int)]
        x0, y0, yaw0 = pose
        yaws = yaw0 + self.dyaw                                  # (K,)
        c, s = np.cos(yaws)[:, None], np.sin(yaws)[:, None]
        wx = (x0 + self.dx)[:, None] + pts[None, :, 0] * c - pts[None, :, 1] * s
        wy = (y0 + self.dy)[:, None] + pts[None, :, 0] * s + pts[None, :, 1] * c
        scores = self.score_points(np.stack([wx, wy], axis=-1)).mean(axis=1)    # (K,)
        best = int(np.argmax(scores))
        if scores[best] < self.min_score:
            return None
        # arama sınırına dayanan en iyi: gerçek düzeltme daha büyük, güvenme
        if (abs(self.dx[best]) >= self.dx.max() - 1e-9 or abs(self.dy[best]) >= self.dy.max() - 1e-9):
            return None
        wts = np.exp((scores - scores[best]) / self.temperature)
        wts /= wts.sum()
        d = np.column_stack([self.dx, self.dy, self.dyaw])
        mean = wts @ d
        cov = (d - mean).T @ ((d - mean) * wts[:, None])
        # ızgara adımından küçük belirsizlik iddia etme
        cov += np.diag([0.03 ** 2, 0.03 ** 2, math.radians(0.7) ** 2])
        est = (x0 + float(mean[0]), y0 + float(mean[1]), yaw0 + float(mean[2]))
        return est, cov, float(scores[best])
