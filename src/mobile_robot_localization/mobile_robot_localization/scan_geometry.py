"""
Lidar taramasının hangi yönlerde konum bilgisi taşıdığı (dejenerelik kontrolü).

ICP bir taramayı öncekine oturturken ancak yüzey normallerinin olduğu yönde
kaymayı ölçebilir. Dümdüz bir koridorda bütün normaller yanlara bakıyor; robot
ileri gitse de tarama aynı görünüyor ve ICP "ileri hız sıfır" diyor, üstelik
kovaryansı küçük. EKF buna güveniyor, ön işleyici de tekerleği kayıyor sanıyor.

Burada her tarama noktasının normalini komşularından kestirip normallerin
robot ekseni boyunca ne kadar bilgi verdiğini ölçüyorum:

    I = (1/N) * sum(n n^T)          (2x2, normallerin dış çarpım ortalaması)

I'nin robotun x ekseni (ileri) bileşeni küçükse tarama ileri yönde dejenere.

Yalçın OLGAÇ
"""

import numpy as np


def scan_normals(ranges, angle_min, angle_inc, max_range=15.0, max_gap=0.3):
    """
    Taramadan (x, y) noktaları ve komşu farklarından birim normaller.
    Komşusu uzak (kenar, boşluk) olan noktalar atılıyor.
    """
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(len(r)) * angle_inc
    ok = np.isfinite(r) & (r > 0.05) & (r < max_range)
    r = np.where(ok, r, 0.0)
    pts = np.column_stack([r * np.cos(a), r * np.sin(a)])
    # merkezi fark: t = p[i+1] - p[i-1]
    t = np.roll(pts, -1, axis=0) - np.roll(pts, 1, axis=0)
    good = ok & np.roll(ok, -1) & np.roll(ok, 1)
    length = np.linalg.norm(t, axis=1)
    good &= (length > 1e-4) & (length < 2 * max_gap)
    t = t[good] / length[good, None]
    normals = np.column_stack([-t[:, 1], t[:, 0]])
    return pts[good], normals


def information_along(normals, axis=(1.0, 0.0)):
    """Normallerin verilen eksen boyunca ortalama bilgi oranı (0..1)."""
    if len(normals) == 0:
        return 0.0
    u = np.asarray(axis, dtype=float)
    u = u / np.linalg.norm(u)
    return float(np.mean((normals @ u) ** 2))


class DegeneracyCheck:
    """
    Ardışık taramalarda ileri yöndeki bilgi oranını izler. Kısa süreli düşüşlerde
    (kapı, ara) titrememesi için alçak geçiren filtre ve histerezis kullanıyor.
    """

    def __init__(self, low=0.04, high=0.07, alpha=0.3, min_points=40):
        self.low = low                  # bunun altına inince dejenere
        self.high = high                # bunun üstüne çıkınca tekrar sağlıklı
        self.alpha = alpha
        self.min_points = min_points
        self.info = None
        self.degenerate = False

    def update(self, ranges, angle_min, angle_inc, sensor_yaw=0.0):
        _, normals = scan_normals(ranges, angle_min, angle_inc)
        if len(normals) < self.min_points:
            self.degenerate = True      # neredeyse boş tarama: ICP'ye güvenme
            return self.degenerate
        axis = (np.cos(-sensor_yaw), np.sin(-sensor_yaw))   # robot ileri ekseni, sensör çerçevesinde
        info = information_along(normals, axis)
        self.info = info if self.info is None else self.info + self.alpha * (info - self.info)
        if self.degenerate and self.info > self.high:
            self.degenerate = False
        elif not self.degenerate and self.info < self.low:
            self.degenerate = True
        return self.degenerate
