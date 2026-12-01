"""
İstasyona son yanaşmada marker ile konum düzeltmesi.

Sehpanın altı dar: ayakların iç kenarı merkezden 0.57 m, robot gövdesi 0.475 m.
Global EKF'nin birkaç on santimlik hatası robotu ayağa sürtüyor ya da emniyet
alanı ayağı engel görüp duruyor. Her istasyonun tam karşısında marker panosu var;
robot yaklaşırken panoyu görüyor ve marker çözümü yakın mesafede santim
mertebesinde.

Yöntem: marker ölçümü geldiğinde, ölçümün zaman damgasındaki EKF pozuyla farkı
(düzeltme) saklanıyor. Yanaşma sırasında robot EKF pozuna bu düzeltmeyi ekleyerek
ilerliyor; ölçümler arasında hareketi EKF (odometri) taşıyor. Böylece marker
5 Hz gelse de kontrol 20 Hz'de, son marker'a göre hizalı.

Yalçın OLGAÇ
"""

import math
from collections import deque


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class MarkerCorrection:

    def __init__(self, max_std=0.15, max_yaw_std=math.radians(5.0), max_age=20.0,
                 max_jump=0.5, max_yaw_jump=math.radians(10.0), history=200):
        self.max_std = max_std          # m, bundan belirsiz marker ölçümü kullanılmaz
        self.max_yaw_std = max_yaw_std
        # s, bu kadar eski düzeltme geçersiz. Düzeltme EKF'nin yavaş kayan hatası; yavaş
        # yanaşmanın son metresinde (marker kadrajdan çıkabilir) düşmesin.
        self.max_age = max_age
        self.max_jump = max_jump        # m, EKF'den bu kadar uzak ölçüm şüpheli (yanlış marker)
        # Yön farkı sınırı: tek marker'ın düzlemsel çözümü bazen yönü onlarca derece (hatta
        # ters) veriyor. Böyle bir "düzeltme" robotu sehpanın altında yerinde döndürüp
        # ayaklara kilitliyordu. EKF yönü zaten iyi; marker'dan küçük düzeltme beklenir.
        self.max_yaw_jump = max_yaw_jump
        self.rejected = 0
        self.hist = deque(maxlen=history)   # (t, x, y, yaw) EKF pozları
        self.offset = None              # (dx, dy, dyaw)
        self.offset_t = None

    def add_pose(self, t, pose):
        self.hist.append((t, *pose))

    def pose_at(self, t):
        """Zaman damgasına en yakın EKF pozu (0.25 s içinde yoksa None)."""
        if not self.hist:
            return None
        best = min(self.hist, key=lambda h: abs(h[0] - t))
        return best[1:] if abs(best[0] - t) < 0.25 else None

    def add_marker(self, t, pose, std, yaw_std):
        """Marker'dan gelen robot pozu (map). Kabul edilirse True."""
        if std > self.max_std or yaw_std > self.max_yaw_std:
            return False
        ref = self.pose_at(t)
        if ref is None:
            return False
        dx, dy = pose[0] - ref[0], pose[1] - ref[1]
        dyaw = wrap(pose[2] - ref[2])
        if math.hypot(dx, dy) > self.max_jump or abs(dyaw) > self.max_yaw_jump:
            self.rejected += 1
            return False
        self.offset = (dx, dy, dyaw)
        self.offset_t = t
        return True

    def valid(self, now):
        return self.offset is not None and now - self.offset_t < self.max_age

    def corrected(self, pose, now):
        """EKF pozuna son marker düzeltmesini uygula (düzeltme yoksa pozun kendisi)."""
        if not self.valid(now):
            return pose
        dx, dy, dyaw = self.offset
        return (pose[0] + dx, pose[1] + dy, wrap(pose[2] + dyaw))

    def reset(self):
        self.offset = None
        self.offset_t = None


# Sehpa geometrisi (fabrika üreticisiyle aynı): ayak sıraları eksenden ±0.6 m
STAND_HALF_GAP = 0.6
LEG_BAND = (0.4, 0.9)       # m, ayak aranan yanal aralık (|y|)
LEG_AHEAD = (0.4, 3.2)      # m, ayak aranan ileri aralık


def stand_axis_from_legs(points):
    """
    Robot çerçevesindeki lidar noktalarından sehpanın ekseni: sol (y > 0) ve sağ ayak
    sıralarına ayrı ayrı doğru oturtup orta çizgiyi buluyorum. Dönüş (c0, c1): eksen
    y = c0 + c1 * x; c0 robotun eksene göre yanal kayıklığının tersi, atan(c1) açı farkı.
    İki taraf da görünmüyor ya da aralarındaki mesafe sehpaya uymuyorsa None.

    Konum tahminine değil doğrudan sehpaya hizalanmak için: EKF'nin 10-20 cm yanal
    hatası, ayakların arası gövdeden sadece ~9 cm geniş sehpaya girmeyi engelliyordu.
    """
    import numpy as np
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(pts) == 0:
        return None
    sel = (pts[:, 0] > LEG_AHEAD[0]) & (pts[:, 0] < LEG_AHEAD[1]) & \
          (np.abs(pts[:, 1]) > LEG_BAND[0]) & (np.abs(pts[:, 1]) < LEG_BAND[1])
    left, right = pts[sel & (pts[:, 1] > 0)], pts[sel & (pts[:, 1] < 0)]
    if len(left) < 3 or len(right) < 3:
        return None

    def side_line(p):
        # ayak sırası iki ayaktan oluşuyor; ikisi de görünüyorsa eğim, yoksa sadece konum
        if np.ptp(p[:, 0]) > 0.8:
            m, b = np.polyfit(p[:, 0], p[:, 1], 1)
            return m, b, True
        return 0.0, float(p[:, 1].mean()), False

    ml, bl, sl = side_line(left)
    mr, br, sr = side_line(right)
    x_ref = float(np.median(np.concatenate([left[:, 0], right[:, 0]])))
    gap = (bl + ml * x_ref) - (br + mr * x_ref)
    if abs(gap - 2 * STAND_HALF_GAP) > 0.2:
        return None                     # sehpa değil ya da yanlış eşleşme
    slopes = [m for m, ok in ((ml, sl), (mr, sr)) if ok]
    c1 = float(np.mean(slopes)) if slopes else 0.0
    # orta çizgiyi referans noktasından x=0'a taşı
    mid_ref = ((bl + ml * x_ref) + (br + mr * x_ref)) / 2
    c0 = mid_ref - c1 * x_ref
    return c0, c1
