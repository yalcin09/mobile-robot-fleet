"""
Rota takipçisi (diferansiyel robot).

Düğümler arası düz şerit takibi: robot hedef segmente yanal hatayı ve yön hatasını
düzelterek gidiyor; yön hatası büyükse önce yerinde dönüyor. İstenirse ilk parça
geri geri sürülüyor: yük sehpasının altında ayaklar yüzünden yerinde dönülemiyor. Ara düğümlerden
durmadan geçiyor, izin verilen son düğümde (trafik) ya da rota sonunda yavaşlayıp
duruyor. Rota sonunda istenirse istasyon yönüne dönüyor.

Yalçın OLGAÇ
"""

import math
from dataclasses import dataclass


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class FollowerConfig:
    max_speed: float = 0.7          # m/s
    max_turn: float = 0.8           # rad/s
    accel: float = 0.5              # m/s², hedef hızdan sapma sınırı
    k_heading: float = 1.8
    k_lateral: float = 1.2
    rotate_threshold: float = 0.6   # rad, bunun üstünde yerinde dön
    arrive_tol: float = 0.08        # m, son düğüme varış
    pass_tol: float = 0.35          # m, ara düğümden geçiş
    yaw_tol: float = 0.05           # rad, son yön hizası
    stop_distance: float = 1.2      # m, bu mesafede yavaşlamaya başla


class PathFollower:
    """Rota takibi. step() her çağrıda (v, w) ve durum döndürür."""

    def __init__(self, cfg=None):
        self.cfg = cfg or FollowerConfig()
        self.points = []
        self.goal_yaw = float('nan')
        self.index = 0             # şu an hedeflenen nokta
        self.reached = 0           # en son ulaşılan nokta indeksi
        self._v = 0.0
        self.reverse_first = False

    def set_path(self, points, goal_yaw=float('nan'), start_index=0, reverse_first=False):
        self.points = list(points)
        self.goal_yaw = goal_yaw
        self.reached = start_index
        self.index = min(start_index + 1, len(self.points) - 1)
        self.reverse_first = reverse_first
        self._v = 0.0

    def reversing(self):
        """Şu an ilk parçayı geri geri mi sürüyor?"""
        return self.reverse_first and self.index == 1 and self.reached == 0

    def skip_passed(self, x, y, allowed_index):
        """
        Robot rotanın dışından (engel sapmasından) dönünce, izdüşümü geride kalan
        düğümleri geçilmiş say: yoksa robot geçtiği düğüme geri dönmeye çalışıyordu.
        """
        last = min(allowed_index, len(self.points) - 1)
        while 0 < self.index < last:
            (ax, ay), (tx, ty) = self.points[self.index - 1], self.points[self.index]
            dx, dy = tx - ax, ty - ay
            seg2 = dx * dx + dy * dy
            if seg2 < 1e-6 or ((x - ax) * dx + (y - ay) * dy) / seg2 < 1.0:
                break
            self.reached = self.index
            self.index += 1

    def finished(self):
        return not self.points

    def step(self, x, y, yaw, allowed_index, dt, speed_limit=None, max_lateral_angle=None):
        """
        Bir kontrol adımı. Dönüş: (v, w, durum)
        durum: 'driving' | 'rotating' | 'holding' (trafik/izin sonu) | 'aligning' | 'done'
        """
        if not self.points:
            return 0.0, 0.0, 'done'
        cfg = self.cfg
        last = len(self.points) - 1
        allowed_index = min(allowed_index, last)

        # ulaşılan düğümleri ilerlet
        while self.index <= allowed_index:
            tx, ty = self.points[self.index]
            tol = cfg.arrive_tol if self.index in (allowed_index, last) else cfg.pass_tol
            # Ara düğüm yanından geçildiyse de ulaşılmış sayılır: engel sapmasından
            # şeride dönen robot düğümün ilerisinde kalıyor, yön hep şerit boyunca
            # olduğundan hiç yaklaşamayıp izin sonunu da geçerek sürüp gidiyordu.
            passed = self.index > 0 and self.index != last and self.passed_along(self.index, x, y)
            if math.hypot(tx - x, ty - y) < tol or passed:
                self.reached = self.index
                if self.index == last:
                    break
                self.index += 1
            else:
                break

        if self.reached == last:
            if math.isnan(self.goal_yaw):
                self.points = []
                return 0.0, 0.0, 'done'
            err = wrap(self.goal_yaw - yaw)
            if abs(err) < cfg.yaw_tol:
                self.points = []
                return 0.0, 0.0, 'done'
            return 0.0, self._clamp(2.0 * err, cfg.max_turn, 0.15), 'aligning'

        if self.reached >= allowed_index:
            self._v = 0.0
            return 0.0, 0.0, 'holding'

        # segment: önceki düğüm -> hedef düğüm
        ax, ay = self.points[self.index - 1] if self.index > 0 else (x, y)
        tx, ty = self.points[self.index]
        seg = math.atan2(ty - ay, tx - ax)
        seg_len = math.hypot(tx - ax, ty - ay)
        # yanal hata (segmentin solu pozitif)
        lateral = (-(x - ax) * math.sin(seg) + (y - ay) * math.cos(seg)) if seg_len > 1e-3 else 0.0
        # yanal düzeltme açısı: yanaşmada sınırlı (sehpaya dik girilmeli, ayaklar arası
        # gövdeden sadece ~9 cm geniş)
        correction = math.atan(cfg.k_lateral * lateral)
        if max_lateral_angle is not None:
            correction = max(-max_lateral_angle, min(max_lateral_angle, correction))
        target_heading = seg - correction
        reverse = self.reversing()
        if reverse:
            # geri giderken hareket yönü gövdenin tersi: hedef yön π kadar dönük
            target_heading += math.pi
        heading_err = wrap(target_heading - yaw)

        if abs(heading_err) > cfg.rotate_threshold:
            self._v = 0.0
            return 0.0, self._clamp(cfg.k_heading * heading_err, cfg.max_turn, 0.2), 'rotating'

        # durulacak noktaya kalan mesafe (izin sonu ya da rota sonu)
        stop_i = min(allowed_index, last)
        remaining = math.hypot(tx - x, ty - y)
        for i in range(self.index, stop_i):
            remaining += math.hypot(self.points[i + 1][0] - self.points[i][0],
                                    self.points[i + 1][1] - self.points[i][1])
        v_max = cfg.max_speed if speed_limit is None else min(cfg.max_speed, speed_limit)
        v_target = min(v_max, max(0.08, v_max * remaining / cfg.stop_distance))
        v_target *= max(0.3, math.cos(heading_err))
        # ivme sınırı
        if reverse:
            v_target = min(v_target, 0.25)          # geri vites yavaş
        dv = cfg.accel * dt
        self._v = max(self._v - 2 * dv, min(self._v + dv, v_target))
        w = self._clamp(cfg.k_heading * heading_err, cfg.max_turn)
        return (-self._v if reverse else self._v), w, ('reversing' if reverse else 'driving')

    def passed_along(self, i, x, y):
        """Robotun i. düğüme gelen parçadaki izdüşümü düğümü geçti mi."""
        (ax, ay), (tx, ty) = self.points[i - 1], self.points[i]
        dx, dy = tx - ax, ty - ay
        seg2 = dx * dx + dy * dy
        return seg2 > 1e-6 and ((x - ax) * dx + (y - ay) * dy) / seg2 > 1.0

    @staticmethod
    def _clamp(value, limit, minimum=0.0):
        mag = min(abs(value), limit)
        if minimum and mag < minimum:
            mag = minimum
        return math.copysign(mag, value)
