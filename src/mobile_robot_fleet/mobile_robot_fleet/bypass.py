"""
Şeritte sabit engelin etrafından dolaşma (yerel kaçınma).

Robot şeritte önünde engel görünce önce duruyor (emniyet alanı). Engel
STATIC_TIME boyunca yerinden oynamıyorsa (yere bırakılmış palet, arızalı robot)
ve bulunduğu yol parçasında dolaşmaya izin varsa:

  1. Lidar noktalarından engelin önümüzdeki kümesini çıkar: ileri uzanımı ve
     iki yandaki taşması.
  2. Sol ve sağ için gerekli yanal kaymayı hesapla (engel kenarı + gövde yarı
     genişliği + pay). Kayma şeritten izin verilen en fazla sapmayı aşıyorsa o
     taraf olmaz.
  3. O taraftaki geçiş koridorunu (kayma bandı, engelin önünden arkasına) lidarla
     kontrol et; boş olan ve daha az kayma gerektiren tarafı seç.
  4. Üç noktalı bir sapma rotası: yana çık, engel boyunca git, şeride geri dön.

Hareket eden engelde (insan, başka robot) dolaşılmıyor; robot bekliyor. Engelin
arkası lidardan görünmediği için derinliğe UNSEEN_DEPTH kadar pay ekleniyor.

Dinamik sapma (DetourPlanner): engel ilk görüldüğünde sadece ön yüzü görünüyor,
arkası daha geniş olabilir. Robot yanından geçtikçe her taramadaki engel noktaları
harita çerçevesinde biriktiriliyor (hafıza) ve sapma şerit koordinatlarında (s:
şerit boyunca, l: şeride dik) sürekli yeniden planlanıyor. Yanal kayma = engelin
en dış noktası + gövde yarı genişliği + pay; gövdenin süpüreceği bant her planda
hafıza ve son taramayla kontrol ediliyor.

Yalçın OLGAÇ
"""

import math

import numpy as np

BODY_HALF = 0.48            # m, gövde yarı genişliği
MARGIN = 0.4                # m, engel ile gövde arası pay
UNSEEN_DEPTH = 0.6          # m, engelin görünmeyen arka kısmı için pay
MAX_OFFSET = 2.0            # m, şeritten en fazla yanal sapma (karşı şeride ~1 m pay kalıyor)
LOOK_AHEAD = 3.5            # m, engel kümesi için önde bakılan mesafe
STATIC_TIME = 0.8           # s, engel bu kadar kıpırdamazsa sabit sayılır (erken karar)
STATIC_TOL = 0.15           # m, "kıpırdamadı" toleransı


class StaticObstacleWatch:
    """Önümüzdeki engelin yerinde durup durmadığını izler (robot dururken)."""

    def __init__(self, static_time=STATIC_TIME):
        self.static_time = static_time
        self.ref = None
        self.since = None

    def reset(self):
        self.ref = None
        self.since = None

    def update(self, now, front_points, pose):
        """
        front_points: robot çerçevesinde öndeki engel noktaları. Engelin harita
        konumunu (en yakın nokta) izliyor; STATIC_TIME boyunca sabitse True.
        """
        if len(front_points) == 0:
            self.reset()
            return False
        i = int(np.argmin(front_points[:, 0]))
        x, y, yaw = pose
        px, py = front_points[i]
        wx = x + px * math.cos(yaw) - py * math.sin(yaw)
        wy = y + px * math.sin(yaw) + py * math.cos(yaw)
        if self.ref is None or math.hypot(wx - self.ref[0], wy - self.ref[1]) > STATIC_TOL:
            self.ref = (wx, wy)
            self.since = now
            return False
        return now - self.since >= self.static_time


def obstacle_cluster(points, half_width=0.55, front_offset=0.78):
    """Robotun önündeki koridorda (LOOK_AHEAD içinde) kalan noktalar."""
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    sel = ((pts[:, 0] > front_offset - 0.05) & (pts[:, 0] < front_offset + LOOK_AHEAD)
           & (np.abs(pts[:, 1]) < half_width + 0.3))
    return pts[sel]


def obstacle_extent(points, near_x, depth=1.2, gap=0.3, half_width=0.55):
    """
    Önümüzdeki engelin tamamı: ilk görülen kenardan itibaren depth m'lik dilimde,
    robotun koridorundaki noktalardan başlayıp yana doğru kesintisiz (aralık < gap)
    devam eden noktalar. Engelin şerit dışına taşan kısmı da (döndürülmüş palet köşesi)
    böylece hesaba giriyor; dar koridor penceresiyle kesilince robot paleti sıyırıyordu.
    Dönüş: (en sol y, en sağ y, en uzak x).
    """
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    sl = pts[(pts[:, 0] > near_x - 0.05) & (pts[:, 0] < near_x + depth)
             & (np.abs(pts[:, 1]) < MAX_OFFSET + BODY_HALF + 1.0)]
    ys = np.sort(sl[:, 1])
    core = sl[np.abs(sl[:, 1]) < half_width]
    if len(core) == 0:
        return None
    lo, hi = core[:, 1].min(), core[:, 1].max()
    for y in ys[ys > hi]:                   # sola doğru kesintisiz devam
        if y - hi > gap:
            break
        hi = y
    for y in ys[::-1][ys[::-1] < lo]:       # sağa doğru
        if lo - y > gap:
            break
        lo = y
    body = sl[(sl[:, 1] >= lo) & (sl[:, 1] <= hi)]
    return hi, lo, body[:, 0].max()


def plan_detour(points, pose, lateral_error=0.0, front_offset=0.78):
    """
    points: robot çerçevesinde tüm lidar noktaları (x ileri, y sol).
    pose: robotun harita pozu (x, y, yaw). lateral_error: robotun şerit merkezine
    göre sola kayıklığı (sapma sınırı şerit merkezinden ölçülüyor).
    Dönüş: harita çerçevesinde sapma noktaları [(x, y), ...] ya da None.
    """
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    obs = obstacle_cluster(pts, front_offset=front_offset)
    if len(obs) == 0:
        return None
    near_x = obs[:, 0].min()
    ext = obstacle_extent(pts, near_x)
    if ext is None:
        return None
    left, right, far_x = ext
    x0, x1 = near_x, far_x + UNSEEN_DEPTH
    candidates = []
    for side in (1.0, -1.0):                       # sol, sağ
        edge = left if side > 0 else -right
        offset = max(edge, 0.0) + BODY_HALF + MARGIN
        if abs(side * offset + lateral_error) > MAX_OFFSET:
            continue
        # geçiş bandı: kayık robotun gövdesinin süpüreceği alan, engelin önünden arkasına
        lo, hi = side * offset - BODY_HALF - 0.1, side * offset + BODY_HALF + 0.1
        lo, hi = min(lo, hi), max(lo, hi)
        band = ((pts[:, 0] > 0.0) & (pts[:, 0] < x1 + front_offset + 1.0)
                & (pts[:, 1] > lo) & (pts[:, 1] < hi))
        if not band.any():
            candidates.append((offset, side))
    if not candidates:
        return None
    offset, side = min(candidates)
    lat = side * offset
    # robot çerçevesinde: yana çık, engel boyunca, şeride dön
    local = [(max(0.6, x0 - front_offset - 0.4), lat),
             (x1 + front_offset + 0.4, lat),
             (x1 + front_offset + 2.0, -lateral_error)]
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + px * c - py * s, y + px * s + py * c) for px, py in local]


def lateral_offset_from_segment(x, y, ax, ay, bx, by):
    """Noktanın a -> b segmentine göre yanal kayıklığı (sol pozitif)."""
    seg = math.atan2(by - ay, bx - ax)
    return -(x - ax) * math.sin(seg) + (y - ay) * math.cos(seg)


class DetourPlanner:
    """
    Bir şerit parçası (a -> b) üzerindeki engelin etrafından, engel hafızasıyla
    sürekli güncellenen sapma. Taraf ilk planda seçiliyor, sonra sabit (robot
    engelin yanındayken taraf değiştirmek engelin içinden geçmek demek).
    """

    def __init__(self, a, b, front_offset=0.78, voxel=0.05, static_map=None):
        self.a = np.asarray(a, dtype=float)
        d = np.asarray(b, dtype=float) - self.a
        self.u = d / max(np.linalg.norm(d), 1e-9)          # şerit yönü
        self.n = np.array([-self.u[1], self.u[0]])         # sol normal
        self.length = float(np.linalg.norm(d))             # parça uzunluğu
        self.front = front_offset
        self.voxel = voxel
        self.memory = {}                                   # voksel -> (s, l)
        self.side = None
        self.obstacle = None                               # (s0, s1, sol l, sağ l)
        self.static = static_map                           # sabit yapı (kolon, sehpa, pano)

    def to_lane(self, xy):
        rel = np.asarray(xy, dtype=float) - self.a
        return rel @ self.u, rel @ self.n

    def to_map(self, s, l):
        p = self.a + s * self.u + l * self.n
        return float(p[0]), float(p[1])

    def add_scan(self, points, pose):
        """Robot çerçevesindeki tarama noktalarını şerit çerçevesine çevirip hafızaya ekle."""
        pts = np.asarray(points, dtype=float).reshape(-1, 2)
        if len(pts) == 0:
            return
        x, y, yaw = pose
        c, sn = math.cos(yaw), math.sin(yaw)
        world = np.column_stack([x + pts[:, 0] * c - pts[:, 1] * sn, y + pts[:, 0] * sn + pts[:, 1] * c])
        s, l = self.to_lane(world)
        rs, _ = self.to_lane((x, y))
        keep = (s > rs - 2.0) & (s < rs + 8.0) & (np.abs(l) < MAX_OFFSET + BODY_HALF + 1.0)
        for si, li in zip(s[keep], l[keep]):
            self.memory[(int(si / self.voxel), int(li / self.voxel))] = (si, li)

    def obstacle_shape(self, robot_s):
        """
        Hafızadan engel: şerit çekirdeğindeki (|l| < 0.55) en yakın kümeden başlayıp
        yana doğru kesintisiz uzanan noktalar. (s0, s1, sol, sağ) ya da None.
        """
        if not self.memory:
            return None
        pts = np.array(list(self.memory.values()))
        core = pts[(np.abs(pts[:, 1]) < 0.55) & (pts[:, 0] > robot_s - 1.5)]
        if len(core) == 0 and self.obstacle is None:
            return None
        if len(core):
            s0 = core[:, 0].min()
        else:
            s0 = self.obstacle[0]
        sl = pts[(pts[:, 0] > s0 - 0.05) & (pts[:, 0] < s0 + 3.0)]
        if len(sl) == 0:
            return self.obstacle
        cur = sl[np.abs(sl[:, 1]) < 0.55]
        lo, hi = (cur[:, 1].min(), cur[:, 1].max()) if len(cur) else (self.obstacle[3], self.obstacle[2])
        ys = np.sort(sl[:, 1])
        for v in ys[ys > hi]:
            if v - hi > 0.3:
                break
            hi = v
        for v in ys[::-1][ys[::-1] < lo]:
            if lo - v > 0.3:
                break
            lo = v
        body = sl[(sl[:, 1] >= lo - 1e-6) & (sl[:, 1] <= hi + 1e-6)]
        # önceki şekilden küçülmesin: arka taraf sadece büyüyerek ortaya çıkar
        if self.obstacle is not None:
            s0 = min(s0, self.obstacle[0])
            hi, lo = max(hi, self.obstacle[2]), min(lo, self.obstacle[3])
            s1 = max(body[:, 0].max(), self.obstacle[1])
        else:
            s1 = body[:, 0].max()
        self.obstacle = (s0, s1, hi, lo)
        return self.obstacle

    def plan(self, pose, scan_points=None):
        """Mevcut pozdan sapma rotası (harita noktaları) ya da None (geçecek yer yok)."""
        rs, rl = self.to_lane(pose[:2])
        shape = self.obstacle_shape(rs)
        if shape is None:
            return None
        s0, s1, left, right = shape
        # arka yüz görülmediyse pay ekle; robot engelin yanına geldikçe arka görünür
        back = s1 + (UNSEEN_DEPTH if rs + self.front < s1 + 0.3 else 0.15)
        pts = np.array(list(self.memory.values()))
        sides = [self.side] if self.side else [1.0, -1.0]
        options = []
        for side in sides:
            edge = left if side > 0 else -right
            offset = max(edge, 0.0) + BODY_HALF + MARGIN
            if offset > MAX_OFFSET:
                continue
            lat = side * offset
            lo, hi = sorted((lat - BODY_HALF - 0.1, lat + BODY_HALF + 0.1))
            band = ((pts[:, 0] > rs - self.front) & (pts[:, 0] < back + self.front + 1.0)
                    & (pts[:, 1] > lo) & (pts[:, 1] < hi))
            if band.any() or self.static_blocked(rs, back, lat):
                continue
            options.append((offset, side))
        if not options:
            return None
        offset, side = min(options)
        self.side = side
        lat = side * offset
        out_s = s0 - self.front - 0.4               # yana çıkış: engelden önce
        ret_s = back + self.front + 0.4             # engelin arkası
        # sapma bu yol parçasının içinde bitmeli: dönüş düğümünü geçerse robot rotanın
        # dışına (şerit sonunda duvar açıklığından koridora) taşıyordu
        if ret_s + 1.6 > self.length - 0.3:
            return None
        path = []
        if rs < out_s:
            path.append((max(rs + 0.6, out_s), lat))
        else:
            path.append((rs + 0.3, lat))            # zaten yandayız: kaymayı güncelle
        path += [(ret_s, lat), (ret_s + 1.6, 0.0)]
        # Robotun gerisinde kalan nokta yok: yeniden planda engel kümesi değişince
        # (önüne insan girince) çıkış noktası arkada kalıyor, robot geri dönüp
        # kendi sapmasına kilitleniyordu. Sapma hep ileri.
        path = [(s, l) for s, l in path if s > rs + 0.2]
        return [self.to_map(s, l) for s, l in path]

    def static_blocked(self, rs, back, lat):
        """
        Sapma bandında sabit yapı var mı (henüz lidarda görülmemiş kolon, sehpa ayağı,
        pano dahil)? Gövdenin süpüreceği şerit, sapmaya çıkıştan dönüşe kadar örnekleniyor.
        """
        if self.static is None:
            return False
        ss = np.arange(rs, back + self.front + 1.6, 0.2)
        ls = np.array([lat - BODY_HALF, lat, lat + BODY_HALF])
        S, L = np.meshgrid(ss, ls)
        xy = self.a + S.reshape(-1, 1) * self.u + L.reshape(-1, 1) * self.n
        return bool(self.static.is_static(xy).any())

    def passed(self, pose):
        """Robot engelin arkasına geçti ve şeride döndü mü?"""
        if self.obstacle is None:
            return False
        rs, rl = self.to_lane(pose[:2])
        return rs > self.obstacle[1] + self.front + 1.2 and abs(rl) < 0.25
