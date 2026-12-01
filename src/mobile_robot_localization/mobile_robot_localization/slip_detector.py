"""
Tekerlek kayması tespiti.

Tekerlek odometrisini bağımsız iki kaynakla karşılaştırıyorum:
  açısal  : tekerlek ω  <->  jiroskop ω  (bias düzeltilmiş)
  doğrusal: tekerlek vx <->  LiDAR ICP vx
Fark, hıza bağlı bir eşiği confirm_time boyunca aşarsa kayma var diyorum.
Kayma bittikten sonra da hold_time kadar "kayıyor" demeye devam ediyorum,
çünkü kayma sırasında biriken hata hemen kaybolmuyor ve sinyal kenarında
tekrar tekrar aç/kapa yapmasın.

Fabrikadaki tipik sebepler: palete/koliye sürtünme, ıslak/yağlı zemin, ağır
yükte patinaj, robotun bir yere sıkışıp tekerleklerin boşa dönmesi.

Yalçın OLGAÇ
"""


class _ThresholdMonitor:
    """|a - b| > abs_thr + rel_thr * |ref| koşulunu süre şartıyla izler."""

    def __init__(self, abs_thr, rel_thr, confirm_time, hold_time):
        self.abs_thr = abs_thr
        self.rel_thr = rel_thr
        self.confirm_time = confirm_time
        self.hold_time = hold_time
        self._exceed_since = None
        self._active_until = -1.0
        self.events = 0

    def update(self, t, a, b, ref):
        """Yeni karşılaştırma. Kayma aktifse True döner."""
        if abs(a - b) > self.abs_thr + self.rel_thr * abs(ref):
            if self._exceed_since is None:
                self._exceed_since = t
            if t - self._exceed_since >= self.confirm_time:
                if self._active_until < t:
                    self.events += 1
                self._active_until = t + self.hold_time
        else:
            self._exceed_since = None
        return self.active(t)

    def active(self, t):
        return t <= self._active_until


class SlipDetector:
    """Açısal ve doğrusal kaymayı ayrı ayrı izler."""

    def __init__(self, angular_abs=0.04, angular_rel=0.15, linear_abs=0.06, linear_rel=0.20,
                 confirm_time=0.15, hold_time=0.5, lowpass=0.3):
        self.angular = _ThresholdMonitor(angular_abs, angular_rel, confirm_time, hold_time)
        # lidar 10 Hz ve gürültülü, doğrulama süresini iki katı tutuyorum
        self.linear = _ThresholdMonitor(linear_abs, linear_rel, 2 * confirm_time, hold_time)
        self.lowpass = lowpass
        self._wheel_w = 0.0
        self._wheel_v = 0.0

    def update_wheel(self, v, w):
        """Tekerlek hızlarını alçak geçiren filtreden geçirir (titreşim/aliasing için)."""
        self._wheel_v += self.lowpass * (v - self._wheel_v)
        self._wheel_w += self.lowpass * (w - self._wheel_w)

    def check_angular(self, t, gyro_w):
        """Tekerlek ω ile gyro ω'yı karşılaştırır."""
        return self.angular.update(t, self._wheel_w, gyro_w, gyro_w)

    def check_linear(self, t, lidar_v):
        """Tekerlek vx ile LiDAR vx'i karşılaştırır."""
        return self.linear.update(t, self._wheel_v, lidar_v, lidar_v)

    def state(self, t):
        """(açısal_kayma, doğrusal_kayma)"""
        return self.angular.active(t), self.linear.active(t)

    @property
    def events(self):
        return self.angular.events + self.linear.events


def shape_wheel_covariance(cov, stationary, slip_angular, slip_linear, inflation=400.0,
                           slip_floor=1.0):
    """
    Tekerlek twist kovaryansını (36 elemanlı liste) duruma göre ayarlar.

    Duruşta hızın sıfır olduğu kesin bilgi, kovaryansı çok küçük veriyorum.
    Kaymada ilgili eksenin kovaryansını büyütüyorum ki EKF diğer kaynaklara yaslansın.
    Sadece çarpmak yetmiyor (küçük sayı x 400 hâlâ küçük), slip_floor ile alt
    sınır koyuyorum; 1.0 = σ 1 m/s, yani pratikte o eksen yok sayılıyor.
    """
    out = list(cov)
    if stationary:
        out[0] = 1e-6
        out[35] = 1e-6
    if slip_angular:
        out[35] = max(out[35] * inflation, slip_floor)
        out[0] *= 10.0   # açısal kaymada genelde ileri hız da bozuluyor
    if slip_linear:
        out[0] = max(out[0] * inflation, slip_floor)
    return out
