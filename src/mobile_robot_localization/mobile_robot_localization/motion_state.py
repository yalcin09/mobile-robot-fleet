"""
Robotun durup durmadığını tekerlek hızlarından anlayan küçük durum makinesi.

Tekerlek hızı eşiklerin altında still_time boyunca kalırsa "duruyor" kabul
ediyorum. Kısa süreli sıfırdan geçişler (yön değiştirme anı) duruş sayılmasın
diye süre şartı var.

Yalçın OLGAÇ
"""


class StationaryDetector:
    """Tekerlek hızlarından duruş tespiti."""

    def __init__(self, linear_threshold=0.003, angular_threshold=0.003, still_time=0.8):
        self.linear_threshold = linear_threshold    # m/s
        self.angular_threshold = angular_threshold  # rad/s
        self.still_time = still_time                # s
        self._still_since = None
        self.stationary = False

    def update(self, t, v, w):
        """Yeni tekerlek ölçümüyle durumu günceller, robot duruyorsa True döner."""
        if abs(v) < self.linear_threshold and abs(w) < self.angular_threshold:
            if self._still_since is None:
                self._still_since = t
            self.stationary = (t - self._still_since) >= self.still_time
        else:
            self._still_since = None
            self.stationary = False
        return self.stationary

    def still_duration(self, t):
        """Kesintisiz duruş süresi (s). Hareket varsa 0."""
        return 0.0 if self._still_since is None else t - self._still_since
