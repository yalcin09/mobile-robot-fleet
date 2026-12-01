"""
Jiroskop z ekseni bias kestirimi (duruşta kalibrasyon).

Robot dururken ölçülen açısal hız tamamen bias'tır. Bunu üstel ortalama ile
takip ediyorum. İlk kalibrasyonda kısa zaman sabiti (hızlı oturması için),
sonrasında uzun zaman sabiti (gürültüyü iyi bastırsın diye) kullanıyorum.

Bias zamanla sıcaklıkla kayıyor; son kalibrasyondan beri geçen süreye göre
bias belirsizliğini random walk modeliyle büyütüyorum. Bu belirsizlik IMU
kovaryansına ekleniyor, böylece uzun süre durmayan robotta EKF gyro'ya
körü körüne güvenmiyor.

Yalçın OLGAÇ
"""

import math


class GyroBiasEstimator:
    """Duruş anlarında gyro_z bias'ını kestirir ve ölçümü düzeltir."""

    def __init__(self, initial_std=0.01, random_walk=2e-4, noise_std=0.004,
                 fast_tau=0.5, slow_tau=4.0, calibration_time=1.0, max_learn_rate=0.05):
        self.noise_std = noise_std            # rad/s, gyro beyaz gürültüsü
        self.random_walk = random_walk        # rad/s/sqrt(s), bias kayma hızı
        self.fast_tau = fast_tau              # s, ilk kalibrasyon zaman sabiti
        self.slow_tau = slow_tau              # s, sonraki takip zaman sabiti
        self.calibration_time = calibration_time  # s, ilk kalibrasyon için gereken duruş
        # dururken bundan büyük dönüş ölçülürse (robotu biri itiyor/döndürüyor) öğrenme
        self.max_learn_rate = max_learn_rate
        self.bias = 0.0
        self.variance = initial_std ** 2
        self.calibrated = False
        self._learn_time = 0.0

    def predict(self, dt):
        """Zaman ilerledikçe bias belirsizliğini büyütür."""
        self.variance += (self.random_walk ** 2) * dt

    def update(self, wz, dt, stationary):
        """Robot duruyorsa ölçümü bias kestirimine katar. Öğrenme yapıldıysa True döner."""
        if not stationary or dt <= 0.0 or abs(wz - self.bias) > self.max_learn_rate:
            return False
        tau = self.slow_tau if self.calibrated else self.fast_tau
        alpha = dt / (tau + dt)
        self.bias += alpha * (wz - self.bias)
        # üstel ortalamanın kararlı hal varyansı ~ σ² dt / (2 tau)
        floor = (self.noise_std ** 2) * dt / (2.0 * tau)
        self.variance = max(floor, (1.0 - alpha) * self.variance)
        self._learn_time += dt
        if not self.calibrated and self._learn_time >= self.calibration_time:
            self.calibrated = True
        return True

    def corrected(self, wz):
        """Bias'ı çıkarılmış açısal hız."""
        return wz - self.bias

    def measurement_variance(self):
        """Düzeltilmiş ölçümün toplam varyansı (gürültü + bias belirsizliği)."""
        return self.noise_std ** 2 + self.variance

    @property
    def std(self):
        return math.sqrt(self.variance)
