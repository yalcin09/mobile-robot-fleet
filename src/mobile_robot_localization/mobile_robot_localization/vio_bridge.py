"""
OpenVINS çıktısını robot gövdesine taşıma ve sağlık kontrolü.

OpenVINS twist'i IMU frame'inde veriyor: doğrusal hız ve bias'ı düşülmüş açısal
hız. EKF base_footprint'te hız bekliyor. Rijit cisim için:
    v_base = R_base_imu * (v_imu + ω_imu × r_imu_base)
r_imu_base: base orijininin IMU frame'indeki konumu.

VIO bazen takibi kaybedip ıraksıyor; o durumda kovaryansı küçük kalabiliyor ve
EKF'yi zehirliyor (rtabmap VO ile simde bunu yaşadım). Sağlık kontrolü fiziksel
olarak imkânsız hızları, ani poz sıçramalarını ve bozuk kovaryansı yakalıyor;
sorun görünce bir süre yayını kesiyor.

Yalçın OLGAÇ
"""

import math

import numpy as np


def imu_twist_to_base(v_imu, w_imu, R_base_imu, r_imu_base):
    """IMU frame'indeki twist'i base frame'ine çevirir. (v_base, w_base) döner."""
    v_imu = np.asarray(v_imu, float)
    w_imu = np.asarray(w_imu, float)
    v_point = v_imu + np.cross(w_imu, np.asarray(r_imu_base, float))
    R = np.asarray(R_base_imu, float)
    return R @ v_point, R @ w_imu


def rotate_covariance(cov3, R):
    """3x3 kovaryansı R ile döndürür: R Σ Rᵀ."""
    R = np.asarray(R, float)
    return R @ np.asarray(cov3, float) @ R.T


class VioHealth:
    """VIO çıktısının güvenilir olup olmadığına karar verir."""

    def __init__(self, max_speed=2.0, max_yaw_rate=2.5, max_jump=0.5, max_gap=0.5,
                 recovery_time=2.0):
        self.max_speed = max_speed          # m/s, robotun yapamayacağı hız
        self.max_yaw_rate = max_yaw_rate    # rad/s
        self.max_jump = max_jump            # m, ardışık iki poz arasında izin verilen max fark
        self.max_gap = max_gap              # s, bu kadar mesaj gelmezse takip kopmuş say
        self.recovery_time = recovery_time  # s, sorundan sonra tekrar güvenmek için beklenen süre
        self._last_t = None
        self._last_pos = None
        self._bad_until = -1.0
        self.reason = 'başlatılmadı'
        self.faults = 0

    def update(self, t, position, v_base, w_base, twist_cov_diag):
        """Yeni ölçüm. Ölçüm kullanılabilirse True döner."""
        fault = None
        if not all(math.isfinite(c) and c >= 0.0 for c in twist_cov_diag):
            fault = 'kovaryans bozuk'
        elif np.linalg.norm(v_base[:2]) > self.max_speed:
            fault = f'hız imkânsız ({np.linalg.norm(v_base[:2]):.1f} m/s)'
        elif abs(w_base[2]) > self.max_yaw_rate:
            fault = 'dönüş hızı imkânsız'
        elif self._last_t is not None:
            dt = t - self._last_t
            if dt > self.max_gap:
                fault = f'{dt:.1f} s veri gelmedi'
            elif dt > 0.0:
                jump = np.linalg.norm(np.asarray(position) - self._last_pos)
                expected = np.linalg.norm(v_base) * dt
                if jump - expected > self.max_jump:
                    fault = f'poz sıçraması ({jump:.2f} m)'
        self._last_t = t
        self._last_pos = np.asarray(position, float)

        if fault is not None:
            if self._bad_until < t:
                self.faults += 1
            self._bad_until = t + self.recovery_time
            self.reason = fault
            return False
        if t < self._bad_until:
            return False
        self.reason = 'OK'
        return True
