"""
Yeniden lokalizasyon kararı (kaçırılmış robot kurtarması).

EKF bir ölçümü, kendi belirsizliğine göre çok uzak bulursa Mahalanobis kapısında
reddediyor. Bu doğru: yanlış okunan marker'ı atmak gerekiyor. Ama EKF'nin kendisi
yanılmışsa (kayma, çarpma, elle itilme) doğru ölçümleri de sonsuza kadar
reddediyor. İkisini ayırmak için: kısa sürede birden fazla marker ölçümü kapı
dışında kalıyor VE bu ölçümler kendi aralarında tutarlıysa, yanılanın filtre
olduğuna karar veriyorum.

Yalçın OLGAÇ
"""

import math

import numpy as np


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class RelocalizationGuard:

    def __init__(self, gate=5.0, window=4.0, min_count=4, max_spread_xy=0.35,
                 max_spread_yaw=0.12, max_meas_std=0.3):
        self.gate = gate                    # Mahalanobis (σ), EKF kapısıyla aynı
        self.window = window                # s
        self.min_count = min_count
        self.max_spread_xy = max_spread_xy  # m, reddedilen ölçümler arası tutarlılık
        self.max_spread_yaw = max_spread_yaw
        # m, bundan belirsiz ölçüm sıfırlama kararına katılmaz: ayaklar arasından kısmen
        # görülen marker'ın 1-2 m belirsiz, yönü 20-30° yanlış çözümleri (birbirinin
        # kopyası olduklarından "tutarlı" görünüp) EKF'yi yanlış yere sıfırlıyordu
        self.max_meas_std = max_meas_std
        self.rejected = []                  # (t, x, y, yaw)

    def check(self, t, est, est_cov, meas, meas_cov):
        """
        est/meas: (x, y, yaw), *_cov: 3x3. Ölçüm kapı dışındaysa kaydeder.
        Yeniden lokalizasyon gerekiyorsa ortalama poz (x, y, yaw) döner, yoksa None.
        """
        innov = np.array([meas[0] - est[0], meas[1] - est[1], wrap(meas[2] - est[2])])
        S = np.asarray(est_cov) + np.asarray(meas_cov)
        try:
            d2 = float(innov @ np.linalg.solve(S, innov))
        except np.linalg.LinAlgError:
            return None
        self.rejected = [r for r in self.rejected if t - r[0] <= self.window]
        if d2 <= self.gate ** 2:
            self.rejected.clear()           # filtre ölçümlerle uyumlu
            return None
        mc = np.asarray(meas_cov)
        if math.sqrt(max(mc[0, 0], mc[1, 1], 0.0)) > self.max_meas_std:
            return None                     # belirsiz ölçüm: karar verdirmez
        if any(abs(r[0] - t) < 1e-6 for r in self.rejected):
            return None                     # aynı karenin tekrarı
        self.rejected.append((t, *meas))
        if len(self.rejected) < self.min_count:
            return None
        xs = np.array([r[1] for r in self.rejected])
        ys = np.array([r[2] for r in self.rejected])
        yaws = np.array([r[3] for r in self.rejected])
        mean_yaw = math.atan2(np.sin(yaws).mean(), np.cos(yaws).mean())
        spread_xy = max(np.ptp(xs), np.ptp(ys))
        spread_yaw = max(abs(wrap(a - mean_yaw)) for a in yaws)
        if spread_xy > self.max_spread_xy or spread_yaw > self.max_spread_yaw:
            return None                     # ölçümler de tutarsız: karar verme
        self.rejected.clear()
        return float(xs.mean()), float(ys.mean()), float(mean_yaw)
