"""
Yeniden lokalizasyon kararı testleri.

Yalçın OLGAÇ
"""

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from mobile_robot_localization.relocalization import RelocalizationGuard  # noqa: E402

EST_COV = np.diag([0.02 ** 2, 0.02 ** 2, math.radians(1) ** 2])
MEAS_COV = np.diag([0.3 ** 2, 0.3 ** 2, math.radians(3) ** 2])


def test_consistent_rejections_trigger_reset():
    g = RelocalizationGuard(min_count=4)
    est = (23.5, -5.25, -math.pi / 2)
    meas = (22.47, -5.85, math.radians(-113))
    out = None
    for k in range(4):
        out = g.check(k * 0.5, est, EST_COV, (meas[0] + 0.02 * k, meas[1], meas[2]), MEAS_COV)
    assert out is not None
    assert abs(out[0] - 22.5) < 0.1 and abs(math.degrees(out[2]) + 113) < 1


def test_inconsistent_outliers_do_not_reset():
    g = RelocalizationGuard(min_count=4)
    est = (10.0, 0.0, 0.0)
    out = None
    for k, meas in enumerate([(12, 0, 0), (8, 1, 1), (10, 3, -1), (13, -2, 0.5)]):
        out = g.check(k * 0.5, est, EST_COV, meas, MEAS_COV)
    assert out is None


def test_agreeing_measurement_clears_history():
    g = RelocalizationGuard(min_count=3)
    est = (0.0, 0.0, 0.0)
    g.check(0.0, est, EST_COV, (2.0, 0.0, 0.0), MEAS_COV)
    g.check(0.5, est, EST_COV, (2.0, 0.0, 0.0), MEAS_COV)
    g.check(1.0, est, EST_COV, (0.01, 0.0, 0.0), MEAS_COV)     # uyumlu
    assert g.check(1.5, est, EST_COV, (2.0, 0.0, 0.0), MEAS_COV) is None


def test_old_rejections_expire():
    g = RelocalizationGuard(min_count=3, window=2.0)
    est = (0.0, 0.0, 0.0)
    g.check(0.0, est, EST_COV, (2.0, 0.0, 0.0), MEAS_COV)
    g.check(0.5, est, EST_COV, (2.0, 0.0, 0.0), MEAS_COV)
    assert g.check(5.0, est, EST_COV, (2.0, 0.0, 0.0), MEAS_COV) is None


def test_uncertain_or_duplicate_measurements_do_not_trigger_reset():
    """Kopya ve belirsiz marker ölçümleri sıfırlama yaptırmamalı (simde σ=1.7'ye sıfırlıyordu)."""
    import numpy as np
    from mobile_robot_localization.relocalization import RelocalizationGuard
    g = RelocalizationGuard()
    est, est_cov = (0.0, 0.0, 0.0), np.diag([0.01, 0.01, 0.001])
    big = np.diag([1.2 ** 2, 1.2 ** 2, 0.1])
    for k in range(6):                                  # belirsiz ölçümler
        assert g.check(k * 0.2, est, est_cov, (2.0, 0.0, 0.0), big) is None
    small = np.diag([0.05 ** 2, 0.05 ** 2, 0.001])
    for _ in range(6):                                  # aynı zaman damgalı kopyalar
        assert g.check(5.0, est, est_cov, (2.0, 0.0, 0.0), small) is None
    out = None
    for k in range(4):                                  # farklı karelerden, kesin, tutarlı
        out = g.check(6.0 + k * 0.2, est, est_cov, (2.0, 0.0, 0.0), small) or out
    assert out is not None and abs(out[0] - 2.0) < 1e-6
