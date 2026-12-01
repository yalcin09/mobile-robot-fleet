"""
Ön işleme modüllerinin testleri (ROS gerektirmez).

    python3 -m pytest test/test_preprocessing.py

Yalçın OLGAÇ
"""

import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from mobile_robot_localization.gyro_bias import GyroBiasEstimator  # noqa: E402
from mobile_robot_localization.motion_state import StationaryDetector  # noqa: E402
from mobile_robot_localization.slip_detector import (SlipDetector,  # noqa: E402
                                                     shape_wheel_covariance)


def test_stationary_needs_hold_time():
    det = StationaryDetector(still_time=0.8)
    assert not det.update(0.0, 0.0, 0.0)
    assert not det.update(0.5, 0.0, 0.0)
    assert det.update(0.9, 0.0, 0.0)
    assert not det.update(1.0, 0.2, 0.0)   # hareket başlayınca hemen düşmeli


def test_bias_converges_while_still():
    random.seed(0)
    est = GyroBiasEstimator(noise_std=0.003)
    true_bias = 0.0045
    for _ in range(500):                    # 100 Hz, 5 s duruş
        est.predict(0.01)
        est.update(true_bias + random.gauss(0, 0.003), 0.01, stationary=True)
    assert est.calibrated
    assert abs(est.bias - true_bias) < 5e-4
    assert abs(est.corrected(true_bias)) < 5e-4


def test_bias_not_learned_while_moving_or_pushed():
    est = GyroBiasEstimator()
    est.update(0.3, 0.01, stationary=False)
    assert est.bias == 0.0
    est.update(0.3, 0.01, stationary=True)  # dururken büyük dönüş: dışarıdan itilmiş
    assert est.bias == 0.0


def test_bias_uncertainty_grows_without_calibration():
    est = GyroBiasEstimator(initial_std=0.001, random_walk=1e-3)
    v0 = est.variance
    est.predict(100.0)
    assert est.variance > v0


def test_angular_slip_detected_and_held():
    slip = SlipDetector(confirm_time=0.15, hold_time=0.5)
    t = 0.0
    for _ in range(20):                     # 50 Hz, tekerlek dönüyor gyro dönmüyor
        slip.update_wheel(0.0, 0.5)
        slip.check_angular(t, 0.0)
        t += 0.02
    assert slip.state(t)[0]
    for _ in range(10):                     # düzeldi ama hold süresi dolmadı
        slip.update_wheel(0.0, 0.0)
        slip.check_angular(t, 0.0)
        t += 0.02
    assert slip.state(t)[0]
    assert not slip.state(t + 1.0)[0]
    assert slip.events == 1


def test_no_false_slip_on_agreement():
    slip = SlipDetector()
    for i in range(100):
        slip.update_wheel(0.5, 0.3)
        slip.check_angular(i * 0.02, 0.31)
        slip.check_linear(i * 0.02, 0.49)
    assert slip.state(2.0) == (False, False)


def test_covariance_shaping():
    base = [0.0] * 36
    base[0], base[35] = 1e-4, 1e-4
    assert shape_wheel_covariance(base, True, False, False)[0] == 1e-6
    slipped = shape_wheel_covariance(base, False, True, True, inflation=100.0, slip_floor=1.0)
    assert slipped[35] == 1.0          # alt sınır devreye girmeli
    assert slipped[0] == 1.0
    big = [0.0] * 36
    big[0], big[35] = 0.1, 0.1
    assert shape_wheel_covariance(big, False, True, False, inflation=100.0)[35] == 10.0
