"""
VIO köprüsü testleri.

Yalçın OLGAÇ
"""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from mobile_robot_localization.vio_bridge import VioHealth, imu_twist_to_base  # noqa: E402

R_ID = np.eye(3)
IMU_ABOVE_BASE = [0.0, 0.0, -0.198]   # base orijini IMU'nun 19.8 cm altında


def test_pure_rotation_vertical_offset_gives_no_linear_velocity():
    # IMU base'in tam üstündeyse yerinde dönüşte base'in hızı sıfır olmalı
    v, w = imu_twist_to_base([0, 0, 0], [0, 0, 1.0], R_ID, IMU_ABOVE_BASE)
    assert np.allclose(v, 0.0) and np.isclose(w[2], 1.0)


def test_lever_arm_forward_offset():
    # IMU base'in 0.5 m önünde; robot yerinde dönerken IMU yanal hız ölçer,
    # base'e taşıyınca sıfır çıkmalı
    v, _ = imu_twist_to_base([0, 0.5, 0], [0, 0, 1.0], R_ID, [-0.5, 0, 0])
    assert np.allclose(v, 0.0)


def test_rotated_imu():
    # IMU 90° dönük monte edilmiş: IMU x'i base y'si
    R = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])
    v, _ = imu_twist_to_base([1.0, 0, 0], [0, 0, 0], R, [0, 0, 0])
    assert np.allclose(v, [0, 1.0, 0])


def test_health_rejects_impossible_speed_then_recovers():
    h = VioHealth(max_speed=2.0, recovery_time=1.0)
    assert h.update(0.0, [0, 0, 0], [0.5, 0, 0], [0, 0, 0], [1e-4] * 3)
    assert not h.update(0.1, [0.05, 0, 0], [5.0, 0, 0], [0, 0, 0], [1e-4] * 3)
    assert not h.update(0.5, [0.25, 0, 0], [0.5, 0, 0], [0, 0, 0], [1e-4] * 3)  # bekleme
    assert not h.update(0.9, [0.45, 0, 0], [0.5, 0, 0], [0, 0, 0], [1e-4] * 3)
    assert h.update(1.2, [0.6, 0, 0], [0.5, 0, 0], [0, 0, 0], [1e-4] * 3)
    assert h.faults == 1


def test_health_rejects_pose_jump_and_gap():
    h = VioHealth(max_jump=0.5, max_gap=0.5)
    assert h.update(0.0, [0, 0, 0], [0.5, 0, 0], [0, 0, 0], [1e-4] * 3)
    assert not h.update(0.1, [3.0, 0, 0], [0.5, 0, 0], [0, 0, 0], [1e-4] * 3)
    h2 = VioHealth(max_gap=0.5)
    h2.update(0.0, [0, 0, 0], [0, 0, 0], [0, 0, 0], [1e-4] * 3)
    assert not h2.update(2.0, [0, 0, 0], [0, 0, 0], [0, 0, 0], [1e-4] * 3)


def test_health_rejects_nan_covariance():
    h = VioHealth()
    assert not h.update(0.0, [0, 0, 0], [0, 0, 0], [0, 0, 0], [float('nan'), 1, 1])
