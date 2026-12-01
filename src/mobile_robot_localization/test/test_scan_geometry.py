"""Lidar dejenerelik ölçütü: koridor / oda / koridor sonu duvarı."""

import numpy as np

from mobile_robot_localization.scan_geometry import (DegeneracyCheck, information_along,
                                                     scan_normals)

ANG = np.linspace(-np.pi, np.pi, 720, endpoint=False)
INC = ANG[1] - ANG[0]


def raycast(segments):
    """Basit 2D ışın izleme: lidar orijinde, segmentler [(p, q), ...]."""
    r = np.full(len(ANG), np.inf)
    for i, a in enumerate(ANG):
        d = np.array([np.cos(a), np.sin(a)])
        for p, q in segments:
            p, q = np.asarray(p, float), np.asarray(q, float)
            m = np.array([d, p - q]).T
            if abs(np.linalg.det(m)) < 1e-9:
                continue
            t, s = np.linalg.solve(m, p)
            if t > 0 and 0 <= s <= 1:
                r[i] = min(r[i], t)
    return r


CORRIDOR = [((-20, 0.9), (20, 0.9)), ((-20, -0.9), (20, -0.9))]
ROOM = [((-5, -5), (5, -5)), ((5, -5), (5, 5)), ((5, 5), (-5, 5)), ((-5, 5), (-5, -5))]


def test_corridor_has_no_forward_information():
    _, n = scan_normals(raycast(CORRIDOR), -np.pi, INC, max_range=12)
    assert information_along(n) < 0.01
    _, n = scan_normals(raycast(ROOM), -np.pi, INC, max_range=12)
    assert information_along(n) > 0.3


def test_check_flags_corridor_and_recovers_in_room():
    chk = DegeneracyCheck()
    corridor, room = raycast(CORRIDOR), raycast(ROOM)
    for _ in range(10):
        chk.update(corridor, -np.pi, INC)
    assert chk.degenerate
    for _ in range(10):
        chk.update(room, -np.pi, INC)
    assert not chk.degenerate
