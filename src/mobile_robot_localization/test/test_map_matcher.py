"""Harita eşleştirme: kaydırılmış tahmini düzeltme, koridorda boyuna belirsizlik."""

import math

import numpy as np

from mobile_robot_localization.map_matcher import MapMatcher

RES = 0.05


def grid_with(walls):
    """walls: [(x0, y0, x1, y1)] dikdörtgen engeller; harita (-10..10)^2."""
    g = np.zeros((400, 400), dtype=np.uint8)
    for x0, y0, x1, y1 in walls:
        g[int((y0 + 10) / RES):int((y1 + 10) / RES) + 1, int((x0 + 10) / RES):int((x1 + 10) / RES) + 1] = 1
    return g


def scan_of(walls, pose, n=360, rmax=9.0):
    """Basit ışın izleme ile robot çerçevesinde tarama noktaları."""
    x, y, yaw = pose
    pts = []
    for a in np.linspace(-math.pi, math.pi, n, endpoint=False):
        for r in np.arange(0.2, rmax, 0.02):
            wx, wy = x + r * math.cos(yaw + a), y + r * math.sin(yaw + a)
            if any(x0 <= wx <= x1 and y0 <= wy <= y1 for x0, y0, x1, y1 in walls):
                pts.append((r * math.cos(a), r * math.sin(a)))
                break
    return np.array(pts)


ROOM = [(-6, -6, 6, -5.8), (-6, 5.8, 6, 6), (-6, -6, -5.8, 6), (5.8, -6, 6, 6), (1.0, 1.0, 1.5, 1.5)]


def test_corrects_shifted_estimate():
    m = MapMatcher(grid_with(ROOM), (-10.0, -10.0), RES)
    true = (0.3, -0.8, 0.2)
    pts = scan_of(ROOM, true)
    est, cov, score = m.match(pts, (0.5, -0.65, 0.2 + math.radians(2)))
    assert math.hypot(est[0] - true[0], est[1] - true[1]) < 0.06
    assert abs(est[2] - true[2]) < math.radians(1.0)
    assert math.sqrt(cov[0, 0]) < 0.1 and score > 0.5


def test_corridor_is_uncertain_along_axis():
    corridor = [(-9, 0.9, 9, 1.1), (-9, -1.1, 9, -0.9)]
    m = MapMatcher(grid_with(corridor), (-10.0, -10.0), RES)
    pts = scan_of(corridor, (0.0, 0.0, 0.0), rmax=4.0)       # uçları görmüyor
    out = m.match(pts, (0.0, 0.05, 0.0))
    if out is not None:
        _, cov, _ = out
        assert cov[0, 0] > 4 * cov[1, 1]                     # boyuna yönde belirsiz
