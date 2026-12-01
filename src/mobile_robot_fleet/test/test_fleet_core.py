"""
Filo çekirdek modüllerinin testleri (ROS gerektirmez).

    python3 -m pytest test/test_fleet_core.py

Yalçın OLGAÇ
"""

import math

import numpy as np
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from mobile_robot_fleet.follower import FollowerConfig, PathFollower  # noqa: E402
from mobile_robot_fleet.graph import RoadGraph  # noqa: E402
from mobile_robot_fleet.safety import SafetyField  # noqa: E402
from mobile_robot_fleet.tasks import QUEUED, TaskBook  # noqa: E402
from mobile_robot_fleet.traffic import TrafficManager  # noqa: E402

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')
GRAPH = os.path.join(CONFIG, 'factory_small_graph.yaml')
LARGE_GRAPH = os.path.join(CONFIG, 'factory_graph.yaml')


def graph():
    return RoadGraph.from_yaml(GRAPH)


def test_every_station_reachable_from_every_station():
    g = graph()
    st = g.stations()
    assert len(st) == 10
    for a in st:
        for b in st:
            assert g.shortest_path(a, b) is not None, (a, b)


def test_route_follows_one_way_lanes():
    g = graph()
    path = g.shortest_path('RAF-1', 'AKTARMA-2')
    # RAF-1 kuzeyde, AKTARMA-2 güneybatıda: doğuya gidip döngüyle batıya dönmeli
    assert path[0] == 'RAF-1' and path[-1] == 'AKTARMA-2'
    assert 'A_23.5' in path and 'B_23.5' in path
    # hiçbir ara durak başka bir istasyon olmamalı
    assert not any(n in g.stations() for n in path[1:-1])


def test_traffic_two_robots_cannot_share_node():
    t = TrafficManager(lookahead=2)
    p1 = ['B_20.5', 'B_17.5', 'B_15.5', 'B_13.5']
    p2 = ['B_23.5', 'B_20.5', 'B_17.5']
    a1 = t.update('r1', p1, 0)
    a2 = t.update('r2', p2, 0)
    assert a1 == 2
    assert a2 == 0                         # B_20.5 r1'de
    assert t.blocked_by('r2', p2, a2) == 'r1'
    t.update('r1', p1, 2)                  # r1 ilerledi, arkayı bıraktı
    assert t.update('r2', p2, 0) >= 1


def test_traffic_parked_robot_blocks_station():
    t = TrafficManager()
    t.hold('r1', 'PARK-1')
    allowed = t.update('r2', ['B_13.5', 'PARK-1'], 0)
    assert allowed == 0


def test_task_assignment_nearest_robot():
    g = graph()
    book = TaskBook()
    task = book.add('RAF-3', 'AKTARMA-1')
    assert task.state == QUEUED

    def cost(a, b):
        p = g.shortest_path(a, b)
        return g.path_length(p) if p else None
    chosen = book.choose_robot(task, [('uzak', 'AKTARMA-2'), ('yakin', 'A_13.5')], cost)
    assert chosen == 'yakin'


def test_follower_reaches_goal_and_aligns():
    f = PathFollower(FollowerConfig(max_speed=0.7))
    f.set_path([(0, 0), (3, 0), (3, 3)], goal_yaw=math.pi / 2)
    x, y, yaw, dt = 0.0, 0.0, 0.0, 0.05
    for _ in range(2000):
        v, w, state = f.step(x, y, yaw, allowed_index=2, dt=dt)
        if state == 'done':
            break
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w * dt
    assert state == 'done'
    assert math.hypot(x - 3, y - 3) < 0.12
    assert abs(math.atan2(math.sin(yaw - math.pi / 2), math.cos(yaw - math.pi / 2))) < 0.06


def test_follower_holds_at_allowed_index():
    f = PathFollower()
    f.set_path([(0, 0), (3, 0), (6, 0)])
    x, yaw, dt = 0.0, 0.0, 0.05
    for _ in range(1000):
        v, w, state = f.step(x, 0.0, yaw, allowed_index=1, dt=dt)
        x += v * dt
    assert state == 'holding'
    assert abs(x - 3.0) < 0.15


def test_safety_stops_for_obstacle_in_corridor():
    s = SafetyField()
    assert s.nearest_ahead([(2.0, 1.5)]) == math.inf      # koridor dışında
    d = s.nearest_ahead([(1.0, 0.1)])
    assert abs(d - 0.22) < 1e-6
    assert s.speed_scale(d) == 0.0
    assert s.speed_scale(5.0) == 1.0


def test_docking_field_allows_close_approach():
    s = SafetyField()
    assert s.speed_scale(0.3) == 0.0                 # normal alanda durur
    assert s.speed_scale(0.3, docking=True) > 0.0    # yanaşmada devam eder
    assert s.speed_scale(0.05, docking=True) == 0.0


def test_lane_clearance():
    g = graph()
    assert g.distance_to_lanes(10.0, -1.25) < 1.5        # iki şeridin ortası: kapatır
    assert g.distance_to_lanes(10.0, 2.0) >= 1.5         # şeritten 2 m kuzey: serbest
    assert 'A_9.5' in g.nodes_near(9.6, 0.3, 1.6)


def test_traffic_keeps_current_node_when_path_revisits_it():
    # haritalama turu: B_1.5 -> AKTARMA-2 -> B_1.5; AKTARMA-2'de başka robot var
    t = TrafficManager(lookahead=2)
    t.hold('r2', 'AKTARMA-2')
    path = ['B_4.0', 'B_1.5', 'AKTARMA-2', 'B_1.5', 'B_-1.5']
    allowed = t.update('r3', path, 1)
    assert allowed == 1
    assert t.holder('B_1.5') == 'r3'          # üstünde durduğu düğüm bırakılmamalı
    assert t.update('r2', ['AKTARMA-2', 'B_1.5', 'B_-1.5'], 0) == 0


def test_robot_does_not_wait_at_spur_mouth():
    # robot1 RAF-1 kolunda yüklü; robot3 kolun ağzına (A_2.0) gelip RAF-1'e girmek istiyor
    g = graph()
    t = TrafficManager(lookahead=2, no_wait=g.junctions())
    assert 'A_2.0' in g.junctions() and 'A_5.5' not in g.junctions()
    t.hold('r1', 'RAF-1')
    allowed = t.update('r3', ['A_-1.5', 'A_2.0', 'RAF-1'], 0)
    assert allowed == 0                    # ağızda değil, bir önceki düğümde bekle
    assert t.holder('A_2.0') is None
    # r1 kolundan çıkabilmeli
    assert t.update('r1', ['RAF-1', 'A_2.0', 'A_5.5'], 0) == 2


def test_consecutive_junctions_do_not_freeze_robot():
    # PARK-2'den çıkış: B_15.5 ve B_13.5 art arda kol ağzı, B_11.0 normal
    g = graph()
    t = TrafficManager(lookahead=2, no_wait=g.junctions())
    path = ['PARK-2', 'B_15.5', 'B_13.5', 'B_11.0', 'B_8.5']
    assert t.update('r2', path, 0) == 3          # zincirin sonuna kadar
    t2 = TrafficManager(lookahead=2, no_wait=g.junctions())
    t2.hold('x', 'B_11.0')
    assert t2.update('r2', path, 0) == 0         # zincir kapalı: istasyonda bekle
    assert t2.holder('B_15.5') is None


def test_follower_reverses_out_of_station():
    # robot istasyonda kuzeye bakıyor, rota güneye: ilk parça geri geri
    f = PathFollower()
    f.set_path([(2.0, 5.0), (2.0, 0.0), (5.5, 0.0)], reverse_first=True)
    x, y, yaw, dt = 2.0, 5.0, math.pi / 2, 0.05
    saw_reverse = False
    for _ in range(3000):
        v, w, state = f.step(x, y, yaw, allowed_index=2, dt=dt)
        if state == 'reversing':
            saw_reverse = True
            assert v <= 0.0 and abs(w) < 0.3        # dönmeden geri
        if state == 'done':
            break
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w * dt
    assert saw_reverse and state == 'done'
    assert math.hypot(x - 5.5, y) < 0.15


def test_safety_rear_corridor():
    s = SafetyField()
    assert s.nearest_behind([(-1.0, 0.0)]) < 0.25
    assert s.nearest_behind([(1.0, 0.0)]) == math.inf


def test_large_factory_all_stations_reachable_and_spurs_clear():
    g = RoadGraph.from_yaml(LARGE_GRAPH)
    st = g.stations()
    assert len(st) == 30
    for a in st:
        for b in st:
            assert g.shortest_path(a, b) is not None, (a, b)
    # aynı şeride bağlı kollar birbirine 1.9 m'den yakın değil
    by_link = {}
    for n in st:
        link = next(a for a, outs in g.adj.items() if n in outs)
        by_link.setdefault(link[:2], []).append(g.nodes[n]['x'])
    for xs in by_link.values():
        xs.sort()
        assert all(b - a >= 1.9 for a, b in zip(xs, xs[1:])), xs
    # 4+3+3 park
    parks = g.stations('parking')
    assert sum(g.nodes[p]['x'] > 45 for p in parks) == 3
    assert sum(g.nodes[p]['y'] > 0 for p in parks) == 3


def test_narrow_corridor_one_robot_at_a_time():
    g = RoadGraph.from_yaml(LARGE_GRAPH)
    t = TrafficManager(lookahead=2, no_wait=g.no_wait_nodes())
    into_room = g.shortest_path('A_32', 'YEDEK-1')
    out_room = g.shortest_path('RB_52', 'SEVK-4')
    assert 'K1' in into_room and 'K1' in out_room
    start = into_room.index('A_36')           # r1 koridor ağzından önceki bekleme noktasında
    a1 = t.update('r1', into_room, start)
    # r1 koridorun tamamını ve odadaki ilk bekleme düğümüne kadar tek seferde aldı
    assert into_room[a1] not in g.no_wait_nodes() and 'K2' in into_room[:a1 + 1]
    # karşıdan gelen r2 koridora giremez, bulunduğu yerde bekler (ağzı tıkamadan)
    a2 = t.update('r2', out_room, 0)
    assert out_room[a2] == 'RB_50'            # ağızdan önceki bekleme noktasında durur
    assert all(t.holder(n) != 'r2' for n in ('RIN', 'K0', 'K1', 'K2', 'M'))


def test_marker_correction_applies_offset_at_stamp():
    from mobile_robot_fleet.docking import MarkerCorrection
    mc = MarkerCorrection()
    for k in range(10):
        mc.add_pose(k * 0.1, (k * 0.1, 0.0, 0.0))      # EKF: x ekseninde ilerliyor
    # t=0.5'te marker robotu 0.2 m solda ölçüyor
    assert mc.add_marker(0.5, (0.5, 0.2, 0.0), 0.03, 0.02)
    x, y, _ = mc.corrected((0.9, 0.0, 0.0), 0.9)
    assert abs(x - 0.9) < 1e-9 and abs(y - 0.2) < 1e-9
    # belirsiz ya da çok uzak ölçüm reddedilir, eski düzeltme süresi dolar
    assert not mc.add_marker(0.6, (0.6, 0.2, 0.0), 0.5, 0.02)
    assert not mc.add_marker(0.6, (3.0, 0.0, 0.0), 0.03, 0.02)
    # yönü ters (ya da onlarca derece farklı) çözüm düzeltme olarak kullanılmaz
    assert not mc.add_marker(0.6, (0.6, 0.0, 3.1), 0.03, 0.02)
    assert not mc.add_marker(0.6, (0.6, 0.0, 0.5), 0.03, 0.02)
    assert mc.corrected((1.0, 0.0, 0.0), 30.0) == (1.0, 0.0, 0.0)


def test_docking_field_ignores_stand_legs():
    f = SafetyField()
    # sehpa ayaklarının iç kenarı 0.57 m; 2° yön hatasıyla 1 m önde ~0.54 m'de görünüyor
    legs = [(1.0, 0.54), (1.0, -0.54)]
    assert f.nearest_ahead(legs) < 0.3           # normal alan: engel
    assert f.nearest_ahead(legs, docking=True) == float('inf')


def test_undocking_rear_field_ignores_stand_legs():
    f = SafetyField()
    rear_legs = [(-0.83, 0.54), (-0.83, -0.54)]   # robot sehpanın altında, arka ayaklar
    assert f.nearest_behind(rear_legs) < 0.1
    assert f.nearest_behind(rear_legs, docking=True) == float('inf')


def test_stuck_robot_releases_lookahead_for_others():
    """Takılan robot sadece bulunduğu yeri tutunca arkadaki robot geçebiliyor."""
    g = RoadGraph.from_yaml(LARGE_GRAPH)
    t = TrafficManager(lookahead=2, no_wait=g.no_wait_nodes())
    out = g.shortest_path('URETIM-1', 'SEVK-2')          # sehpadan çıkış rotası
    t.update('r1', out, 0)
    assert t.holder('B_10') == 'r1'
    passing = g.shortest_path('B_12', 'B_4')
    assert t.update('r2', passing, 0) == 0              # r2 B_10'u alamıyor
    # r1 takıldı: sadece gövdesinin olduğu istasyonu tutuyor
    t.release_all('r1', keep=('URETIM-1',))
    assert t.update('r2', passing, 0) > 0


def test_wait_cycle_detection():
    from mobile_robot_fleet.traffic import find_wait_cycles
    assert find_wait_cycles({'a': 'b', 'b': 'a'}) == [['a', 'b']]
    cyc = find_wait_cycles({'a': 'b', 'b': 'c', 'c': 'a', 'd': 'a'})
    assert len(cyc) == 1 and sorted(cyc[0]) == ['a', 'b', 'c']
    assert find_wait_cycles({'a': 'b', 'b': 'c'}) == []      # zincir, döngü değil


def test_plan_rules_closed_edges_zones_speed():
    from mobile_robot_fleet.graph import RoadGraph
    nodes = {'a': {'x': 0, 'y': 0, 'type': 'lane'}, 'b': {'x': 4, 'y': 0, 'type': 'lane'},
             'c': {'x': 8, 'y': 0, 'type': 'lane'}, 'd': {'x': 4, 'y': 12, 'type': 'lane'}}
    edges = [['a', 'b'], ['b', 'c'], ['a', 'd'], ['d', 'c']]
    zones = [{'name': 'gecit', 'type': 'crossing', 'polygon': [[3, -1], [5, -1], [5, 1], [3, 1]]}]
    g = RoadGraph(nodes, edges, zones)
    assert g.segment_speed('a', 'b') == 0.3            # insan geçidinden geçiyor
    assert 'b' in g.no_wait_nodes()                    # geçidin ortasında durulmaz
    assert g.shortest_path('a', 'c') == ['a', 'b', 'c']
    g.closed_edges.add(('b', 'c'))                     # yol kapandı: alternatif
    assert g.shortest_path('a', 'c') == ['a', 'd', 'c']
    g.zones.append(__import__('mobile_robot_fleet.graph', fromlist=['Zone']).Zone(
        'yasak', 'no_go', [[3, 11], [5, 11], [5, 13], [3, 13]]))
    assert g.shortest_path('a', 'c') is None           # iki yol da kapalı
    d = g.to_dict()
    g2 = RoadGraph.from_dict(d)
    assert g2.closed_edges == {('b', 'c')} and len(g2.zones) == 2


def _box_points(x0, x1, y0, y1, step=0.05):
    """Robot çerçevesinde dikdörtgen engelin lidara görünen ön ve yan yüzleri."""
    pts = [(x0, y) for y in np.arange(y0, y1, step)]
    pts += [(x, y0) for x in np.arange(x0, x1, step)] + [(x, y1) for x in np.arange(x0, x1, step)]
    return np.array(pts)


def test_detour_goes_around_free_side_and_returns_to_lane():
    from mobile_robot_fleet.bypass import plan_detour
    # önde 1.5 m'de 0.8 m genişliğinde palet, sağ tarafta 1 m'de duvar
    pallet = _box_points(1.5, 2.3, -0.4, 0.4)
    wall = np.array([(x, -1.0) for x in np.arange(0.0, 5.0, 0.05)])
    pts = np.vstack([pallet, wall])
    route = plan_detour(pts, (0.0, 0.0, 0.0))
    assert route is not None
    (x1, y1), (x2, y2), (x3, y3) = route
    assert y1 > 1.0 and abs(y2 - y1) < 1e-9        # soldan dolaşıyor
    assert x2 > 2.3 + 0.78 and abs(y3) < 1e-9      # engeli geçip şeride dönüyor


def test_detour_refused_when_no_room():
    from mobile_robot_fleet.bypass import plan_detour
    pallet = _box_points(1.5, 2.3, -0.4, 0.4)
    walls = np.array([(x, s * 1.1) for x in np.arange(0.0, 5.0, 0.05) for s in (1, -1)])
    assert plan_detour(np.vstack([pallet, walls]), (0.0, 0.0, 0.0)) is None


def test_static_watch_ignores_moving_obstacle():
    from mobile_robot_fleet.bypass import StaticObstacleWatch
    w = StaticObstacleWatch()
    moving = [w.update(t * 0.5, np.array([[1.5 + t * 0.2, 0.0]]), (0, 0, 0)) for t in range(12)]
    assert not any(moving)
    w.reset()
    still = [w.update(t * 0.5, np.array([[1.5, 0.0]]), (0, 0, 0)) for t in range(12)]
    assert still[-1] and not still[0]


def test_detour_clears_corner_of_rotated_pallet():
    """Şerit dışına taşan palet köşesi de sapma mesafesine girmeli (simde robot sıyırdı)."""
    from mobile_robot_fleet.bypass import BODY_HALF, plan_detour
    c, s = math.cos(0.3), math.sin(0.3)
    corners = [(-0.5, -0.6), (0.5, -0.6), (0.5, 0.6), (-0.5, 0.6)]
    world = [(2.4 + x * c - y * s, 0.3 + x * s + y * c) for x, y in corners]
    pts = []
    for (ax, ay), (bx, by) in zip(world, world[1:] + world[:1]):
        for t in np.linspace(0, 1, 30):
            pts.append((ax + t * (bx - ax), ay + t * (by - ay)))
    pts = np.array(pts)
    visible = pts[pts[:, 0] < 2.9]                     # arka yüz görünmüyor
    route = plan_detour(visible, (0.0, 0.0, 0.0))
    assert route is not None
    top = max(p[1] for p in pts)
    lat = route[1][1]
    assert lat > 0 and lat - BODY_HALF > top + 0.2 or lat < 0


def test_dynamic_detour_widens_when_back_of_obstacle_is_wider():
    """Engelin önü dar, arkası geniş: yandan geçerken görülen arka kısım kaymayı artırmalı."""
    from mobile_robot_fleet.bypass import BODY_HALF, DetourPlanner
    planner = DetourPlanner((0.0, 0.0), (20.0, 0.0))
    # ön kısım: sağa biraz taşkın (l: -0.2..0.4), s=3.0'te: soldan dolaşmalı
    front = np.array([(3.0, l) for l in np.arange(-0.2, 0.41, 0.05)])
    planner.add_scan(front, (0.0, 0.0, 0.0))
    lat1 = planner.plan((0.0, 0.0, 0.0))[0][1]
    assert lat1 < 0                                          # dar taraf: sağ
    # robot sağa çıktı, arka kısım göründü: s=4.0'te sağa 0.5 m'ye kadar taşıyor
    # (noktalar robot çerçevesinde: robot (1.5, lat1)'de)
    back = np.array([(4.0 - 1.5, l - lat1) for l in np.arange(-0.5, 0.41, 0.05)])
    planner.add_scan(back, (1.5, lat1, 0.0))
    lat2 = planner.plan((1.5, lat1, 0.0))[0][1]
    assert lat2 < lat1                                       # aynı taraf, daha geniş
    assert -lat2 - BODY_HALF >= 0.5 + 0.3                    # gövde ile engel arası pay


def test_dynamic_detour_stops_when_no_room():
    from mobile_robot_fleet.bypass import DetourPlanner
    planner = DetourPlanner((0.0, 0.0), (20.0, 0.0))
    wide = np.array([(3.0, l) for l in np.arange(-1.6, 1.61, 0.05)])
    planner.add_scan(wide, (0.0, 0.0, 0.0))
    assert planner.plan((0.0, 0.0, 0.0)) is None


def test_perception_finds_person_legs_and_unknown_box_but_not_walls():
    from mobile_robot_fleet.perception import StaticMap, classify, clusters, detect
    grid = np.zeros((400, 400), dtype=np.uint8)            # 0.05 m, köşe (-10, -10)
    grid[int((4.85 + 10) / 0.05):int((5.15 + 10) / 0.05), int(5 / 0.05):int(15 / 0.05)] = 1
    static = StaticMap(grid, (-10.0, -10.0), 0.05)
    wall = [(x, 4.85) for x in np.arange(-3, 3, 0.05)]
    leg1 = [(2.0 + 0.06 * math.cos(a), 1.0 + 0.06 * math.sin(a)) for a in np.linspace(-1.5, 1.5, 6)]
    leg2 = [(2.0 + 0.06 * math.cos(a), 1.3 + 0.06 * math.sin(a)) for a in np.linspace(-1.5, 1.5, 6)]
    box = [(4.0, y) for y in np.arange(-1.0, 0.0, 0.05)]
    dets = detect(np.array(wall + leg1 + leg2 + box), static, [], (-5.0, -5.0))
    kinds = sorted(d[0] for d in dets)
    assert kinds == ['engel', 'insan']
    person = next(d for d in dets if d[0] == 'insan')
    assert abs(person[1] - 2.0) < 0.15 and abs(person[2] - 1.15) < 0.1


def test_tracker_forgets_unseen_people():
    from mobile_robot_fleet.perception import Tracker
    tr = Tracker()
    tr.update(0.0, [('insan', 1.0, 1.0, 0.5, 0.5)], 'r1')
    tr.update(0.2, [('insan', 1.05, 1.0, 0.5, 0.5)], 'r1')
    assert len(tr.alive(0.3)) == 1
    assert tr.alive(5.0) == []


def test_box_face_cut_by_robot_body_is_not_a_person():
    """Robot kutuya yaklaşınca ön yüzün iki ucu bacak çifti sanılmamalı."""
    from mobile_robot_fleet.perception import StaticMap, detect
    static = StaticMap(np.zeros((400, 400), dtype=np.uint8), (-10.0, -10.0), 0.05)
    face = np.array([(1.15, y) for y in np.arange(-0.5, 0.51, 0.02)])     # kutu ön yüzü
    dets = detect(face, static, [], (0.0, 0.0, 0.0))
    assert [d[0] for d in dets] == ['engel']
    # eski daire kesmesi (0.95 m) ortayı siliyordu: yine de iki uç düz yüzey -> insan değil
    ends = np.array([p for p in face if abs(p[1]) > 0.55 * 0.6])
    dets = detect(ends, static, [], (-5.0, -5.0, 0.0))
    assert 'insan' not in [d[0] for d in dets]


def test_tracker_majority_vote():
    from mobile_robot_fleet.perception import Tracker
    tr = Tracker()
    for k in range(6):
        tr.update(k * 0.1, [('engel', 1.0, 1.0, 1.0, 1.0)], 'r1')
    tr.update(0.7, [('insan', 1.0, 1.0, 0.5, 0.5)], 'r1')       # tek yanlış kare
    assert tr.alive(0.8)[0]['kind'] == 'engel'


def test_stand_axis_from_legs_measures_offset_and_angle():
    from mobile_robot_fleet.docking import stand_axis_from_legs
    # sehpa ekseni robota göre 0.12 m solda ve 4° dönük; ayaklar eksenden ±0.6 m, 1.62 m arayla
    off, ang = 0.12, math.radians(4)
    pts = []
    for along in (1.2, 2.82):
        for side in (0.6, -0.6):
            cx = along * math.cos(ang) - side * math.sin(ang)
            cy = off + along * math.sin(ang) + side * math.cos(ang)
            for a in np.linspace(0, 2 * math.pi, 8, endpoint=False):
                pts.append((cx + 0.03 * math.cos(a), cy + 0.03 * math.sin(a)))
    c0, c1 = stand_axis_from_legs(np.array(pts))
    assert abs(c0 - off) < 0.03 and abs(math.atan(c1) - ang) < math.radians(1.0)
    assert stand_axis_from_legs(np.array([(1.0, 0.6), (1.1, 0.6), (1.2, 0.6)])) is None


def test_detour_must_end_within_segment():
    """Dönüş noktası parçanın sonunu geçecekse sapma yok (robot koridora taşmıştı)."""
    from mobile_robot_fleet.bypass import DetourPlanner
    short = DetourPlanner((0.0, 0.0), (4.0, 0.0))        # 4 m sonra rota dönüyor
    short.add_scan(np.array([(3.0, l) for l in np.arange(-0.3, 0.31, 0.05)]), (0.0, 0.0, 0.0))
    assert short.plan((0.0, 0.0, 0.0)) is None
    long = DetourPlanner((0.0, 0.0), (20.0, 0.0))
    long.add_scan(np.array([(3.0, l) for l in np.arange(-0.3, 0.31, 0.05)]), (0.0, 0.0, 0.0))
    assert long.plan((0.0, 0.0, 0.0)) is not None


def test_detour_never_points_backwards():
    """Engel robotun yanında/gerisinde kalınca sapma noktaları hep robotun önünde."""
    from mobile_robot_fleet.bypass import DetourPlanner
    p = DetourPlanner((0.0, 0.0), (20.0, 0.0))
    p.add_scan(np.array([(4.0, l) for l in np.arange(-0.3, 0.31, 0.05)]), (0.0, 0.0, 0.0))
    first = p.plan((0.0, 0.0, 0.0))
    assert first is not None
    later = p.plan((5.5, 1.2, 0.0))
    assert later is not None and all(x > 5.5 for x, _ in later)


def test_follower_counts_passed_node():
    """Sapmadan düğümün ilerisine dönen robot düğümü geçmiş sayar, izin sonunda durur."""
    from mobile_robot_fleet.follower import PathFollower
    f = PathFollower()
    f.set_path([(0.0, 0.0), (4.0, 0.0), (8.0, 0.0), (12.0, 0.0)])
    f.index = 1
    v, w, status = f.step(9.0, 0.3, 0.0, 2, 0.05)
    assert f.reached >= 2 and status == 'holding' and v == 0.0
