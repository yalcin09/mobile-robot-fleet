"""
Fabrika yol ağı ve yol planı.

Düğümler şerit noktaları ve istasyonlar, kenarlar yönlü. Çift yönlü yol iki ayrı
kenar. Kenar ağırlığı mesafe; istasyon kollarına küçük bir ceza ekliyorum ki rota
gereksiz yere bir istasyonun içinden geçmesin.

Yol planı (editörde çizilen her şey) bu sınıfta:
  - kenar özellikleri: hız sınırı, dar koridor (aynı anda tek robot)
  - bölgeler: hız bölgesi, yasak alan, insan geçidi (çokgen)
  - kapalı kenar/düğüm: arıza, temizlik; rota bunlardan geçmez
  - bekleme noktası: dar koridora girecek robotun beklediği düğüm

YAML biçimi (eski [a, b] kenar listesi de geçerli):
  nodes: {ad: {x, y, type, [yaw], [wait: true]}}
  edges: [[a, b], {from: a, to: b, speed: 0.5, corridor: true}, ...]
  zones: [{name, type: speed|no_go|crossing, polygon: [[x, y], ...], speed}]
  closed_edges: [[a, b]]   closed_nodes: [ad]

Yalçın OLGAÇ
"""

import heapq
import math

import yaml

STATION_TYPES = ('rack', 'transfer', 'charger', 'parking', 'production', 'shipping',
                 'receiving')
# yük sehpası olan istasyonlar: görev alma/bırakma noktası, çıkış geri geri
STAND_TYPES = ('rack', 'transfer', 'production', 'shipping', 'receiving')
ZONE_TYPES = ('speed', 'no_go', 'crossing')
CROSSING_SPEED = 0.3        # m/s, insan geçidinde hız (bölgede ayrıca verilmemişse)


def point_in_polygon(x, y, poly):
    """Işın atma ile nokta-çokgen testi."""
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


class Zone:
    """Haritada çizilmiş bölge."""

    def __init__(self, name, kind, polygon, speed=None):
        if kind not in ZONE_TYPES:
            raise ValueError(f'bilinmeyen bölge türü: {kind}')
        self.name = name
        self.kind = kind
        self.polygon = [tuple(map(float, p)) for p in polygon]
        if speed is None and kind == 'crossing':
            speed = CROSSING_SPEED
        self.speed = speed

    def contains(self, x, y):
        return point_in_polygon(x, y, self.polygon)

    def to_dict(self):
        d = {'name': self.name, 'type': self.kind, 'polygon': [list(p) for p in self.polygon]}
        if self.speed is not None:
            d['speed'] = float(self.speed)
        return d


class RoadGraph:
    """Yönlü yol ağı, yol planı kuralları ve en kısa rota."""

    def __init__(self, nodes, edges, zones=(), closed_edges=(), closed_nodes=()):
        self.nodes = {n: dict(d) for n, d in nodes.items()}   # ad -> {x, y, type, ...}
        self.adj = {name: [] for name in self.nodes}
        self.edge_attr = {}                                   # (a, b) -> {speed, corridor}
        for e in edges:
            a, b, attr = self._parse_edge(e)
            if a not in self.nodes or b not in self.nodes:
                raise ValueError(f'tanımsız düğüm: {a} -> {b}')
            if b not in self.adj[a]:
                self.adj[a].append(b)
            self.edge_attr[(a, b)] = attr
        self.zones = [z if isinstance(z, Zone) else
                      Zone(z['name'], z['type'], z['polygon'], z.get('speed')) for z in zones]
        self.closed_edges = {tuple(e) for e in closed_edges}
        self.closed_nodes = set(closed_nodes)

    @staticmethod
    def _parse_edge(e):
        if isinstance(e, dict):
            attr = {k: e[k] for k in ('speed', 'corridor') if k in e}
            return e['from'], e['to'], attr
        return e[0], e[1], {}

    @classmethod
    def from_yaml(cls, path):
        with open(path) as f:
            data = yaml.safe_load(f)
        return cls.from_dict(data)

    @classmethod
    def from_dict(cls, data):
        return cls(data['nodes'], data['edges'], data.get('zones', ()),
                   data.get('closed_edges', ()), data.get('closed_nodes', ()))

    def to_dict(self):
        edges = []
        for a, outs in self.adj.items():
            for b in outs:
                attr = self.edge_attr.get((a, b), {})
                edges.append({'from': a, 'to': b, **attr} if attr else [a, b])
        return {'nodes': self.nodes, 'edges': edges,
                'zones': [z.to_dict() for z in self.zones],
                'closed_edges': [list(e) for e in sorted(self.closed_edges)],
                'closed_nodes': sorted(self.closed_nodes)}

    def save(self, path):
        with open(path, 'w') as f:
            yaml.safe_dump(self.to_dict(), f, allow_unicode=True, sort_keys=False)

    # ------------------------------------------------------------ geometri
    def xy(self, name):
        n = self.nodes[name]
        return n['x'], n['y']

    def distance(self, a, b):
        (xa, ya), (xb, yb) = self.xy(a), self.xy(b)
        return math.hypot(xb - xa, yb - ya)

    def path_length(self, path):
        return sum(self.distance(a, b) for a, b in zip(path, path[1:]))

    def nearest_node(self, x, y, types=None):
        """Konuma en yakın düğüm (isteğe bağlı tür filtresiyle)."""
        best, best_d = None, math.inf
        for name, n in self.nodes.items():
            if types and n['type'] not in types:
                continue
            d = math.hypot(n['x'] - x, n['y'] - y)
            if d < best_d:
                best, best_d = name, d
        return best, best_d

    def distance_to_lanes(self, x, y):
        """Noktanın şerit (lane-lane kenarları) merkez çizgilerine en kısa mesafesi."""
        best = math.inf
        for a, outs in self.adj.items():
            if self.nodes[a]['type'] != 'lane':
                continue
            for b in outs:
                if self.nodes[b]['type'] != 'lane':
                    continue
                (ax, ay), (bx, by) = self.xy(a), self.xy(b)
                dx, dy = bx - ax, by - ay
                L2 = dx * dx + dy * dy
                t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
                best = min(best, math.hypot(x - (ax + t * dx), y - (ay + t * dy)))
        return best

    def nodes_near(self, x, y, radius, types=('lane',)):
        """Konuma radius içindeki düğümler."""
        return [n for n, d in self.nodes.items()
                if d['type'] in types and math.hypot(d['x'] - x, d['y'] - y) < radius]

    # ------------------------------------------------------------ plan kuralları
    def zones_at(self, x, y, kind=None):
        return [z for z in self.zones if (kind is None or z.kind == kind) and z.contains(x, y)]

    def in_no_go(self, name):
        x, y = self.xy(name)
        return bool(self.zones_at(x, y, 'no_go'))

    def usable(self, a, b):
        """Kenar rota için kullanılabilir mi (kapalı değil, yasak alana girmiyor)?"""
        if (a, b) in self.closed_edges or a in self.closed_nodes or b in self.closed_nodes:
            return False
        return not self.in_no_go(b)

    def segment_speed(self, a, b, default=math.inf):
        """
        a -> b kenarında izin verilen en yüksek hız: kenarın kendi sınırı ve kenarın
        geçtiği hız bölgeleri/insan geçitlerinin en küçüğü.
        """
        v = self.edge_attr.get((a, b), {}).get('speed', default)
        (ax, ay), (bx, by) = self.xy(a), self.xy(b)
        n = max(2, int(self.distance(a, b) / 0.5) + 1)
        for z in self.zones:
            if z.speed is None:
                continue
            for i in range(n):
                t = i / (n - 1)
                if z.contains(ax + t * (bx - ax), ay + t * (by - ay)):
                    v = min(v, z.speed)
                    break
        return v

    def edge_cost(self, a, b):
        cost = self.distance(a, b)
        # bir istasyondan sadece hedefse geçilsin
        if self.nodes[a]['type'] in STATION_TYPES:
            cost += 5.0
        # Hız bölgesine ek maliyet koymuyorum: tek yönlü şeritlerde robotu yaya geçidinden
        # kaçmak için şerit geçişleri üzerinden dolambaca sokuyordu.
        return cost

    def shortest_path(self, start, goal, avoid=(), avoid_cost=None):
        """
        Dijkstra. Rota yoksa None. Rota start ve goal'u içerir.
        avoid: geçilmeyecek düğümler (ör. üstünde takılı robot olanlar). avoid_cost
        verilirse bu düğümler yasak değil, bu kadar pahalı sayılır.
        """
        if start == goal:
            return [start]
        avoid = set(avoid) - {start, goal}
        dist = {start: 0.0}
        prev = {}
        heap = [(0.0, start)]
        while heap:
            d, u = heapq.heappop(heap)
            if u == goal:
                break
            if d > dist.get(u, math.inf):
                continue
            for v in self.adj[u]:
                if not self.usable(u, v) and v != goal:
                    continue
                if (u, v) in self.closed_edges:
                    continue
                extra = 0.0
                if v in avoid:
                    if avoid_cost is None:
                        continue
                    extra = avoid_cost
                nd = d + self.edge_cost(u, v) + extra
                if nd < dist.get(v, math.inf):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(heap, (nd, v))
        if goal not in dist:
            return None
        path = [goal]
        while path[-1] != start:
            path.append(prev[path[-1]])
        return path[::-1]

    def junctions(self):
        """İstasyon kollarının bağlandığı şerit düğümleri (kol ağızları)."""
        out = set()
        for a, outs in self.adj.items():
            for b in outs:
                if self.nodes[a]['type'] == 'lane' and self.nodes[b]['type'] in STATION_TYPES:
                    out.add(a)
        return out

    def corridor_nodes(self):
        """Dar koridor düğümleri: türü corridor olanlar ve corridor işaretli kenarların uçları."""
        out = {n for n, d in self.nodes.items() if d['type'] == 'corridor'}
        for (a, b), attr in self.edge_attr.items():
            if attr.get('corridor'):
                out.update((a, b))
        return out

    def no_wait_nodes(self):
        """
        Üzerinde beklenmeyecek düğümler: kol ağızları, dar koridor düğümleri ve
        koridora bağlanan şerit düğümleri, insan geçidindeki düğümler. Robot bunlara
        ancak öbür taraftaki ilk bekleme yapılabilir düğüme kadar her şeyi alabiliyorsa
        giriyor; dar koridorda bu, aynı anda tek robot ve karşıdan gelenin ağızda değil
        geride beklemesi demek. Editörde "bekleme noktası" işaretli düğüm her zaman
        bekleme yapılabilir sayılıyor.
        """
        out = set(self.junctions())
        for a in self.corridor_nodes():
            out.add(a)
            out.update(self.adj[a])
            out.update(n for n, o in self.adj.items() if a in o)
        for n in self.nodes:
            x, y = self.xy(n)
            if self.zones_at(x, y, 'crossing'):
                out.add(n)          # insan geçidinin ortasında durulmaz
        return {n for n in out if not self.nodes[n].get('wait')}

    def stations(self, kind=None):
        return [n for n, d in self.nodes.items()
                if d['type'] in STATION_TYPES and (kind is None or d['type'] == kind)
                and n not in self.closed_nodes and not self.in_no_go(n)]

    def station_yaw(self, name):
        return self.nodes[name].get('yaw', float('nan'))
