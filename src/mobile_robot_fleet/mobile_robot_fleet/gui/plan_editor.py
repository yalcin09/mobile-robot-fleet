"""
Yol planı katmanı ve editörü.

Katman (her zaman görünür): yol ağı (yönlü kenarlar, oklar), dar koridorlar,
kapalı yollar, bekleme noktaları, bölgeler (hız, yasak, yaya geçidi), sahadaki
işçiler ve engeller.

Editör (sağdaki "Yol planı" paneli): araç seçilince haritaya tıklama/sürükleme
planı değiştiriyor. Değişiklikler önce yerel taslakta; "Uygula" ile filo
yöneticisine gidiyor, o da etkilenen robotların rotasını yeniden hesaplıyor.
"Yolu kapat/aç" taslağı beklemiyor, anında uygulanıyor (arıza, temizlik).

Plan biçimi filo yöneticisindekiyle aynı (graph.RoadGraph.to_dict).

Yalçın OLGAÇ
"""

import copy
import math

import yaml
from PyQt5.QtCore import QPointF, Qt, pyqtSignal
from PyQt5.QtGui import QBrush, QColor, QPainterPath, QPen, QPolygonF
from PyQt5.QtWidgets import (QButtonGroup, QComboBox, QDoubleSpinBox, QFileDialog, QFormLayout,
                             QGraphicsEllipseItem, QGraphicsPathItem, QGraphicsPolygonItem,
                             QGraphicsSimpleTextItem, QGroupBox, QHBoxLayout, QLabel,
                             QPushButton, QVBoxLayout, QWidget)

S = 100.0
STATION_COLORS = {'rack': '#e67e22', 'transfer': '#9b59b6', 'charger': '#3498db',
                  'parking': '#7f8c8d', 'production': '#e74c3c', 'shipping': '#2ecc71',
                  'receiving': '#a569bd'}
ZONE_STYLE = {'speed': ('#f1c40f', 'HIZ'), 'no_go': ('#e74c3c', 'YASAK'),
              'crossing': ('#ecf0f1', 'YAYA GEÇİDİ')}
NEW_STATION_PREFIX = {'parking': 'PARK', 'charger': 'SARJ', 'transfer': 'AKTARMA'}


def sp(x, y):
    return QPointF(x * S, -y * S)


def seg_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


class Plan:
    """Yerel taslak: düğümler, kenarlar (öznitelikli), bölgeler, kapalılar; geri alma."""

    def __init__(self, data=None):
        self.undo = []
        self.load(data or {'nodes': {}, 'edges': []})

    def load(self, data):
        self.nodes = {n: dict(d) for n, d in data.get('nodes', {}).items()}
        self.edges = {}                                  # (a, b) -> öznitelikler
        for e in data.get('edges', []):
            if isinstance(e, dict):
                self.edges[(e['from'], e['to'])] = {k: e[k] for k in ('speed', 'corridor') if k in e}
            else:
                self.edges[(e[0], e[1])] = {}
        self.zones = [dict(z) for z in data.get('zones', [])]
        self.closed_edges = {tuple(e) for e in data.get('closed_edges', [])}
        self.closed_nodes = set(data.get('closed_nodes', []))

    def to_dict(self):
        edges = [{'from': a, 'to': b, **attr} if attr else [a, b] for (a, b), attr in self.edges.items()]
        return {'nodes': self.nodes, 'edges': edges, 'zones': self.zones,
                'closed_edges': [list(e) for e in sorted(self.closed_edges)],
                'closed_nodes': sorted(self.closed_nodes)}

    def to_yaml(self):
        return yaml.safe_dump(self.to_dict(), allow_unicode=True, sort_keys=False)

    def checkpoint(self):
        self.undo.append(copy.deepcopy(self.to_dict()))
        del self.undo[:-50]

    def undo_last(self):
        if self.undo:
            self.load(self.undo.pop())
            return True
        return False

    def new_name(self, prefix):
        k = 1
        while f'{prefix}{k}' in self.nodes or f'{prefix}-{k}' in self.nodes:
            k += 1
        return f'{prefix}{k}' if prefix.endswith('_') else f'{prefix}-{k}'

    def nearest_node(self, x, y, radius=0.8):
        best, bd = None, radius
        for n, d in self.nodes.items():
            dist = math.hypot(d['x'] - x, d['y'] - y)
            if dist < bd:
                best, bd = n, dist
        return best

    def nearest_edge(self, x, y, radius=0.6):
        best, bd = None, radius
        for (a, b) in self.edges:
            na, nb = self.nodes[a], self.nodes[b]
            d = seg_distance(x, y, na['x'], na['y'], nb['x'], nb['y'])
            if d < bd:
                best, bd = (a, b), d
        return best

    def zone_at(self, x, y):
        from mobile_robot_fleet.graph import point_in_polygon
        for i, z in enumerate(self.zones):
            if point_in_polygon(x, y, z['polygon']):
                return i
        return None

    def remove_node(self, n):
        self.nodes.pop(n, None)
        self.edges = {e: a for e, a in self.edges.items() if n not in e}
        self.closed_edges = {e for e in self.closed_edges if n not in e}
        self.closed_nodes.discard(n)


class PlanLayer:
    """Planı sahneye çizer; her güncellemede öğeleri yeniden kurar (plan küçük)."""

    def __init__(self, scene):
        self.scene = scene
        self.items = []
        self.people_items = []
        self.highlight = None
        self.hidden = False

    def clear(self):
        for it in self.items:
            self.scene.removeItem(it)
        self.items = []

    def add(self, item, z):
        item.setZValue(z)
        item.setVisible(not self.hidden)
        self.scene.addItem(item)
        self.items.append(item)
        return item

    def draw(self, plan, edit_mode=False, pending=None):
        self.clear()
        for z in plan.zones:
            color, label = ZONE_STYLE.get(z['type'], ('#999', z['type']))
            poly = QPolygonF([sp(x, y) for x, y in z['polygon']])
            item = QGraphicsPolygonItem(poly)
            fill = QColor(color)
            fill.setAlpha(45 if z['type'] != 'crossing' else 70)
            item.setBrush(QBrush(fill, Qt.BDiagPattern if z['type'] == 'no_go' else Qt.SolidPattern))
            item.setPen(QPen(QColor(color), 4, Qt.DashLine))
            item.setToolTip(f"{label}: {z['name']}" + (f" ({z['speed']} m/s)" if 'speed' in z else ''))
            self.add(item, 1.8)
            cx = sum(p[0] for p in z['polygon']) / len(z['polygon'])
            cy = max(p[1] for p in z['polygon'])
            text = label + (f" {z['speed']:.1f}" if z.get('type') == 'speed' and 'speed' in z else '')
            t = QGraphicsSimpleTextItem(text)
            f = t.font()
            f.setPixelSize(22)
            f.setBold(True)
            t.setFont(f)
            t.setBrush(QBrush(QColor(color)))
            r = t.boundingRect()
            t.setPos(cx * S - r.width() / 2, -cy * S - r.height() - 4)
            self.add(t, 1.9)
        # kenarlar: iki yönlü olanı bir kez, tek yönlüyü okla
        drawn = set()
        for (a, b), attr in plan.edges.items():
            if a not in plan.nodes or b not in plan.nodes or (b, a) in drawn:
                continue
            drawn.add((a, b))
            two_way = (b, a) in plan.edges
            closed = (a, b) in plan.closed_edges or (b, a) in plan.closed_edges
            corridor = attr.get('corridor') or plan.edges.get((b, a), {}).get('corridor') or \
                plan.nodes[a]['type'] == 'corridor' or plan.nodes[b]['type'] == 'corridor'
            pa = sp(plan.nodes[a]['x'], plan.nodes[a]['y'])
            pb = sp(plan.nodes[b]['x'], plan.nodes[b]['y'])
            path = QPainterPath(pa)
            path.lineTo(pb)
            if closed:
                pen = QPen(QColor('#e74c3c'), 9, Qt.DashLine, Qt.RoundCap)
            elif corridor:
                pen = QPen(QColor('#e67e22'), 9, Qt.SolidLine, Qt.RoundCap)
            else:
                c = QColor('#5dade2')
                c.setAlpha(150 if edit_mode else 70)
                pen = QPen(c, 4 if two_way else 3, Qt.SolidLine, Qt.RoundCap)
            if not two_way:
                # yön oku kenarın ortasında
                mx, my = (pa.x() + pb.x()) / 2, (pa.y() + pb.y()) / 2
                ang = math.atan2(pb.y() - pa.y(), pb.x() - pa.x())
                for s in (1, -1):
                    path.moveTo(mx, my)
                    path.lineTo(mx - 22 * math.cos(ang + s * 0.5), my - 22 * math.sin(ang + s * 0.5))
            item = QGraphicsPathItem(path)
            item.setPen(pen)
            tip = f'{a} {"↔" if two_way else "→"} {b}'
            if closed:
                tip += ' (KAPALI)'
            if 'speed' in attr:
                tip += f" {attr['speed']} m/s"
            item.setToolTip(tip)
            self.add(item, 2.6)
        # düğümler
        for n, d in plan.nodes.items():
            station = d['type'] not in ('lane', 'corridor')
            closed = n in plan.closed_nodes
            if not edit_mode and not (station or closed or d.get('wait')):
                continue
            r = 9 if not station else 13
            e = QGraphicsEllipseItem(-r, -r, 2 * r, 2 * r)
            e.setPos(sp(d['x'], d['y']))
            color = QColor('#e74c3c') if closed else QColor(STATION_COLORS.get(d['type'], '#5dade2'))
            e.setBrush(QBrush(color if (edit_mode or closed) else Qt.NoBrush))
            e.setPen(QPen(QColor('#ffffff') if d.get('wait') else color, 3))
            e.setToolTip(f"{n} ({d['type']})" + (' bekleme noktası' if d.get('wait') else '')
                         + (' KAPALI' if closed else ''))
            self.add(e, 2.8)
            if d.get('wait'):
                t = QGraphicsSimpleTextItem('B')
                t.setBrush(QBrush(QColor('#ffffff')))
                t.setPos(sp(d['x'], d['y']) + QPointF(14, -30))
                self.add(t, 2.9)
        if pending and pending in plan.nodes:
            d = plan.nodes[pending]
            e = QGraphicsEllipseItem(-24, -24, 48, 48)
            e.setPos(sp(d['x'], d['y']))
            e.setPen(QPen(QColor('#f1c40f'), 5))
            self.add(e, 3.0)

    def draw_people(self, people, obstacles):
        for it in self.people_items:
            self.scene.removeItem(it)
        self.people_items = []
        for p in people:
            e = QGraphicsEllipseItem(-28, -28, 56, 56)
            e.setPos(sp(p[0], p[1]))
            e.setBrush(QBrush(QColor('#ff7f11')))
            e.setPen(QPen(QColor('#fdfefe'), 5))
            e.setZValue(25)
            e.setToolTip('işçi')
            self.scene.addItem(e)
            self.people_items.append(e)
            h = QGraphicsEllipseItem(-12, -12, 24, 24)
            h.setPos(sp(p[0], p[1]))
            h.setBrush(QBrush(QColor('#f9e79f')))
            h.setPen(QPen(Qt.NoPen))
            h.setZValue(26)
            self.scene.addItem(h)
            self.people_items.append(h)
        for o in obstacles:
            r = QGraphicsPolygonItem(QPolygonF([sp(o[0] + dx, o[1] + dy) for dx, dy in
                                                ((-0.5, -0.6), (0.5, -0.6), (0.5, 0.6), (-0.5, 0.6))]))
            r.setBrush(QBrush(QColor('#8e5b2e')))
            r.setPen(QPen(QColor('#e74c3c'), 5))
            r.setZValue(24)
            r.setToolTip('engel (düşen palet)')
            self.scene.addItem(r)
            self.people_items.append(r)


class PlanEditor(QWidget):
    """
    Editör paneli ve harita fare olayları. Araç seçili değilken harita normal
    çalışıyor (kaydırma, robot seçme).
    """

    apply_plan = pyqtSignal(str)           # taslak YAML -> filo yöneticisi
    live_command = pyqtSignal(str, str)    # anında uygulanan komut (close_edge, ...)
    message = pyqtSignal(str)

    TOOLS = [('select', 'Taşı'), ('node', 'Düğüm ekle'), ('edge1', 'Tek yönlü yol'),
             ('edge2', 'Çift yönlü yol'), ('corridor', 'Dar koridor'), ('wait', 'Bekleme noktası'),
             ('close', 'Yolu kapat/aç'), ('zone', 'Bölge çiz'), ('station', 'İstasyon ekle'),
             ('delete', 'Sil')]

    def __init__(self):
        super().__init__()
        self.plan = Plan()
        self.server_yaml = ''
        self.tool = None
        self.pending = None          # yol çizerken ilk düğüm
        self.drag = None             # taşınan düğüm
        self.zone_start = None
        self.zone_item = None
        self.layer = None
        self.dirty = False

        v = QVBoxLayout(self)
        tools = QGroupBox('Araçlar')
        grid = QVBoxLayout(tools)
        self.group = QButtonGroup(self)
        self.group.setExclusive(False)
        row = None
        for i, (key, label) in enumerate(self.TOOLS):
            if i % 2 == 0:
                row = QHBoxLayout()
                grid.addLayout(row)
            b = QPushButton(label)
            b.setCheckable(True)
            b.setProperty('tool', key)
            self.group.addButton(b)
            row.addWidget(b)
        self.group.buttonClicked.connect(self.on_tool)
        v.addWidget(tools)

        opts = QGroupBox('Seçenekler')
        form = QFormLayout(opts)
        self.zone_type = QComboBox()
        for k, (_, label) in ZONE_STYLE.items():
            self.zone_type.addItem(label, k)
        self.speed = QDoubleSpinBox()
        self.speed.setRange(0.1, 1.5)
        self.speed.setSingleStep(0.1)
        self.speed.setValue(0.5)
        self.speed.setSuffix(' m/s')
        self.station_type = QComboBox()
        for k, label in (('parking', 'Park yeri'), ('charger', 'Şarj ünitesi'), ('transfer', 'Aktarma')):
            self.station_type.addItem(label, k)
        form.addRow('Bölge türü', self.zone_type)
        form.addRow('Hız sınırı', self.speed)
        form.addRow('İstasyon', self.station_type)
        v.addWidget(opts)

        acts = QHBoxLayout()
        for label, fn in (('Uygula', self.apply), ('Geri al', self.undo), ('Vazgeç', self.revert)):
            b = QPushButton(label)
            b.clicked.connect(fn)
            acts.addWidget(b)
        v.addLayout(acts)
        files = QHBoxLayout()
        for label, fn in (('Dosyaya kaydet', self.save_file), ('Dosyadan aç', self.open_file)):
            b = QPushButton(label)
            b.clicked.connect(fn)
            files.addWidget(b)
        v.addLayout(files)
        self.info = QLabel('Bir araç seç. Yol: iki düğüme sırayla tıkla. Bölge: sürükle.\n'
                           '"Yolu kapat/aç" anında uygulanır, diğerleri "Uygula" ile.')
        self.info.setWordWrap(True)
        self.info.setStyleSheet('color: #8fa3b8;')
        v.addWidget(self.info)
        v.addStretch(1)

    def layer_people(self, people, obstacles):
        if self.layer:
            self.layer.draw_people(people, obstacles)

    # ------------------------------------------------------------ durum
    def active(self):
        return self.tool is not None

    def set_server_plan(self, text):
        """Filo yöneticisinden gelen plan. Taslakta kaydedilmemiş değişiklik yoksa al."""
        self.server_yaml = text
        if not self.dirty:
            self.plan.load(yaml.safe_load(text) or {})
            self.plan.undo = []
            self.redraw()

    def redraw(self):
        if self.layer:
            self.layer.draw(self.plan, edit_mode=self.active(), pending=self.pending)

    def mark_dirty(self):
        self.dirty = True
        self.message.emit('taslak değişti: filoya göndermek için "Uygula"')
        self.redraw()

    def on_tool(self, button):
        key = button.property('tool')
        for b in self.group.buttons():
            if b is not button:
                b.setChecked(False)
        self.tool = key if button.isChecked() else None
        self.pending = None
        hints = {'edge1': 'başlangıç düğümüne, sonra bitiş düğümüne tıkla',
                 'edge2': 'iki düğüme sırayla tıkla', 'corridor': 'yolun üstüne tıkla (aç/kapat)',
                 'close': 'yolun üstüne tıkla: anında kapanır/açılır',
                 'zone': 'haritada dikdörtgen sürükle', 'station': 'şeridin yanına tıkla',
                 'node': 'boş yere tıkla', 'select': 'düğümü sürükle', 'delete': 'düğüm/yol/bölgeye tıkla',
                 'wait': 'düğüme tıkla (aç/kapat)'}
        self.message.emit(hints.get(self.tool, 'düzenleme kapalı'))
        self.redraw()

    # ------------------------------------------------------------ fare
    def press(self, x, y):
        p, t = self.plan, self.tool
        if t == 'select':
            self.drag = p.nearest_node(x, y)
            if self.drag:
                p.checkpoint()
        elif t == 'node':
            if p.nearest_node(x, y, 0.6) is None:
                p.checkpoint()
                p.nodes[p.new_name('L_')] = {'x': round(x, 2), 'y': round(y, 2), 'type': 'lane'}
                self.mark_dirty()
        elif t in ('edge1', 'edge2'):
            n = p.nearest_node(x, y)
            if n is None:
                return
            if self.pending is None:
                self.pending = n
                self.redraw()
            elif n != self.pending:
                p.checkpoint()
                p.edges.setdefault((self.pending, n), {})
                if t == 'edge2':
                    p.edges.setdefault((n, self.pending), {})
                self.pending = None
                self.mark_dirty()
        elif t == 'corridor':
            e = p.nearest_edge(x, y)
            if e:
                p.checkpoint()
                on = not p.edges[e].get('corridor', False)
                for k in (e, (e[1], e[0])):
                    if k in p.edges:
                        if on:
                            p.edges[k]['corridor'] = True
                        else:
                            p.edges[k].pop('corridor', None)
                self.mark_dirty()
        elif t == 'wait':
            n = p.nearest_node(x, y)
            if n:
                p.checkpoint()
                if p.nodes[n].get('wait'):
                    p.nodes[n].pop('wait')
                else:
                    p.nodes[n]['wait'] = True
                self.mark_dirty()
        elif t == 'close':
            e = p.nearest_edge(x, y)
            if e:
                closed = e in p.closed_edges or (e[1], e[0]) in p.closed_edges
                self.live_command.emit('open_edge' if closed else 'close_edge', f'{e[0]},{e[1]}')
        elif t == 'zone':
            self.zone_start = (x, y)
        elif t == 'station':
            self.add_station(x, y)
        elif t == 'delete':
            n = p.nearest_node(x, y, 0.5)
            e = None if n else p.nearest_edge(x, y)
            z = None if (n or e) else p.zone_at(x, y)
            if n or e or z is not None:
                p.checkpoint()
                if n:
                    p.remove_node(n)
                elif e:
                    p.edges.pop(e, None)
                    p.edges.pop((e[1], e[0]), None)
                else:
                    p.zones.pop(z)
                self.mark_dirty()

    def move(self, x, y, scene):
        if self.tool == 'select' and self.drag:
            self.plan.nodes[self.drag]['x'] = round(x, 2)
            self.plan.nodes[self.drag]['y'] = round(y, 2)
            self.redraw()
        elif self.tool == 'zone' and self.zone_start:
            x0, y0 = self.zone_start
            if self.zone_item is None:
                self.zone_item = QGraphicsPolygonItem()
                self.zone_item.setZValue(30)
                self.zone_item.setPen(QPen(QColor('#f1c40f'), 4, Qt.DashLine))
                scene.addItem(self.zone_item)
            self.zone_item.setPolygon(QPolygonF([sp(x0, y0), sp(x, y0), sp(x, y), sp(x0, y)]))

    def release(self, x, y, scene):
        if self.tool == 'select' and self.drag:
            self.drag = None
            self.mark_dirty()
        elif self.tool == 'zone' and self.zone_start:
            x0, y0 = self.zone_start
            self.zone_start = None
            if self.zone_item:
                scene.removeItem(self.zone_item)
                self.zone_item = None
            if abs(x - x0) < 0.5 or abs(y - y0) < 0.5:
                return
            kind = self.zone_type.currentData()
            self.plan.checkpoint()
            z = {'name': self.plan_zone_name(kind), 'type': kind,
                 'polygon': [[round(a, 2), round(b, 2)] for a, b in
                             ((x0, y0), (x, y0), (x, y), (x0, y))]}
            if kind == 'speed':
                z['speed'] = round(self.speed.value(), 2)
            self.plan.zones.append(z)
            self.mark_dirty()

    def plan_zone_name(self, kind):
        k = sum(1 for z in self.plan.zones if z['type'] == kind) + 1
        return {'speed': 'hiz_bolgesi', 'no_go': 'yasak_alan', 'crossing': 'yaya_gecidi'}[kind] + f'_{k}'

    def add_station(self, x, y):
        """
        Tıklanan yere istasyon: en yakın şerit düğümüne çift yönlü kol, yönü şeritten
        dışarı (sehpasız türler: park, şarj; aktarma sehpalı, simde sehpası ayrıca kurulmalı).
        """
        p = self.plan
        kind = self.station_type.currentData()
        lanes = [(math.hypot(d['x'] - x, d['y'] - y), n) for n, d in p.nodes.items()
                 if d['type'] == 'lane']
        if not lanes:
            return
        dist, link = min(lanes)
        if dist > 8.0:
            self.message.emit('istasyon şeride çok uzak (8 m içinde olmalı)')
            return
        lx, ly = p.nodes[link]['x'], p.nodes[link]['y']
        p.checkpoint()
        name = p.new_name(NEW_STATION_PREFIX[kind])
        p.nodes[name] = {'x': round(x, 2), 'y': round(y, 2), 'type': kind,
                         'yaw': round(math.atan2(y - ly, x - lx), 4)}
        p.edges[(link, name)] = {}
        p.edges[(name, link)] = {}
        self.message.emit(f'{name} eklendi ({link} düğümüne bağlı)')
        self.mark_dirty()

    # ------------------------------------------------------------ butonlar
    def apply(self):
        self.apply_plan.emit(self.plan.to_yaml())
        self.dirty = False

    def undo(self):
        if self.plan.undo_last():
            self.mark_dirty()

    def revert(self):
        self.dirty = False
        self.pending = None
        if self.server_yaml:
            self.set_server_plan(self.server_yaml)
        self.message.emit('taslak atıldı, filodaki plan gösteriliyor')

    def save_file(self):
        path, _ = QFileDialog.getSaveFileName(self, 'Planı kaydet', 'yol_plani.yaml', 'YAML (*.yaml)')
        if path:
            with open(path, 'w') as f:
                f.write(self.plan.to_yaml())
            self.message.emit(f'kaydedildi: {path}')

    def open_file(self):
        path, _ = QFileDialog.getOpenFileName(self, 'Plan aç', '', 'YAML (*.yaml)')
        if path:
            with open(path) as f:
                self.plan.checkpoint()
                self.plan.load(yaml.safe_load(f))
            self.mark_dirty()
