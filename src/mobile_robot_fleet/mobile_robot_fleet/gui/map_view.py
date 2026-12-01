"""
Fabrika haritası görünümü.

Katmanlar (alttan üste):
  1. SLAM haritası     haritalamadan gelen doluluk ızgarası, fabrika koordinatlarına
                        hizalanmış, saydamlığı ayarlanabilir
  2. Fabrika planı     yerleşim dosyasından: duvar, kolon, raf, istasyon, palet, şerit
  3. Rotalar           her robotun kalan rotası, kendi renginde
  4. Robotlar          CAD'den render edilmiş kuşbakışı ikon, durum rengine boyanmış;
                        yüklüyse ortasında palet/koli

Koordinat: sahne birimi santimetre, y ekseni ters (ekranda kuzey yukarı).

Yalçın OLGAÇ
"""

import json
import math
import os

import numpy as np
import yaml
from PyQt5.QtCore import QLineF, QPointF, QRectF, Qt, pyqtSignal
from PyQt5.QtGui import (QBrush, QColor, QFont, QImage, QPainter, QPainterPath, QPen, QPixmap,
                         QTransform)
from PyQt5.QtWidgets import (QGraphicsEllipseItem, QGraphicsObject, QGraphicsPathItem,
                             QGraphicsPixmapItem,
                             QGraphicsRectItem, QGraphicsScene, QGraphicsSimpleTextItem,
                             QGraphicsView, QMenu)

from .theme import COLORS, robot_color_key

S = 100.0     # sahne birimi / metre


def to_scene(x, y):
    return QPointF(x * S, -y * S)


class IconFactory:
    """Robot ikonunu durum rengine boyar ve önbelleğe alır."""

    def __init__(self, resources):
        self.base = QImage(os.path.join(resources, 'robot_top.png'))
        self.load = QPixmap(os.path.join(resources, 'load_top.png'))
        meta = dict(line.split(None, 1) for line in
                    open(os.path.join(resources, 'robot_top.txt')).read().splitlines())
        self.px_per_m = float(meta['scale'])
        ox, oy = map(float, meta['origin_px'].split())
        self.origin = QPointF(ox, oy)          # base_footprint'in ikondaki yeri
        self.cache = {}

    def robot(self, key):
        """Gri tonlu gölgeli gövdeyi renkle çarpıp saydamlığı koruyarak boyar."""
        if key in self.cache:
            return self.cache[key]
        img = self.base.convertToFormat(QImage.Format_ARGB32_Premultiplied)
        tinted = QImage(img.size(), QImage.Format_ARGB32_Premultiplied)
        tinted.fill(Qt.transparent)
        p = QPainter(tinted)
        p.drawImage(0, 0, img)
        p.setCompositionMode(QPainter.CompositionMode_Multiply)
        color = QColor(COLORS[key])
        color.setAlpha(255)
        p.fillRect(tinted.rect(), color.lighter(135))
        p.setCompositionMode(QPainter.CompositionMode_DestinationIn)
        p.drawImage(0, 0, img)
        p.end()
        pix = QPixmap.fromImage(tinted)
        self.cache[key] = pix
        return pix


class RobotItem(QGraphicsObject):
    """Haritadaki bir robot: ikon, yük, isim etiketi, seçim çerçevesi, batarya çubuğu."""

    def __init__(self, name, icons, on_click):
        super().__init__()
        self.name = name
        self.icons = icons
        self.on_click = on_click
        self.state = None
        self.selected = False
        self.setZValue(30)
        self.setAcceptHoverEvents(True)
        self.setCursor(Qt.PointingHandCursor)
        scale = S / icons.px_per_m
        self.body = QGraphicsPixmapItem(self)
        self.body.setTransformationMode(Qt.SmoothTransformation)
        self.body.setScale(scale)
        self.body.setOffset(-icons.origin)
        self.cargo = QGraphicsPixmapItem(icons.load, self.body)
        self.cargo.setTransformationMode(Qt.SmoothTransformation)
        lp = icons.load
        self.cargo.setOffset(-lp.width() / 2, -lp.height() / 2)
        self.cargo.setScale(0.62)
        self.cargo.setRotation(90)
        self.cargo.setVisible(False)
        self.label = QGraphicsSimpleTextItem(name, self)
        self.label.setBrush(QBrush(QColor('white')))
        f = QFont('Sans', 22, QFont.Bold)
        self.label.setFont(f)
        self.label.setZValue(2)

    def boundingRect(self):
        return QRectF(-95, -95, 190, 190)

    def paint(self, painter, option, widget=None):
        if self.selected:
            painter.setPen(QPen(QColor('#5dade2'), 6, Qt.DashLine))
            painter.setBrush(Qt.NoBrush)
            painter.drawEllipse(QPointF(0, 0), 92, 92)

    def update_state(self, s):
        """FleetStatus'tan gelen RobotState ile görünümü güncelle."""
        self.state = s
        self.setPos(to_scene(s.x, s.y))
        self.body.setRotation(-math.degrees(s.yaw))
        key = robot_color_key(s.state, s.loaded)
        self.body.setPixmap(self.icons.robot(key))
        self.cargo.setVisible(bool(s.loaded))
        self.label.setText(f'{self.name}  %{s.battery:.0f}')
        br = self.label.boundingRect()
        self.label.setPos(-br.width() / 2, -125)
        self.setToolTip(f'{self.name}\n{s.message}' if s.message else self.name)
        self.update()

    def set_selected(self, on):
        self.selected = on
        self.update()

    def mousePressEvent(self, event):
        self.on_click(self.name)
        event.accept()


class FactoryScene(QGraphicsScene):
    """Fabrika planını yerleşim dosyasından çizer."""

    def __init__(self, layout_file):
        super().__init__()
        with open(layout_file) as f:
            self.layout = json.load(f)
        x0, y0, x1, y1 = self.layout['bounds']
        self.setSceneRect(QRectF(to_scene(x0 - 2, y1 + 2), to_scene(x1 + 2, y0 - 2)))
        self.setBackgroundBrush(QBrush(QColor('#16191d')))
        self.plan_items = []
        self.draw_plan()

    def rect_item(self, r, fill, pen=None, z=1):
        """Yerleşimdeki döndürülmüş dikdörtgeni çizer."""
        item = QGraphicsRectItem(-r['sx'] * S / 2, -r['sy'] * S / 2, r['sx'] * S, r['sy'] * S)
        item.setPos(to_scene(r['x'], r['y']))
        item.setRotation(-math.degrees(r.get('yaw', 0.0)))
        item.setBrush(QBrush(QColor(fill)))
        item.setPen(pen or QPen(Qt.NoPen))
        item.setZValue(z)
        self.addItem(item)
        self.plan_items.append(item)
        return item

    def text(self, text, x, y, size=18, color='#8fa3b8', z=5, bold=False):
        t = QGraphicsSimpleTextItem(text)
        t.setFont(QFont('Sans', size, QFont.Bold if bold else QFont.Normal))
        t.setBrush(QBrush(QColor(color)))
        br = t.boundingRect()
        t.setPos(to_scene(x, y) - QPointF(br.width() / 2, br.height() / 2))
        t.setZValue(z)
        self.addItem(t)
        self.plan_items.append(t)
        return t

    def draw_plan(self):
        L = self.layout
        x0, y0, x1, y1 = L['bounds']
        # zemin: odalar ayrı ayrı (yoksa tüm sınır)
        for room in L.get('rooms') or [{'x': (x0 + x1) / 2, 'y': (y0 + y1) / 2,
                                         'sx': x1 - x0, 'sy': y1 - y0}]:
            self.rect_item(room, '#23282f', z=0)
        for c in L.get('corridors', []):
            self.rect_item(c, '#2a2226', QPen(QColor('#e74c3c'), 5, Qt.DashLine), z=0.7)
            self.text(c['label'], c['x'], c['y'] + 1.3, 15, '#e74c3c', z=0.8, bold=True)
        # 1 m ızgara
        grid = QPen(QColor('#2a3038'), 1)
        for gx in range(int(x0), int(x1) + 1):
            ln = self.addLine(gx * S, -y0 * S, gx * S, -y1 * S, grid)
            ln.setZValue(0.5)
            self.plan_items.append(ln)
        for gy in range(int(y0), int(y1) + 1):
            ln = self.addLine(x0 * S, -gy * S, x1 * S, -gy * S, grid)
            ln.setZValue(0.5)
            self.plan_items.append(ln)
        for lane in L['lanes']:
            r = {'x': (lane['x0'] + lane['x1']) / 2, 'y': lane['y'], 'sx': lane['x1'] - lane['x0'] + 1.4,
                 'sy': 1.9}
            self.rect_item(r, '#2b3a2f', z=0.8)
            # yön okları
            for ax in np.arange(lane['x0'] + 1.5, lane['x1'], 3.0):
                self.arrow(ax, lane['y'], lane['dir'])
            self.text(f"ŞERİT {lane['name']}", lane['x0'] + 0.3, lane['y'] + 0.7, 22, '#6f9a7a', bold=True)
        for a in L.get('areas', []):
            # alan: renkli kesikli çerçeve, köşede büyük ad
            r, g, b = (float(v) for v in a['color'].split()[:3])
            col = QColor(int(r * 255), int(g * 255), int(b * 255))
            fill = QColor(col)
            fill.setAlpha(22)
            self.rect_item(a, fill, QPen(col, 8, Qt.DashLine), z=0.6)
            t = self.text(a['label'], a['x'], a['y'], 44, col.name(), z=0.65, bold=True)
            t.setOpacity(0.55)
        for d in L.get('docks', []):
            self.rect_item(d, '#3b4048', QPen(QColor('#f1c40f'), 4), z=3.1)
            self.text(d['label'], d['x'], d['y'] - 1.0, 16, '#f1c40f', z=3.2, bold=True)
        for c in L.get('conveyors', []):
            item = self.rect_item(c, '#1c1c1c', QPen(QColor('#bdc3c7'), 4), z=2)
            for k in range(int(c['sy'] / 0.6)):
                yy = c['y'] - c['sy'] / 2 + 0.3 + k * 0.6
                ln = self.addLine(QLineF(to_scene(c['x'] - 0.4, yy), to_scene(c['x'] + 0.4, yy)),
                                  QPen(QColor('#555'), 3))
                ln.setZValue(2.1)
                self.plan_items.append(ln)
            self.text(c['label'], c['x'], c['y'] + c['sy'] / 2 + 0.6, 16, '#bdc3c7', z=2.2, bold=True)
            item.setToolTip(c['label'])
        for f in L.get('fences', []):
            self.rect_item(f, QColor(241, 196, 15, 18), QPen(QColor('#f1c40f'), 3, Qt.DotLine), z=1.9)
        for arm in L.get('arms', []):
            e = QGraphicsEllipseItem(-0.35 * S, -0.35 * S, 0.7 * S, 0.7 * S)
            e.setPos(to_scene(arm['x'], arm['y']))
            e.setBrush(QBrush(QColor('#e67e22')))
            e.setPen(QPen(QColor('#111'), 3))
            e.setZValue(2.3)
            e.setToolTip('robot kol')
            self.addItem(e)
            self.plan_items.append(e)
        for st in L.get('stands', []):
            self.rect_item(st, QColor(0, 0, 0, 0), QPen(QColor('#f39c12'), 5), z=1.15)
        for z in L['zones']:
            self.rect_item(z, '#3d2f12', QPen(QColor('#f39c12'), 3, Qt.DashLine), z=1.2)
            self.text(z['label'], z['x'], z['y'], 18, '#f39c12', z=1.3, bold=True)
        for w in L['walls']:
            self.rect_item(w, '#59626e', z=3)
        for r in L['racks']:
            self.rect_item(r, '#1f4d7a', QPen(QColor('#d35400'), 4), z=2)
            self.text(r['label'], r['x'], r['y'], 26, '#cfe3f7', z=2.5, bold=True)
        for p in L['pallets']:
            self.rect_item(p, '#5d4630', QPen(QColor('#7a5c3e'), 2), z=1.5)
        for c in L['cartons']:
            self.rect_item(c, '#9c7646', QPen(QColor('#6b4f2c'), 1), z=1.6)
        for c in L['columns']:
            self.rect_item(c, '#d4a017', QPen(QColor('#111'), 2), z=2)
        for e in L['equipment']:
            fill = '#2f3d4d' if e['kind'] == 'transfer' else '#1e5631'
            self.rect_item(e, fill, QPen(QColor('#7f8c8d'), 2), z=2)
        for st in L['stations']:
            self.station(st)
        for m in L['markers']:
            dot = QGraphicsRectItem(-9, -9, 18, 18)
            dot.setPos(to_scene(m['x'], m['y']))
            dot.setBrush(QBrush(QColor('#ecf0f1')))
            dot.setPen(QPen(QColor('#111'), 2))
            dot.setZValue(4)
            dot.setToolTip(f"marker {m['id']}")
            self.addItem(dot)
            self.plan_items.append(dot)

    def arrow(self, x, y, direction):
        p = QPainterPath()
        p.moveTo(QPointF(-25 * direction, -14))
        p.lineTo(QPointF(25 * direction, 0))
        p.lineTo(QPointF(-25 * direction, 14))
        item = QGraphicsPathItem(p)
        item.setPos(to_scene(x, y))
        item.setPen(QPen(QColor('#4f6e57'), 5))
        item.setZValue(0.9)
        self.addItem(item)
        self.plan_items.append(item)

    def station(self, st):
        colors = {'rack': '#e67e22', 'transfer': '#9b59b6', 'charger': '#3498db',
                  'parking': '#7f8c8d', 'production': '#e74c3c', 'shipping': '#2ecc71',
                  'receiving': '#a569bd'}
        c = QColor(colors.get(st['type'], '#aaa'))
        r = {'x': st['x'], 'y': st['y'], 'sx': 1.1, 'sy': 1.7,
             'yaw': st['yaw'] - math.pi / 2}
        item = self.rect_item(r, QColor(c.red(), c.green(), c.blue(), 45), QPen(c, 4, Qt.DashLine),
                              z=1.1)
        item.setToolTip(f"{st['name']} ({st['type']})")
        # yazı istasyonun yol tarafında (robotun geldiği yön)
        off = -1.15 if st['y'] > 0 else 1.15
        self.text(st['name'], st['x'], st['y'] + off, 20, c.name(), z=5, bold=True)

    def set_plan_opacity(self, value):
        for it in self.plan_items:
            it.setOpacity(value)


class OccupancyLayer(QGraphicsPixmapItem):
    """SLAM doluluk ızgarasını fabrika koordinatlarında gösterir."""

    def __init__(self):
        super().__init__()
        self.setZValue(0.7)
        self.setOpacity(0.75)
        self.setTransformationMode(Qt.FastTransformation)

    @staticmethod
    def grid_to_image(data, width, height):
        """Doluluk değerlerinden (−1 bilinmiyor, 0 boş, 100 dolu) RGBA görüntü."""
        g = np.asarray(data, np.int16).reshape(height, width)
        rgba = np.zeros((height, width, 4), np.uint8)
        free = g == 0
        occ = g >= 65
        rgba[free] = (70, 90, 110, 110)
        rgba[occ] = (0, 230, 255, 255)
        rgba = np.flipud(rgba).copy()           # ızgara satırları alttan başlıyor
        img = QImage(rgba.data, width, height, 4 * width, QImage.Format_RGBA8888)
        return img.copy()

    def set_grid(self, img, resolution, origin_xy, world_from_map):
        """
        img: üst satırı haritanın en kuzeyi olan görüntü. origin: haritanın sol alt köşesi
        (map frame). world_from_map: (tx, ty, yaw).
        """
        tx, ty, yaw = world_from_map
        h = img.height()
        t = QTransform()
        # piksel -> map: x = ox + u*res, y = oy + (h - v)*res ; map -> world ; world -> sahne
        t.translate(tx * S, -ty * S)
        t.rotate(-math.degrees(yaw))
        t.translate(origin_xy[0] * S, -(origin_xy[1] + h * resolution) * S)
        t.scale(resolution * S, resolution * S)
        self.setTransform(t)
        self.setPixmap(QPixmap.fromImage(img))

    def load_saved(self, json_path):
        """Filo yöneticisinin kaydettiği haritayı (pgm + yaml + hizalama json) yükler."""
        with open(json_path) as f:
            meta = json.load(f)
        with open(meta['map_yaml']) as f:
            info = yaml.safe_load(f)
        pgm = os.path.join(os.path.dirname(meta['map_yaml']), info['image'])
        raw = QImage(pgm).convertToFormat(QImage.Format_Grayscale8)
        w, h = raw.width(), raw.height()
        ptr = raw.constBits()
        ptr.setsize(raw.bytesPerLine() * h)
        arr = np.frombuffer(ptr, np.uint8).reshape(h, raw.bytesPerLine())[:, :w]
        occ = np.where(arr < 100, 100, np.where(arr > 250, 0, -1))
        img = self.grid_to_image(np.flipud(occ).flatten(), w, h)
        wfm = meta['world_from_map']
        self.set_grid(img, info['resolution'], info['origin'][:2], (wfm['x'], wfm['y'], wfm['yaw']))


def to_world(p):
    return p.x() / S, -p.y() / S


class GoalMarker(QGraphicsPathItem):
    """Noktaya gönderilen robotun hedef işareti (artı + halka)."""

    def __init__(self):
        path = QPainterPath()
        path.addEllipse(QPointF(0, 0), 35, 35)
        path.moveTo(-55, 0)
        path.lineTo(55, 0)
        path.moveTo(0, -55)
        path.lineTo(0, 55)
        super().__init__(path)
        self.setPen(QPen(QColor('#e84393'), 6))
        self.setZValue(25)
        self.label = QGraphicsSimpleTextItem('', self)
        self.label.setFont(QFont('Sans', 16, QFont.Bold))
        self.label.setBrush(QBrush(QColor('#e84393')))
        self.label.setPos(40, -70)
        self.setVisible(False)

    def show_at(self, x, y, text):
        self.setPos(to_scene(x, y))
        self.label.setText(text)
        self.setVisible(True)


class MapView(QGraphicsView):
    """Yakınlaştırma (tekerlek), kaydırma (sürükle), robot seçimi, noktaya gönderme."""

    robot_clicked = pyqtSignal(str)
    point_clicked = pyqtSignal(float, float)       # dünya koordinatı

    def __init__(self, layout_file, resources):
        self.factory = FactoryScene(layout_file)
        super().__init__(self.factory)
        self.icons = IconFactory(resources)
        self.robots = {}
        self.routes = {}
        self.occupancy = OccupancyLayer()
        self.factory.addItem(self.occupancy)
        self.setRenderHints(QPainter.Antialiasing | QPainter.SmoothPixmapTransform)
        self.setDragMode(QGraphicsView.ScrollHandDrag)
        self.setTransformationAnchor(QGraphicsView.AnchorUnderMouse)
        self.setViewportUpdateMode(QGraphicsView.BoundingRectViewportUpdate)
        self.setStyleSheet('border: none;')
        self.selected = None
        self.pick_mode = False
        self.goal = GoalMarker()
        self.factory.addItem(self.goal)
        self.editor = None               # yol planı editörü (aktifken fare olayları ona)

    def set_pick_mode(self, on):
        """Açıkken haritaya tıklamak seçili robotu o noktaya gönderir."""
        self.pick_mode = on
        self.setDragMode(QGraphicsView.NoDrag if on else QGraphicsView.ScrollHandDrag)
        self.viewport().setCursor(Qt.CrossCursor if on else Qt.OpenHandCursor)

    def set_editor(self, editor):
        self.editor = editor

    def editing(self):
        return self.editor is not None and self.editor.active()

    def mouseMoveEvent(self, event):
        if self.editing():
            x, y = to_world(self.mapToScene(event.pos()))
            self.editor.move(x, y, self.factory)
            return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        if self.editing() and event.button() == Qt.LeftButton:
            x, y = to_world(self.mapToScene(event.pos()))
            self.editor.release(x, y, self.factory)
            return
        super().mouseReleaseEvent(event)

    def mousePressEvent(self, event):
        if self.editing() and event.button() == Qt.LeftButton:
            x, y = to_world(self.mapToScene(event.pos()))
            self.editor.press(x, y)
            return
        if self.pick_mode and event.button() == Qt.LeftButton:
            x, y = to_world(self.mapToScene(event.pos()))
            self.point_clicked.emit(x, y)
            return
        super().mousePressEvent(event)

    def contextMenuEvent(self, event):
        x, y = to_world(self.mapToScene(event.pos()))
        menu = QMenu(self)
        target = self.selected or 'robot seçilmedi'
        act = menu.addAction(f'{target} → buraya gönder  ({x:.1f}, {y:.1f})')
        act.setEnabled(self.selected is not None)
        if menu.exec_(event.globalPos()) == act:
            self.point_clicked.emit(x, y)

    def fit(self):
        self.fitInView(self.factory.sceneRect(), Qt.KeepAspectRatio)

    def wheelEvent(self, event):
        factor = 1.18 if event.angleDelta().y() > 0 else 1 / 1.18
        self.scale(factor, factor)

    def update_fleet(self, status, graph_xy):
        """Robot ikonlarını ve rotalarını FleetStatus'a göre günceller."""
        names = set()
        for s in status.robots:
            names.add(s.name)
            item = self.robots.get(s.name)
            if item is None:
                item = RobotItem(s.name, self.icons, self.robot_clicked.emit)
                self.factory.addItem(item)
                self.robots[s.name] = item
            item.update_state(s)
            item.set_selected(s.name == self.selected)
            self.draw_route(s, graph_xy)
        for gone in set(self.robots) - names:
            self.factory.removeItem(self.robots.pop(gone))
            route = self.routes.pop(gone, None)
            if route:
                self.factory.removeItem(route)

    def draw_route(self, s, graph_xy):
        item = self.routes.get(s.name)
        if item is None:
            item = QGraphicsPathItem()
            item.setZValue(20)
            self.factory.addItem(item)
            self.routes[s.name] = item
        path = QPainterPath()
        pts = [(s.x, s.y)] + [graph_xy[n] for n in s.path[1:] if n in graph_xy]
        if len(pts) >= 2:
            path.moveTo(to_scene(*pts[0]))
            for p in pts[1:]:
                path.lineTo(to_scene(*p))
        key = robot_color_key(s.state, s.loaded)
        color = QColor(COLORS[key])
        color.setAlpha(170)
        item.setPen(QPen(color, 7, Qt.DashLine, Qt.RoundCap, Qt.RoundJoin))
        item.setPath(path)

    def select(self, name):
        self.selected = name
        for n, item in self.robots.items():
            item.set_selected(n == name)

    def center_on_robot(self, name):
        if name in self.robots:
            self.centerOn(self.robots[name])
