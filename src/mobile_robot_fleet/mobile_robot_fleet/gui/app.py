#!/usr/bin/env python3
"""
Filo operatör arayüzü.

  ros2 run mobile_robot_fleet fleet_gui
  (fleet_sim.launch.py zaten başlatıyor)

Ortada fabrika haritası (plan + SLAM haritası + robotlar), sağda seçili robot,
altta filo tablosu, görevler, haritalama ve olay günlüğü.

Yalçın OLGAÇ
"""

import math
import os
import signal
import sys

import yaml
from ament_index_python.packages import get_package_share_directory
from PyQt5.QtCore import QEvent, QObject, Qt, QTimer
from PyQt5.QtGui import QIcon
from PyQt5.QtWidgets import (QApplication, QDockWidget, QFileDialog, QLabel, QMainWindow,
                             QScrollArea,
                             QStyle, QTabWidget, QToolBar, QVBoxLayout, QWidget)

from .map_view import MapView, OccupancyLayer
from .live_view import LiveLayer
from .plan_editor import PlanEditor, PlanLayer
from .panels import EventLog, FleetTable, KpiBar, MappingPanel, RobotPanel, TaskPanel
from .ros_bridge import RosBridge
from .theme import STATE_TEXT, STYLE, TASK_TEXT


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ManualKeys(QObject):
    """Manuel modda ok tuşları / WASD. Uygulama genelinde dinleniyor ki odak
    hangi widget'ta olursa olsun çalışsın."""

    KEYS = {Qt.Key_Up: (1, 0), Qt.Key_W: (1, 0), Qt.Key_Down: (-1, 0), Qt.Key_S: (-1, 0),
            Qt.Key_Left: (0, 1), Qt.Key_A: (0, 1), Qt.Key_Right: (0, -1), Qt.Key_D: (0, -1)}

    def __init__(self):
        super().__init__()
        self.active = False
        self.pressed = set()

    def eventFilter(self, obj, event):
        if self.active and event.type() in (QEvent.KeyPress, QEvent.KeyRelease) \
                and event.key() in self.KEYS and not event.isAutoRepeat():
            if event.type() == QEvent.KeyPress:
                self.pressed.add(event.key())
            else:
                self.pressed.discard(event.key())
            return True
        return False

    def axes(self):
        v = sum(self.KEYS[k][0] for k in self.pressed)
        w = sum(self.KEYS[k][1] for k in self.pressed)
        return max(-1, min(1, v)), max(-1, min(1, w))


class MainWindow(QMainWindow):

    def __init__(self, share):
        super().__init__()
        self.setWindowTitle('Fabrika Filo Yönetimi')
        self.resize(1680, 1000)
        cfg = os.path.join(share, 'config')
        res = os.path.join(share, 'resources')
        with open(os.path.join(cfg, 'factory_graph.yaml')) as f:
            graph = yaml.safe_load(f)
        self.graph_xy = {n: (d['x'], d['y']) for n, d in graph['nodes'].items()}
        stations = [n for n, d in graph['nodes'].items() if d['type'] not in ('lane', 'corridor')]
        task_stations = [n for n, d in graph['nodes'].items()
                         if d['type'] in ('rack', 'transfer', 'production', 'shipping', 'receiving')]

        self.ros = RosBridge()
        self.status = None
        self.selected = None
        self.following = None
        self.prev = {}                   # olay tespiti için önceki durumlar
        self.live_map = {}               # robot -> son OccupancyGrid
        self.slam_poses = {}
        self.loaded_map_file = ''

        # merkez: harita
        self.map = MapView(os.path.join(cfg, 'factory_layout.json'), res)
        self.kpis = KpiBar()
        center = QWidget()
        v = QVBoxLayout(center)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(0)
        v.addWidget(self.kpis)
        v.addWidget(self.map, 1)
        self.setCentralWidget(center)

        # sağ: robot ayrıntısı
        self.robot_panel = RobotPanel()
        self.robot_panel.set_stations(stations, [n for n in stations if n.startswith('SARJ')],
                                      [n for n in stations if n.startswith('PARK')], task_stations)
        scroll = QScrollArea()
        scroll.setWidget(self.robot_panel)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.NoFrame)
        robot_dock = self.add_dock('Robot', scroll, Qt.RightDockWidgetArea)

        # sağ, ikinci sekme: yol planı editörü
        self.editor = PlanEditor()
        self.editor.layer = PlanLayer(self.map.factory)
        self.map.set_editor(self.editor)
        plan_dock = self.add_dock('Yol planı', self.editor, Qt.RightDockWidgetArea)
        self.tabifyDockWidget(robot_dock, plan_dock)
        robot_dock.raise_()
        self.plan_version = None

        # canlı algı: lidar noktaları ve robotların gördüğü insan/engel
        self.live = LiveLayer(self.map.factory)
        self.live_timer = QTimer(self)
        self.live_timer.timeout.connect(self.update_live)
        self.live_timer.start(250)

        # alt: sekmeler
        self.fleet_table = FleetTable()
        self.tasks = TaskPanel()
        self.tasks.set_stations(task_stations)
        self.mapping = MappingPanel()
        self.log = EventLog()
        tabs = QTabWidget()
        tabs.addTab(self.fleet_table, 'Filo')
        tabs.addTab(self.tasks, 'Görevler')
        tabs.addTab(self.mapping, 'Haritalama')
        tabs.addTab(self.log, 'Olaylar')
        ops = self.add_dock('Operasyon', tabs, Qt.BottomDockWidgetArea)
        self.resizeDocks([ops], [280], Qt.Vertical)

        self.keys = ManualKeys()
        QApplication.instance().installEventFilter(self.keys)
        self.manual_robot = None
        self.manual_timer = QTimer(self)
        self.manual_timer.timeout.connect(self.send_manual)
        self.manual_timer.start(100)

        self.build_toolbar()
        self.connect_signals()
        self.statusBar().showMessage('Filo yöneticisine bağlanılıyor…')
        QTimer.singleShot(300, self.map.fit)
        self.log.add('Arayüz başlatıldı')

    def add_dock(self, title, widget, area):
        dock = QDockWidget(title)
        dock.setWidget(widget)
        dock.setFeatures(QDockWidget.DockWidgetMovable | QDockWidget.DockWidgetFloatable)
        self.addDockWidget(area, dock)
        return dock

    def build_toolbar(self):
        tb = QToolBar('Araçlar')
        tb.setMovable(False)
        self.addToolBar(tb)
        tb.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
        icon = self.style().standardIcon
        tb.addAction(icon(QStyle.SP_FileDialogNewFolder), 'Robot ekle', lambda: self.ros.add_robot())
        tb.addAction(icon(QStyle.SP_FileDialogDetailedView), 'Yeni görev', self.quick_task)
        tb.addSeparator()
        tb.addAction(icon(QStyle.SP_ArrowForward), 'Noktaya git',
                     lambda: self.robot_panel.point_btn.toggle())
        tb.addAction(icon(QStyle.SP_TitleBarMaxButton), 'Haritayı sığdır', self.map.fit)
        tb.addAction(icon(QStyle.SP_DialogCancelButton), 'Takibi bırak',
                     lambda: setattr(self, 'following', None))
        tb.addSeparator()
        self.scan_action = tb.addAction(icon(QStyle.SP_DialogApplyButton), 'Lidar: seçili robot',
                                        self.cycle_scan_mode)
        truth = tb.addAction(icon(QStyle.SP_MessageBoxInformation), 'Sim gerçeği')
        truth.setCheckable(True)
        truth.setToolTip('Simülasyonun bildiği gerçek insan/engel konumları (hata ayıklama). '
                         'Kapalıyken haritadaki insan ve engeller sadece robotların gördükleri.')
        truth.toggled.connect(lambda on: setattr(self.live, 'show_truth', on))
        raw = tb.addAction(icon(QStyle.SP_ComputerIcon), 'Ham lidar')
        raw.setCheckable(True)
        raw.setToolTip('Geçici karşılaştırma: plan, yol ağı ve algı gizlenir; sadece robotlar ve '
                       'tüm robotların işlenmemiş lidar noktaları görünür.')
        raw.toggled.connect(self.set_raw_view)
        tb.addSeparator()
        self.clock = QLabel()
        tb.addWidget(self.clock)

    def connect_signals(self):
        self.ros.status.connect(self.on_status)
        self.ros.result.connect(lambda ok, msg: (self.log.add(msg, 'ok' if ok else 'err'),
                                                 self.statusBar().showMessage(msg, 6000)))
        self.ros.live_map.connect(self.on_live_map)
        self.ros.slam_pose.connect(lambda r, m: self.slam_poses.__setitem__(r, m))
        self.map.robot_clicked.connect(self.select_robot)
        self.fleet_table.robot_selected.connect(self.select_robot)
        self.robot_panel.send.connect(self.ros.send_robot)
        self.robot_panel.remove.connect(self.ros.remove_robot)
        self.robot_panel.command.connect(self.ros.robot_command)
        self.robot_panel.follow.connect(lambda r: setattr(self, 'following', r))
        self.robot_panel.manual.connect(self.set_manual)
        self.robot_panel.pick_point.connect(self.map.set_pick_mode)
        self.map.point_clicked.connect(self.send_to_point)
        self.tasks.add.connect(self.ros.add_task)
        self.tasks.cancel.connect(self.ros.cancel_task)
        self.mapping.command.connect(self.ros.mapping)
        self.mapping.plan_opacity.connect(self.map.factory.set_plan_opacity)
        self.mapping.map_opacity.connect(self.map.occupancy.setOpacity)
        self.mapping.load_map.connect(self.choose_map)
        self.editor.apply_plan.connect(lambda text: self.ros.edit_plan('apply', text))
        self.editor.live_command.connect(self.ros.edit_plan)
        self.editor.message.connect(lambda m: self.statusBar().showMessage(m, 8000))
        self.ros.plan.connect(self.on_plan)
        self.ros.people.connect(self.live.draw_truth)

    # Veri
    def on_status(self, st):
        first = self.status is None
        self.status = st
        if first:
            self.statusBar().showMessage('Filo yöneticisine bağlandı', 4000)
        self.detect_events(st)
        if st.plan_version != self.plan_version:
            self.plan_version = st.plan_version
            self.ros.edit_plan('get')
        self.map.update_fleet(st, self.graph_xy)
        self.kpis.update_fleet(st)
        self.fleet_table.update_fleet(st)
        self.tasks.update_tasks(st.tasks)
        self.mapping.set_robots([r.name for r in st.robots])
        if self.selected:
            self.robot_panel.show_robot(next((r for r in st.robots if r.name == self.selected), None))
        if self.following:
            self.map.center_on_robot(self.following)
        if st.map_file and st.map_file != self.loaded_map_file:
            self.load_map_file(st.map_file)
        self.clock.setText(f'  sim zamanı {st.stamp.sec // 60:02d}:{st.stamp.sec % 60:02d}  ')

    def set_raw_view(self, on):
        """Ham lidar görünümü ile normal arayüz arasında geçiş."""
        self.live.raw = on
        self.map.factory.set_plan_opacity(0.0 if on else 1.0)
        self.editor.layer.hidden = on
        for item in self.editor.layer.items:
            item.setVisible(not on)
        self.map.occupancy.setVisible(not on)
        for route in self.map.routes.values():
            route.setVisible(not on)
        self.statusBar().showMessage('Ham lidar görünümü' if on else 'Normal görünüm', 4000)

    def cycle_scan_mode(self):
        modes = ['secili', 'hepsi', 'kapali']
        labels = {'secili': 'Lidar: seçili robot', 'hepsi': 'Lidar: tüm filo', 'kapali': 'Lidar: kapalı'}
        self.live.scan_mode = modes[(modes.index(self.live.scan_mode) + 1) % len(modes)]
        self.scan_action.setText(labels[self.live.scan_mode])

    def update_live(self):
        if self.status is None:
            return
        self.ros.watch_scans([r.name for r in self.status.robots])
        self.live.update(self.status, dict(self.ros.scans),
                         {k: dict(v) for k, v in self.ros.detections.items()}, self.selected)

    def on_plan(self, text):
        """Filodaki güncel plan: editör taslağı ve rota çizimi için düğüm konumları."""
        self.editor.set_server_plan(text)
        data = yaml.safe_load(text) or {}
        self.graph_xy = {n: (d['x'], d['y']) for n, d in data.get('nodes', {}).items()}

    def detect_events(self, st):
        """Durum değişikliklerinden olay günlüğü üretir."""
        for r in st.robots:
            old = self.prev.get(r.name)
            if old is None:
                self.log.add(f'{r.name} filoya katıldı', 'ok')
            elif old[0] != r.state:
                level = 'err' if r.state == 7 else 'warn' if r.state in (2, 8) else 'info'
                msg = f' ({r.message})' if r.message else ''
                self.log.add(f'{r.name}: {STATE_TEXT.get(old[0])} → {STATE_TEXT.get(r.state)}{msg}', level)
            self.prev[r.name] = (r.state,)
        for t in st.tasks:
            key = f'task:{t.id}'
            if self.prev.get(key) != t.state:
                if key in self.prev or t.state == 0:
                    level = 'ok' if t.state == 6 else 'err' if t.state in (7, 8) else 'info'
                    self.log.add(f'{t.id} {t.pickup}→{t.dropoff}: {TASK_TEXT[t.state]}'
                                 + (f' [{t.robot}]' if t.robot else ''), level)
                self.prev[key] = t.state
        for gone in [k for k in self.prev if not k.startswith('task:')
                     and k not in {r.name for r in st.robots}]:
            self.log.add(f'{gone} filodan çıktı', 'warn')
            del self.prev[gone]

    def on_live_map(self, robot, grid):
        """Haritalama sırasında canlı SLAM haritasını fabrika koordinatlarına oturt."""
        robot_state = next((r for r in (self.status.robots if self.status else []) if r.name == robot), None)
        pose = self.slam_poses.get(robot)
        if robot_state is None or pose is None:
            return
        p = pose.pose.pose
        sx, sy, syaw = p.position.x, p.position.y, yaw_of(p.orientation)
        dyaw = robot_state.yaw - syaw
        c, s = math.cos(dyaw), math.sin(dyaw)
        tx = robot_state.x - (c * sx - s * sy)
        ty = robot_state.y - (s * sx + c * sy)
        info = grid.info
        img = OccupancyLayer.grid_to_image(grid.data, info.width, info.height)
        self.map.occupancy.set_grid(img, info.resolution,
                                    (info.origin.position.x, info.origin.position.y), (tx, ty, dyaw))

    def load_map_file(self, path):
        try:
            self.map.occupancy.load_saved(path)
            self.loaded_map_file = path
            self.log.add(f'Harita yüklendi: {os.path.basename(path)}', 'ok')
        except (OSError, KeyError, ValueError) as e:
            self.log.add(f'Harita yüklenemedi: {e}', 'err')
            self.loaded_map_file = path

    def choose_map(self):
        path, _ = QFileDialog.getOpenFileName(self, 'Kayıtlı harita', os.path.expanduser(
            '~/.mobile_robot_fleet/maps'), 'Harita (*.json)')
        if path:
            self.load_map_file(path)

    # Kullanıcı
    def select_robot(self, name):
        self.selected = name
        self.map.select(name)
        if self.status:
            self.robot_panel.show_robot(next((r for r in self.status.robots if r.name == name), None))

    def send_to_point(self, x, y):
        if not self.selected:
            self.statusBar().showMessage('Önce haritada ya da tabloda bir robot seç', 5000)
            return
        self.ros.send_robot_to_point(self.selected, x, y)
        self.map.goal.show_at(x, y, f'{self.selected} hedef')
        self.robot_panel.point_btn.setChecked(False)

    def set_manual(self, robot, on):
        self.ros.set_manual(robot, on)
        self.manual_robot = robot if on else None
        self.keys.active = on
        self.keys.pressed.clear()
        if not on:
            self.ros.manual_cmd(robot, 0.0, 0.0)

    def send_manual(self):
        """10 Hz: joystick ya da klavye komutu. Robot 0.5 s komut almazsa durur."""
        if not self.manual_robot:
            return
        jv, jw = self.robot_panel.joystick.axes()
        kv, kw = self.keys.axes()
        v, w = (kv, kw) if (kv or kw) else (jv, jw)
        self.ros.manual_cmd(self.manual_robot, 0.5 * v, 0.8 * w)

    def quick_task(self):
        t = self.tasks
        self.ros.add_task(t.pickup.currentText(), t.dropoff.currentText(), t.priority.value())

    def closeEvent(self, event):
        self.ros.shutdown()
        super().closeEvent(event)


def main():
    app = QApplication([a for a in sys.argv if not a.startswith('--ros-args')] or ['fleet_gui'])
    app.setStyleSheet(STYLE)
    share = get_package_share_directory('mobile_robot_fleet')
    app.setWindowIcon(QIcon(os.path.join(share, 'resources', 'robot_top.png')))
    win = MainWindow(share)
    win.show()
    # Ctrl+C / launch kapanışı: Qt döngüsü Python sinyallerini kendiliğinden işlemiyor,
    # pencere asılı kalıyordu. Sinyalde pencereyi kapat; kısa bir zamanlayıcı da
    # Python'a sinyal kontrolü için fırsat veriyor.
    signal.signal(signal.SIGINT, lambda *_: win.close())
    signal.signal(signal.SIGTERM, lambda *_: win.close())
    tick = QTimer()
    tick.timeout.connect(lambda: None)
    tick.start(200)
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
