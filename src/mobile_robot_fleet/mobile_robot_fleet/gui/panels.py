"""
Arayüz panelleri: robot ayrıntısı, filo tablosu, görevler, haritalama, olay günlüğü.

Paneller sadece görüntüler ve kullanıcı isteğini sinyal olarak dışarı verir;
ROS çağrılarını ana pencere yapıyor.

Yalçın OLGAÇ
"""

import math
import time

from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtGui import QColor, QFont
from PyQt5.QtWidgets import (QComboBox, QFormLayout, QFrame, QGridLayout, QGroupBox, QHBoxLayout,
                             QHeaderView, QLabel, QLineEdit, QProgressBar, QPushButton, QSlider,
                             QSpinBox, QTableWidget, QTableWidgetItem, QTextEdit, QVBoxLayout,
                             QWidget)

from .joystick import Joystick
from .theme import COLORS, LEGEND, STATE_TEXT, TASK_COLORS, TASK_TEXT, robot_color_key

ACTION_PARK, ACTION_CHARGE = 4, 3      # RouteCommand sabitleri


def badge(text, color):
    lbl = QLabel(text)
    lbl.setAlignment(Qt.AlignCenter)
    lbl.setStyleSheet(f'background:{color}; color:#101418; border-radius:9px; padding:3px 10px;'
                      'font-weight:bold;')
    return lbl


class Kpi(QFrame):
    """Üst şeritteki tek gösterge kutusu."""

    def __init__(self, title):
        super().__init__()
        self.setObjectName('kpi')
        lay = QVBoxLayout(self)
        lay.setContentsMargins(14, 8, 14, 8)
        self.value = QLabel('-')
        self.value.setObjectName('kpi_value')
        t = QLabel(title)
        t.setObjectName('kpi_title')
        lay.addWidget(self.value)
        lay.addWidget(t)

    def set(self, text):
        self.value.setText(text)


class KpiBar(QWidget):
    def __init__(self):
        super().__init__()
        lay = QHBoxLayout(self)
        lay.setContentsMargins(8, 6, 8, 6)
        self.kpis = {k: Kpi(t) for k, t in (
            ('robots', 'AKTİF / TOPLAM ROBOT'), ('busy', 'GÖREVDE'), ('done', 'TAMAMLANAN GÖREV'),
            ('queue', 'SIRADAKİ GÖREV'), ('rate', 'GÖREV / SAAT'), ('battery', 'ORT. BATARYA'))}
        for k in self.kpis.values():
            lay.addWidget(k)
        lay.addStretch(1)
        legend = QGridLayout()
        for i, (key, text) in enumerate(LEGEND):
            sw = QLabel()
            sw.setFixedSize(14, 14)
            sw.setStyleSheet(f'background:{COLORS[key].name()}; border-radius:3px;')
            legend.addWidget(sw, i % 3, (i // 3) * 2)
            legend.addWidget(QLabel(text), i % 3, (i // 3) * 2 + 1)
        lay.addLayout(legend)
        self.start = time.time()

    def update_fleet(self, status):
        robots = status.robots
        online = [r for r in robots if r.state != 8]
        busy = [r for r in robots if r.task_id and not r.task_id.startswith('HARITA')]
        done = [t for t in status.tasks if t.state == 6]
        queued = [t for t in status.tasks if t.state == 0]
        self.kpis['robots'].set(f'{len(online)} / {len(robots)}')
        self.kpis['busy'].set(str(len(busy)))
        self.kpis['done'].set(str(len(done)))
        self.kpis['queue'].set(str(len(queued)))
        if done:
            span = max(60.0, max(t.finished.sec for t in done) - min(t.created.sec for t in status.tasks))
            self.kpis['rate'].set(f'{len(done) * 3600.0 / span:.1f}')
        bats = [r.battery for r in online]
        self.kpis['battery'].set(f'%{sum(bats) / len(bats):.0f}' if bats else '-')


class RobotPanel(QGroupBox):
    """Seçili robotun ayrıntıları ve komutları."""

    send = pyqtSignal(str, str, int)        # robot, düğüm, eylem
    remove = pyqtSignal(str)
    follow = pyqtSignal(str)
    manual = pyqtSignal(str, bool)          # robot, manuel aç/kapat
    pick_point = pyqtSignal(bool)           # haritada noktaya gönderme modu
    command = pyqtSignal(str, str, str)     # robot, komut, veri (duraklat, iptal, yük al ...)

    def __init__(self):
        super().__init__('Seçili robot')
        self.robot = None
        lay = QVBoxLayout(self)
        head = QHBoxLayout()
        self.name = QLabel('—')
        self.name.setFont(QFont('Sans', 16, QFont.Bold))
        self.state = badge('—', '#4a4f57')
        head.addWidget(self.name)
        head.addStretch(1)
        head.addWidget(self.state)
        lay.addLayout(head)
        self.battery = QProgressBar()
        self.battery.setFormat('Batarya %p%')
        lay.addWidget(self.battery)
        form = QFormLayout()
        self.fields = {}
        for key, title in (('pose', 'Konum (x, y, θ)'), ('speed', 'Hız'), ('load', 'Yük'),
                           ('task', 'Görev'), ('route', 'Rota'), ('loc', 'Lokalizasyon'),
                           ('sensors', 'Sensör sağlığı'), ('msg', 'Durum mesajı')):
            lbl = QLabel('—')
            lbl.setWordWrap(True)
            lbl.setTextInteractionFlags(Qt.TextSelectableByMouse)
            form.addRow(f'<span style="color:#8fa3b8">{title}</span>', lbl)
            self.fields[key] = lbl
        lay.addLayout(form)
        nav = QGroupBox('Gönder')
        nl = QGridLayout(nav)
        self.dest = QComboBox()
        go = QPushButton('İstasyona git')
        go.setObjectName('primary')
        go.clicked.connect(lambda: self.robot and self.send.emit(self.robot, self.dest.currentText(), ACTION_PARK))
        nl.addWidget(self.dest, 0, 0)
        nl.addWidget(go, 0, 1)
        self.point_btn = QPushButton('Haritada noktaya git…')
        self.point_btn.setCheckable(True)
        self.point_btn.toggled.connect(self.pick_point.emit)
        nl.addWidget(self.point_btn, 1, 0, 1, 2)
        hint = QLabel('Haritaya tıkla ya da sağ tık → "buraya gönder"')
        hint.setStyleSheet('color:#8fa3b8; font-size:8.5pt;')
        nl.addWidget(hint, 2, 0, 1, 2)
        lay.addWidget(nav)

        job = QGroupBox('Görev')
        jl = QGridLayout(job)
        for col, (text, cmd) in enumerate((('Duraklat', 'pause'), ('Devam et', 'resume'),
                                           ('Görevi iptal et', 'cancel'))):
            b = QPushButton(text)
            if cmd == 'cancel':
                b.setObjectName('danger')
            b.clicked.connect(lambda _, c=cmd: self.robot and self.command.emit(self.robot, c, ''))
            jl.addWidget(b, 0, col)
        self.load_station = QComboBox()
        jl.addWidget(self.load_station, 1, 0)
        for col, (text, cmd) in enumerate((('Yük al', 'pick'), ('Yük bırak', 'drop')), start=1):
            b = QPushButton(text)
            b.clicked.connect(lambda _, c=cmd: self.robot and self.command.emit(
                self.robot, c, self.load_station.currentText()))
            jl.addWidget(b, 1, col)
        self.task_from, self.task_to = QComboBox(), QComboBox()
        jl.addWidget(self.task_from, 2, 0)
        jl.addWidget(self.task_to, 2, 1)
        give = QPushButton('Bu robota ver')
        give.setObjectName('primary')
        give.clicked.connect(lambda: self.robot and self.command.emit(
            self.robot, 'assign', f'{self.task_from.currentText()},{self.task_to.currentText()}'))
        jl.addWidget(give, 2, 2)
        tip = QLabel('Yük al / bırak: seçili sehpaya gidip tepsiyle alır ya da bırakır. '
                     'Görev ver: soldan al, ortadakine bırak.')
        tip.setWordWrap(True)
        tip.setStyleSheet('color:#8fa3b8; font-size:8.5pt;')
        jl.addWidget(tip, 3, 0, 1, 3)
        lay.addWidget(job)

        man = QGroupBox('Manuel kontrol')
        ml = QVBoxLayout(man)
        self.manual_btn = QPushButton('Manuel kontrolü al')
        self.manual_btn.setCheckable(True)
        self.manual_btn.toggled.connect(self.on_manual_toggled)
        ml.addWidget(self.manual_btn)
        jrow = QHBoxLayout()
        jrow.addStretch(1)
        self.joystick = Joystick()
        jrow.addWidget(self.joystick)
        jrow.addStretch(1)
        ml.addLayout(jrow)
        keys = QLabel('Klavye: ↑ ↓ ← →  ya da  W A S D  ·  bırakınca durur, emniyet alanı açık')
        keys.setWordWrap(True)
        keys.setStyleSheet('color:#8fa3b8; font-size:8.5pt;')
        ml.addWidget(keys)
        lay.addWidget(man)
        row = QHBoxLayout()
        for text, slot in (('Takip et', lambda: self.robot and self.follow.emit(self.robot)),
                           ('Şarja gönder', self.to_charger), ('Parka gönder', self.to_park)):
            b = QPushButton(text)
            b.clicked.connect(slot)
            row.addWidget(b)
        lay.addLayout(row)
        rm = QPushButton('Robotu filodan çıkar')
        rm.setObjectName('danger')
        rm.clicked.connect(lambda: self.robot and self.remove.emit(self.robot))
        lay.addWidget(rm)
        lay.addStretch(1)
        self.chargers, self.parks = [], []

    def on_manual_toggled(self, on):
        if self.robot is None:
            self.manual_btn.setChecked(False)
            return
        self.manual_btn.setText('Manuel kontrolü bırak' if on else 'Manuel kontrolü al')
        self.joystick.setEnabled(on)
        self.manual.emit(self.robot, on)

    def set_stations(self, all_nodes, chargers, parks, stands=()):
        self.dest.clear()
        self.dest.addItems(all_nodes)
        self.chargers, self.parks = chargers, parks
        for combo in (self.load_station, self.task_from, self.task_to):
            combo.clear()
            combo.addItems(list(stands))
        if len(stands) > 1:
            self.task_to.setCurrentIndex(1)

    def to_charger(self):
        # hangi şarj istasyonu: yönetici boşta ve en yakın olanı seçiyor
        if self.robot:
            self.send.emit(self.robot, '*charger', ACTION_CHARGE)

    def to_park(self):
        if self.robot:
            self.send.emit(self.robot, '*parking', ACTION_PARK)

    def show_robot(self, s):
        if s is None:
            self.robot = None
            self.name.setText('—')
            return
        if self.robot != s.name and self.manual_btn.isChecked():
            self.manual_btn.setChecked(False)      # başka robota geçince manueli bırak
        self.robot = s.name
        self.name.setText(s.name)
        key = robot_color_key(s.state, s.loaded)
        text = STATE_TEXT.get(s.state, '?')
        if s.state == 1:
            text += ' (yüklü)' if s.loaded else ' (boş)'
        self.state.setText(text)
        self.state.setStyleSheet(self.state.styleSheet().split('background')[0]
                                 + f'background:{COLORS[key].name()}; color:#101418; border-radius:9px;'
                                   'padding:3px 10px; font-weight:bold;')
        self.battery.setValue(int(s.battery))
        chunk = '#2ecc71' if s.battery > 50 else '#f1c40f' if s.battery > 25 else '#e74c3c'
        self.battery.setStyleSheet(f'QProgressBar::chunk {{ background: {chunk}; }}')
        f = self.fields
        f['pose'].setText(f'{s.x:.2f} m, {s.y:.2f} m, {math.degrees(s.yaw):.0f}°')
        f['speed'].setText(f'{s.linear_speed:.2f} m/s, {math.degrees(s.angular_speed):.0f}°/s')
        f['load'].setText(f'Var ({s.load_id})' if s.loaded else 'Yok')
        f['task'].setText(s.task_id or '—')
        f['route'].setText(' → '.join(s.path[:6]) + (' …' if len(s.path) > 6 else '') if s.path else '—')
        ok = s.position_std < 0.3
        f['loc'].setText(f'<span style="color:{"#2ecc71" if ok else "#f39c12"}">σ = {s.position_std * 100:.0f} cm</span>'
                         f'  ·  görünen marker: {s.markers_visible}')
        sens = ['tekerlek kayması!' if s.wheel_slip else 'tekerlek OK']
        if s.vio_status:
            sens.append(f'VIO: {s.vio_status}')
        f['sensors'].setText(' · '.join(sens))
        f['msg'].setText(s.message or '—')


class FleetTable(QTableWidget):
    """Tüm robotlar tek tabloda; satıra tıklayınca robot seçilir."""

    robot_selected = pyqtSignal(str)
    COLS = ['Robot', 'Durum', 'Yük', 'Batarya', 'Görev', 'Konum']

    def __init__(self):
        super().__init__(0, len(self.COLS))
        self.setHorizontalHeaderLabels(self.COLS)
        self.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.verticalHeader().setVisible(False)
        self.setEditTriggers(QTableWidget.NoEditTriggers)
        self.setSelectionBehavior(QTableWidget.SelectRows)
        self.cellClicked.connect(lambda r, c: self.robot_selected.emit(self.item(r, 0).text()))

    def update_fleet(self, status):
        self.setRowCount(len(status.robots))
        for i, s in enumerate(status.robots):
            key = robot_color_key(s.state, s.loaded)
            vals = [s.name, STATE_TEXT.get(s.state, '?'), 'Var' if s.loaded else '—',
                    f'%{s.battery:.0f}', s.task_id or '—', f'{s.current_node}']
            for j, v in enumerate(vals):
                it = QTableWidgetItem(v)
                if j == 1:
                    it.setForeground(COLORS[key])
                self.setItem(i, j, it)


class TaskPanel(QWidget):
    """Yeni görev formu ve görev listesi."""

    add = pyqtSignal(str, str, int)
    cancel = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        lay = QVBoxLayout(self)
        box = QGroupBox('Yeni taşıma görevi')
        form = QGridLayout(box)
        self.pickup = QComboBox()
        self.dropoff = QComboBox()
        self.priority = QSpinBox()
        self.priority.setRange(0, 10)
        form.addWidget(QLabel('Alma'), 0, 0)
        form.addWidget(self.pickup, 0, 1)
        form.addWidget(QLabel('Bırakma'), 1, 0)
        form.addWidget(self.dropoff, 1, 1)
        form.addWidget(QLabel('Öncelik'), 2, 0)
        form.addWidget(self.priority, 2, 1)
        btn = QPushButton('Görevi sıraya ekle')
        btn.setObjectName('primary')
        btn.clicked.connect(lambda: self.add.emit(self.pickup.currentText(),
                                                  self.dropoff.currentText(), self.priority.value()))
        form.addWidget(btn, 3, 0, 1, 2)
        lay.addWidget(box)
        self.table = QTableWidget(0, 6)
        self.table.setHorizontalHeaderLabels(['Görev', 'Alma', 'Bırakma', 'Durum', 'Robot', 'Süre'])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.setSelectionBehavior(QTableWidget.SelectRows)
        lay.addWidget(self.table, 1)
        cancel = QPushButton('Seçili görevi iptal et')
        cancel.clicked.connect(self.cancel_selected)
        lay.addWidget(cancel)

    def set_stations(self, stations):
        self.pickup.clear()
        self.dropoff.clear()
        self.pickup.addItems(stations)
        self.dropoff.addItems(stations)
        if len(stations) > 3:
            self.dropoff.setCurrentIndex(3)

    def cancel_selected(self):
        row = self.table.currentRow()
        if row >= 0:
            self.cancel.emit(self.table.item(row, 0).text())

    def update_tasks(self, tasks):
        now = time.time()
        self.table.setRowCount(len(tasks))
        for i, t in enumerate(tasks):
            end = t.finished.sec if t.finished.sec else now
            dur = f'{end - t.started.sec:.0f} s' if t.started.sec else '—'
            vals = [t.id, t.pickup, t.dropoff, TASK_TEXT[t.state], t.robot or '—', dur]
            for j, v in enumerate(vals):
                it = QTableWidgetItem(v)
                if j == 3:
                    it.setForeground(QColor(TASK_COLORS[t.state]))
                self.table.setItem(i, j, it)


class MappingPanel(QWidget):
    """Haritalama: robot seç, turu başlat, kaydet; harita katmanlarının görünürlüğü."""

    command = pyqtSignal(str, str, str)       # komut, robot, harita adı
    plan_opacity = pyqtSignal(float)
    map_opacity = pyqtSignal(float)
    load_map = pyqtSignal()

    def __init__(self):
        super().__init__()
        lay = QVBoxLayout(self)
        box = QGroupBox('Harita çıkarma')
        g = QGridLayout(box)
        self.robot = QComboBox()
        self.name = QLineEdit('fabrika')
        g.addWidget(QLabel('Robot'), 0, 0)
        g.addWidget(self.robot, 0, 1)
        g.addWidget(QLabel('Harita adı'), 1, 0)
        g.addWidget(self.name, 1, 1)
        start = QPushButton('Haritalama turunu başlat')
        start.setObjectName('primary')
        save = QPushButton('Haritayı kaydet')
        stop = QPushButton('Durdur')
        start.clicked.connect(lambda: self.command.emit('start', self.robot.currentText(), ''))
        save.clicked.connect(lambda: self.command.emit('save', self.robot.currentText(), self.name.text()))
        stop.clicked.connect(lambda: self.command.emit('stop', self.robot.currentText(), ''))
        g.addWidget(start, 2, 0, 1, 2)
        g.addWidget(save, 3, 0)
        g.addWidget(stop, 3, 1)
        info = QLabel('Robot tüm istasyon kollarını gezer. SLAM haritası fabrika planının '
                      'üzerine fabrika koordinatlarında oturtulur.')
        info.setWordWrap(True)
        info.setStyleSheet('color:#8fa3b8;')
        g.addWidget(info, 4, 0, 1, 2)
        lay.addWidget(box)
        box = QGroupBox('Katmanlar')
        g = QGridLayout(box)
        for row, (text, sig, val) in enumerate((('Fabrika planı', self.plan_opacity, 100),
                                                ('SLAM haritası', self.map_opacity, 75))):
            s = QSlider(Qt.Horizontal)
            s.setRange(0, 100)
            s.setValue(val)
            s.valueChanged.connect(lambda v, sig=sig: sig.emit(v / 100.0))
            g.addWidget(QLabel(text), row, 0)
            g.addWidget(s, row, 1)
        load = QPushButton('Kayıtlı haritayı yükle')
        load.clicked.connect(self.load_map.emit)
        g.addWidget(load, 2, 0, 1, 2)
        lay.addWidget(box)
        lay.addStretch(1)

    def set_robots(self, names):
        cur = self.robot.currentText()
        if [self.robot.itemText(i) for i in range(self.robot.count())] != names:
            self.robot.clear()
            self.robot.addItems(names)
            if cur in names:
                self.robot.setCurrentText(cur)


class EventLog(QTextEdit):
    """Zaman damgalı olay günlüğü."""

    COLORS = {'ok': '#2ecc71', 'warn': '#f1c40f', 'err': '#e74c3c', 'info': '#9fb0c2'}

    def __init__(self):
        super().__init__()
        self.setReadOnly(True)

    def add(self, text, level='info'):
        stamp = time.strftime('%H:%M:%S')
        self.append(f'<span style="color:#5f6b78">{stamp}</span> '
                    f'<span style="color:{self.COLORS[level]}">{text}</span>')
