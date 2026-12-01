"""
Sanal joystick: dairesel ped, merkezden sürükleme miktarı hız komutu.
Yukarı ileri, sağa saat yönünde dönüş. Bırakınca merkeze döner (robot durur).

Yalçın OLGAÇ
"""

import math

from PyQt5.QtCore import QPointF, Qt, pyqtSignal
from PyQt5.QtGui import QBrush, QColor, QPainter, QPen, QRadialGradient
from PyQt5.QtWidgets import QWidget


class Joystick(QWidget):
    moved = pyqtSignal(float, float)         # ileri (-1..1), dönüş (-1..1, sola +)

    def __init__(self, size=170):
        super().__init__()
        self.setFixedSize(size, size)
        self.knob = QPointF(0, 0)
        self.dragging = False
        self.setEnabled(False)

    def radius(self):
        return self.width() / 2 - 14

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        c = QPointF(self.width() / 2, self.height() / 2)
        r = self.radius()
        on = self.isEnabled()
        grad = QRadialGradient(c, r + 10)
        grad.setColorAt(0, QColor('#2f3742' if on else '#252a31'))
        grad.setColorAt(1, QColor('#1d2127'))
        p.setBrush(QBrush(grad))
        p.setPen(QPen(QColor('#e84393' if on else '#3a4350'), 3))
        p.drawEllipse(c, r + 8, r + 8)
        p.setPen(QPen(QColor('#3a4350'), 1, Qt.DashLine))
        p.drawLine(QPointF(c.x() - r, c.y()), QPointF(c.x() + r, c.y()))
        p.drawLine(QPointF(c.x(), c.y() - r), QPointF(c.x(), c.y() + r))
        p.setPen(QPen(QColor('#8fa3b8')))
        for text, dx, dy in (('İLERİ', 0, -r + 12), ('GERİ', 0, r - 4)):
            p.drawText(QPointF(c.x() + dx - 16, c.y() + dy), text)
        k = c + self.knob
        p.setBrush(QBrush(QColor('#e84393' if on else '#4a4f57')))
        p.setPen(QPen(QColor('#ffffff' if on else '#5f6b78'), 2))
        p.drawEllipse(k, 22, 22)

    def update_knob(self, pos):
        c = QPointF(self.width() / 2, self.height() / 2)
        d = pos - c
        r = self.radius()
        mag = math.hypot(d.x(), d.y())
        if mag > r:
            d = d * (r / mag)
        self.knob = d
        self.moved.emit(-d.y() / r, -d.x() / r)
        self.update()

    def mousePressEvent(self, e):
        self.dragging = True
        self.update_knob(e.pos())

    def mouseMoveEvent(self, e):
        if self.dragging:
            self.update_knob(e.pos())

    def mouseReleaseEvent(self, e):
        self.dragging = False
        self.knob = QPointF(0, 0)
        self.moved.emit(0.0, 0.0)
        self.update()

    def axes(self):
        r = self.radius()
        return -self.knob.y() / r, -self.knob.x() / r
