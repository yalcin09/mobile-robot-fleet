"""
Arayüz renkleri ve stil.

Robot durum renkleri sahada uzaktan bakınca ayırt edilsin diye doygun seçildi:
  duruyor gri-mavi, boş hareket yeşil, yüklü hareket turuncu, bekliyor sarı,
  yükleme/boşaltma mor, şarj mavi, haritalama camgöbeği, hata kırmızı.

Yalçın OLGAÇ
"""

from PyQt5.QtGui import QColor

STATE_IDLE, STATE_MOVING, STATE_WAITING, STATE_LOADING, STATE_UNLOADING, \
    STATE_CHARGING, STATE_MAPPING, STATE_ERROR, STATE_OFFLINE, STATE_MANUAL = range(10)

STATE_TEXT = {
    STATE_IDLE: 'Duruyor', STATE_MOVING: 'Hareket', STATE_WAITING: 'Bekliyor',
    STATE_LOADING: 'Yük alıyor', STATE_UNLOADING: 'Yük bırakıyor', STATE_CHARGING: 'Şarjda',
    STATE_MAPPING: 'Harita çıkarıyor', STATE_ERROR: 'Hata', STATE_OFFLINE: 'Çevrimdışı',
    STATE_MANUAL: 'Manuel',
}

COLORS = {
    'idle': QColor('#6f8aa6'),
    'moving_empty': QColor('#2ecc71'),
    'moving_loaded': QColor('#f39c12'),
    'waiting': QColor('#f1c40f'),
    'handling': QColor('#9b59b6'),
    'charging': QColor('#3498db'),
    'mapping': QColor('#1abc9c'),
    'error': QColor('#e74c3c'),
    'offline': QColor('#4a4f57'),
    'manual': QColor('#e84393'),
}

TASK_TEXT = ['Sırada', 'Atandı', 'Almaya gidiyor', 'Yükleniyor', 'Bırakmaya gidiyor',
             'Boşaltılıyor', 'Tamamlandı', 'Başarısız', 'İptal']
TASK_COLORS = ['#95a5a6', '#95a5a6', '#2ecc71', '#9b59b6', '#f39c12', '#9b59b6', '#3498db',
               '#e74c3c', '#7f8c8d']


def robot_color_key(state, loaded):
    """Robot durumundan ikon renk anahtarı."""
    if state == STATE_MOVING:
        return 'moving_loaded' if loaded else 'moving_empty'
    return {STATE_IDLE: 'idle', STATE_WAITING: 'waiting', STATE_LOADING: 'handling',
            STATE_UNLOADING: 'handling', STATE_CHARGING: 'charging', STATE_MAPPING: 'mapping',
            STATE_ERROR: 'error', STATE_OFFLINE: 'offline', STATE_MANUAL: 'manual'}.get(state, 'idle')


LEGEND = [('idle', 'Duruyor'), ('moving_empty', 'Boş hareket'), ('moving_loaded', 'Yüklü hareket'),
          ('waiting', 'Bekliyor'), ('handling', 'Yük al/bırak'), ('charging', 'Şarj'),
          ('mapping', 'Haritalama'), ('manual', 'Manuel'), ('error', 'Hata'),
          ('offline', 'Çevrimdışı')]

STYLE = """
QMainWindow, QWidget { background: #1e2228; color: #d8dee6; font-size: 10pt; }
QDockWidget::title { background: #262b33; padding: 6px; font-weight: bold; color: #aeb8c4; }
QGroupBox { border: 1px solid #343b45; border-radius: 6px; margin-top: 14px; padding: 8px; }
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; color: #8fa3b8; }
QPushButton { background: #2d3440; border: 1px solid #3c4552; border-radius: 5px; padding: 6px 12px; }
QPushButton:hover { background: #374050; }
QPushButton:pressed { background: #232a33; }
QPushButton#primary { background: #2563a8; border-color: #2f74c0; color: white; }
QPushButton#primary:hover { background: #2d72bf; }
QPushButton#danger { background: #7a2b2b; border-color: #943535; }
QTableWidget { background: #22272e; gridline-color: #303741; border: 1px solid #303741;
               selection-background-color: #2f4f73; }
QHeaderView::section { background: #2a3039; color: #9fb0c2; border: none; padding: 5px;
                       font-weight: bold; }
QComboBox, QSpinBox, QLineEdit { background: #262c35; border: 1px solid #3a4350; border-radius: 4px;
                                 padding: 4px; }
QTabWidget::pane { border: 1px solid #303741; }
QTabBar::tab { background: #262b33; padding: 7px 14px; border-top-left-radius: 5px;
               border-top-right-radius: 5px; margin-right: 2px; }
QTabBar::tab:selected { background: #2f3742; color: white; }
QProgressBar { border: 1px solid #3a4350; border-radius: 4px; text-align: center; background: #262c35; }
QProgressBar::chunk { background: #2ecc71; border-radius: 3px; }
QToolBar { background: #232830; border-bottom: 1px solid #303741; spacing: 6px; padding: 4px; }
QStatusBar { background: #232830; color: #9fb0c2; }
QSlider::groove:horizontal { height: 4px; background: #3a4350; border-radius: 2px; }
QSlider::handle:horizontal { background: #5d9be0; width: 14px; margin: -6px 0; border-radius: 7px; }
QLabel#kpi_value { font-size: 18pt; font-weight: bold; color: white; }
QLabel#kpi_title { color: #8fa3b8; font-size: 8.5pt; }
QFrame#kpi { background: #252b34; border: 1px solid #323a45; border-radius: 8px; }
QTextEdit { background: #1b1f24; border: 1px solid #303741; font-family: monospace; font-size: 9pt; }
"""
