"""Shared visual language for the operator console."""
from PyQt5.QtCore import QSize, Qt
from PyQt5.QtGui import QColor, QFont, QFontDatabase, QIcon, QPainter, QPalette, QPen, QPixmap
from PyQt5.QtWidgets import QFrame, QLabel, QVBoxLayout


STYLE = """
QWidget { color: #e4edf6; font-size: 14px; }
QWidget#console { background: #0e151f; }
QFrame[surface="panel"], QWidget[surface="panel"] {
    background: #192431; border: 1px solid #2b3c4f; border-radius: 9px;
}
QFrame#topBar { background: #131e2a; border: 1px solid #2b3c4f; border-radius: 9px; }
QLabel[role="brand"] { color: #f1f7fc; font-size: 19px; font-weight: 700; }
QLabel[role="page-title"] { color: #f1f7fc; font-size: 24px; font-weight: 700; }
QLabel#title { color: #f1f7fc; font-size: 24px; font-weight: 700; }
QLabel#subtitle { color: #a2b5c9; font-size: 12px; }
QLabel#count { color: #9cdbe1; font-size: 20px; font-weight: 700; }
QLabel[role="panel-title"] { color: #e9f2fa; font-size: 15px; font-weight: 700; }
QLabel[role="muted"], QLabel[role="hint"] { color: #a2b5c9; font-size: 12px; }
QLabel[role="readout"] { color: #9cdbe1; }
QLabel[role="alert"] {
    background: #3b2627; color: #ffd2be; border: 1px solid #714747;
    padding: 7px 12px; border-radius: 7px;
}
QLabel[role="device"] {
    background: #243346; color: #c3d0df; border: 1px solid #384d63;
    padding: 5px 9px; border-radius: 6px; font-size: 12px; font-weight: 600;
}
QLabel[role="device"][tone="ready"] { background: #193b36; border-color: #2d675c; color: #a1ead5; }
QLabel[role="device"][tone="waiting"] { background: #463823; border-color: #775735; color: #ffdb9c; }
QLabel[role="device"][tone="fault"] { background: #4a2b2c; border-color: #845256; color: #ffd0c7; }
QListWidget#pageList {
    background: #131e2a; border: 1px solid #2b3c4f; border-radius: 9px;
    padding: 8px; outline: 0; color: #bed0e1;
}
QListWidget#pageList::item {
    min-height: 39px; padding: 0 10px; margin: 2px; border: 1px solid transparent;
    border-radius: 6px;
}
QListWidget#pageList::item:hover { background: #233447; color: #fff; }
QListWidget#pageList::item:selected {
    background: #244552; color: #e5faff; border-color: #3a6774; border-left: 3px solid #68d9d2;
}
QPushButton {
    background: #253548; color: #e5eff9; border: 1px solid #3a5168;
    border-radius: 6px; padding: 7px 12px; font-weight: 600;
}
QPushButton:hover { background: #30465d; border-color: #62819f; }
QPushButton:pressed, QPushButton:checked { background: #1a3946; border-color: #64c6c7; }
QPushButton:focus { border-color: #9cdadd; }
QPushButton[primary="true"] { background: #79d9d1; color: #102630; border-color: #8ce6de; }
QPushButton[primary="true"]:hover { background: #9dece5; }
QPushButton[primary="true"]:pressed { background: #5fc4bf; }
QPushButton[primary="true"]:checked { background: #305d69; color: #e5faff; border-color: #74ccc9; }
QPushButton[danger="true"] { background: #5c3036; color: #ffdfdb; border-color: #a6636a; }
QPushButton[danger="true"]:hover { background: #774147; border-color: #e49395; }
QPushButton:disabled, QPushButton[primary="true"]:disabled, QPushButton[danger="true"]:disabled {
    background: #202c39; color: #8d9daf; border-color: #334456;
}
QPushButton[compact="true"] { padding: 4px 10px; font-size: 12px; }
QComboBox, QAbstractSpinBox, QLineEdit, QPlainTextEdit, QTableWidget {
    background: #111b26; color: #e4edf6; border: 1px solid #3b4e63; border-radius: 6px;
    selection-background-color: #3a6c78; selection-color: #fff;
}
QComboBox, QAbstractSpinBox, QLineEdit { padding: 5px 8px; min-height: 22px; }
QLineEdit:focus, QComboBox:focus, QAbstractSpinBox:focus { border-color: #72c8c9; }
QComboBox QAbstractItemView { background: #1b2938; color: #e4edf6; }
QPushButton:disabled, QComboBox:disabled, QAbstractSpinBox:disabled, QLineEdit:disabled { color: #879aac; }
QPlainTextEdit { padding: 6px; }
QPlainTextEdit#operatorLog { background: #101923; border-color: #293d51; font-size: 12px; }
QGroupBox {
    background: #192431; border: 1px solid #2b3c4f; border-radius: 8px; margin-top: 11px;
    padding: 10px 10px 8px; font-weight: 600;
}
QGroupBox::title { subcontrol-origin: margin; left: 9px; padding: 0 6px; color: #cfdeed; }
QTabWidget::pane { background: #192431; border: 1px solid #344b61; border-radius: 7px; }
QTabBar::tab {
    background: #192635; color: #b4c5d8; border: 1px solid #2e4358;
    padding: 7px 14px; margin-right: 4px; border-top-left-radius: 6px; border-top-right-radius: 6px;
}
QTabBar::tab:selected { background: #254651; color: #d7f7f6; border-bottom: 2px solid #68d9d2; }
QCheckBox { spacing: 8px; }
QCheckBox::indicator {
    width: 15px; height: 15px; background: #142130; border: 1px solid #718aa2; border-radius: 3px;
}
QCheckBox::indicator:checked { background: #79d9d1; border: 3px solid #315d68; }
QLabel#imageViewport, QLabel#preview { background: #101923; color: #a5b8cb; border: 1px solid #2c4055; }
QSplitter::handle { background: #2c3e52; }
QSplitter::handle:hover { background: #61b4b7; }
QScrollArea { background: #131e2a; border: 0; }
QScrollArea > QWidget > QWidget { background: #131e2a; }
QScrollBar:vertical { background: #111b26; width: 10px; }
QScrollBar::handle:vertical { background: #405770; min-height: 24px; border-radius: 4px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical { background: none; }
QScrollBar:horizontal { background: #111b26; height: 10px; }
QScrollBar::handle:horizontal { background: #405770; min-width: 24px; border-radius: 4px; }
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal { width: 0; }
QScrollBar::add-page:horizontal, QScrollBar::sub-page:horizontal { background: none; }
QHeaderView::section { background: #25394c; color: #d6e6f4; padding: 6px; border: 0; }
QMessageBox { background: #192431; }
QToolTip { background: #243446; color: #f2f6fa; border: 1px solid #577894; padding: 4px; }
"""


def apply_theme(window):
    fonts = QFontDatabase().families()
    if 'Noto Sans CJK SC' in fonts:
        window.setFont(QFont('Noto Sans CJK SC', 10))
    palette = QPalette(window.palette())
    for role, color in ((QPalette.Window, '#0e151f'), (QPalette.Base, '#111b26'),
                        (QPalette.AlternateBase, '#1b2b3b'), (QPalette.Button, '#253548'),
                        (QPalette.WindowText, '#e4edf6'), (QPalette.Text, '#e4edf6'),
                        (QPalette.ButtonText, '#e4edf6'), (QPalette.Highlight, '#376675'),
                        (QPalette.HighlightedText, '#ffffff')):
        palette.setColor(role, QColor(color))
    window.setPalette(palette)
    window.setStyleSheet(STYLE)


def label(text='', role=None):
    widget = QLabel(text)
    if role:
        widget.setProperty('role', role)
    return widget


def panel(title=None):
    widget = QFrame()
    widget.setProperty('surface', 'panel')
    layout = QVBoxLayout(widget)
    layout.setContentsMargins(13, 11, 13, 11)
    layout.setSpacing(8)
    if title:
        layout.addWidget(label(title, 'panel-title'))
    return widget, layout


def tone(widget, value):
    if widget.property('tone') != value:
        widget.setProperty('tone', value)
        widget.style().unpolish(widget)
        widget.style().polish(widget)
        widget.update()


# Each line icon denotes a destination in the operator console.
OUTLINES = {
    '总览': (((3, 9), (11, 3), (19, 9), (19, 19), (3, 19), (3, 9)), ((9, 19), (9, 12), (13, 12), (13, 19))),
    '导航': (((3, 5), (8, 3), (14, 5), (19, 3), (19, 17), (14, 19), (8, 17), (3, 19), (3, 5)),
           ((8, 3), (8, 17)), ((14, 5), (14, 19))),
    '路径规划': (((3, 17), (8, 17), (8, 11), (14, 11), (14, 5), (19, 5)),
             ((16, 2), (19, 5), (16, 8)), ((3, 14), (3, 20))),
    '到站扫描': (((3, 5), (19, 5), (19, 18), (3, 18), (3, 5)),
             ((6, 14), (10, 10), (13, 13), (17, 8)), ((14, 8), (17, 8), (17, 11))),
    '机械臂': (((4, 19), (16, 19)), ((7, 19), (7, 14), (11, 10), (7, 5), (10, 3), (16, 9)),
             ((15, 7), (18, 8), (19, 11)), ((16, 10), (15, 13))),
    'AGV': (((3, 7), (15, 7), (19, 11), (19, 16), (3, 16), (3, 7)),
            ((6, 16), (6, 19)), ((16, 16), (16, 19)), ((13, 7), (13, 12), (19, 12))),
    '相机': (((3, 7), (7, 7), (9, 4), (13, 4), (15, 7), (19, 7), (19, 18), (3, 18), (3, 7)),
           ((11, 9), (14, 12), (11, 15), (8, 12), (11, 9))),
    '手眼标定': (((8, 3), (3, 3), (3, 8)), ((14, 3), (19, 3), (19, 8)),
             ((3, 14), (3, 19), (8, 19)), ((19, 14), (19, 19), (14, 19)),
             ((11, 7), (11, 15)), ((7, 11), (15, 11))),
    '连接与日志': (((7, 4), (7, 8)), ((15, 4), (15, 8)),
               ((5, 8), (17, 8), (17, 12), (13, 16), (9, 16), (5, 12), (5, 8)), ((11, 16), (11, 20))),
}


def navigation_icon(name):
    pixmap = QPixmap(QSize(44, 44))
    pixmap.setDevicePixelRatio(2)
    pixmap.fill(Qt.transparent)
    painter = QPainter(pixmap)
    painter.setRenderHint(QPainter.Antialiasing)
    painter.setPen(QPen(QColor('#a9c5dc'), 1.5, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
    for outline in OUTLINES[name]:
        for start, end in zip(outline, outline[1:]):
            painter.drawLine(*start, *end)
    painter.end()
    return QIcon(pixmap)
