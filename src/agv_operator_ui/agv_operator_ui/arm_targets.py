"""Absolute positions and named presets for the arm operator."""
import math

from PyQt5.QtCore import QLocale, QSettings
from PyQt5.QtGui import QDoubleValidator
from PyQt5.QtWidgets import (
    QComboBox, QDoubleSpinBox, QGridLayout, QHBoxLayout, QInputDialog, QLabel,
    QLineEdit, QPushButton, QVBoxLayout, QWidget,
)

from .theme import label


class ArmTargets(QWidget):
    def __init__(self, cartesian, submit):
        super().__init__()
        self.cartesian, self.submit = cartesian, submit
        self.can_move = False
        self.feedback = None
        self.in_radians = False
        self.settings = QSettings('AGV', 'OperatorUI')
        self.key = 'arm_targets/tcp' if cartesian else 'arm_targets/joints'
        self.presets = self.settings.value(self.key, {}, type=dict)
        layout = QVBoxLayout(self)
        if cartesian:
            description = label('SDK 工件参考系中的 TCP 绝对位姿，逆解后按关节插补运动。', 'hint')
            description.setWordWrap(True)
            layout.addWidget(description)
        else:
            units = QHBoxLayout()
            units.addWidget(QLabel('角度单位'))
            self.angle_unit = QComboBox()
            self.angle_unit.addItems(['度 (°)', '弧度 (rad)'])
            units.addWidget(self.angle_unit)
            units.addStretch(1)
            layout.addLayout(units)

        grid = QGridLayout()
        layout.addLayout(grid)
        names = ('X', 'Y', 'Z', 'Rx', 'Ry', 'Rz') if cartesian else ('J1', 'J2', 'J3', 'J4', 'J5', 'J6')
        self.fields = []
        self.field_titles = []
        for index, name in enumerate(names):
            unit = 'mm' if cartesian and index < 3 else '°'
            title = f'{name} ({unit})'
            field = QLineEdit()
            field.setAccessibleName(title)
            validator = QDoubleValidator(field)
            validator.setLocale(QLocale.c())
            validator.setNotation(QDoubleValidator.StandardNotation)
            field.setValidator(validator)
            field.textChanged.connect(self.update_buttons)
            caption = QLabel(title)
            self.field_titles.append(caption)
            grid.addWidget(caption, index // 3 * 2, index % 3)
            grid.addWidget(field, index // 3 * 2 + 1, index % 3)
            self.fields.append(field)

        presets_row = QHBoxLayout()
        self.preset = QComboBox()
        self.preset.addItem('选择常用位姿')
        self.preset.addItems(sorted(self.presets))
        self.preset.activated[str].connect(self.load_preset)
        presets_row.addWidget(self.preset, 1)
        self.save = QPushButton('保存为常用位姿')
        self.save.clicked.connect(self.save_preset)
        presets_row.addWidget(self.save)
        layout.addLayout(presets_row)

        actions = QHBoxLayout()
        self.copy = QPushButton('读取当前位置')
        self.copy.clicked.connect(lambda: self.fill(self.feedback))
        actions.addWidget(self.copy)
        actions.addWidget(QLabel('速度倍率'))
        self.speed = QDoubleSpinBox()
        self.speed.setRange(1, 100)
        self.speed.setValue(5)
        self.speed.setSuffix(' %')
        actions.addWidget(self.speed)
        self.move = QPushButton('移动到目标')
        self.move.setProperty('primary', True)
        self.move.clicked.connect(self.send)
        actions.addWidget(self.move)
        layout.addLayout(actions)
        self.status = label(role='hint')
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        layout.addStretch(1)
        if not cartesian:
            self.angle_unit.currentIndexChanged.connect(self.set_angle_unit)
        self.update_buttons()

    def set_angle_unit(self, index):
        self.in_radians = index == 1
        convert = math.radians if self.in_radians else math.degrees
        unit = 'rad' if self.in_radians else '°'
        for joint, (field, caption) in enumerate(zip(self.fields, self.field_titles), 1):
            title = f'J{joint} ({unit})'
            caption.setText(title)
            field.setAccessibleName(title)
            try:
                value = float(field.text())
            except ValueError:
                continue
            if math.isfinite(value):
                field.setText(self.format_value(convert(value)))
        self.update_buttons()

    def values(self):
        try:
            values = [float(field.text()) for field in self.fields]
        except ValueError:
            return None
        if not all(map(math.isfinite, values)):
            return None
        limit = 3.0 if self.in_radians else math.degrees(3.0)
        if not self.cartesian and any(abs(angle) > limit for angle in values):
            return None
        return values

    def update_buttons(self):
        valid = self.values() is not None
        self.move.setEnabled(valid and self.can_move)
        self.save.setEnabled(valid)
        self.copy.setEnabled(self.feedback is not None)

    def update_arm(self, arm, can_move):
        self.can_move = can_move and arm['target_ready']
        self.feedback = arm['sdk_pose_display' if self.cartesian else 'positions_deg']
        if self.cartesian:
            self.can_move = self.can_move and self.feedback is not None
        self.update_buttons()

    def fill(self, values):
        if values is not None:
            for field, value in zip(self.fields, values):
                field.setText(self.format_value(math.radians(value) if self.in_radians else value))

    def format_value(self, value):
        return format(value, '.4f' if self.cartesian else '.12f').rstrip('0').rstrip('.')

    def load_preset(self, name):
        self.fill(self.presets.get(name))

    def save_preset(self):
        values = self.values()
        if values is None:
            return
        name, accepted = QInputDialog.getText(self, '保存常用位姿', '名称')
        name = name.strip()
        if not accepted or not name:
            return
        if name in self.presets or name == self.preset.itemText(0):
            self.status.setText('已有同名位姿，请使用另一个名称。')
            return
        self.presets[name] = [math.degrees(value) for value in values] if self.in_radians else values
        self.settings.setValue(self.key, self.presets)
        self.preset.addItem(name)
        self.preset.setCurrentText(name)
        self.status.setText(f'已保存「{name}」')

    def send(self):
        values = self.values()
        if not self.can_move or values is None:
            return
        if self.cartesian:
            target = [*(value / 1000 for value in values[:3]), *map(math.radians, values[3:])]
        else:
            target = values if self.in_radians else list(map(math.radians, values))
        self.submit('arm_target', self.cartesian, target, self.speed.value()/100)
