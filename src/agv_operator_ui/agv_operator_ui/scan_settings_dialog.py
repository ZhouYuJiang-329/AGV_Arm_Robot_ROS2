"""Planning settings for the frozen RGB-D scan."""

from dataclasses import asdict

from pathplanner.scan_settings import ScanSettings
from PyQt5.QtWidgets import (
    QComboBox, QDialog, QDialogButtonBox, QDoubleSpinBox, QFormLayout,
    QLabel, QLineEdit, QSpinBox, QTabWidget, QVBoxLayout, QWidget,
)


class ScanSettingsDialog(QDialog):
    def __init__(self, current, defaults, parent=None):
        super().__init__(parent)
        self.defaults = defaults
        self.settings = current
        self.fields = {}
        self.setWindowTitle('路径规划设置')
        self.setMinimumWidth(450)
        layout = QVBoxLayout(self)
        self.tabs = QTabWidget()
        layout.addWidget(self.tabs)

        scan = self.tab('扫描路径')
        self.direction = QComboBox()
        self.direction.addItem('Short · 沿短轴', 'Short')
        self.direction.addItem('Long · 沿长轴', 'Long')
        scan.addRow('扫描方向', self.direction)
        self.integer(scan, 'spacing', '扫描线间距', 1, 4096, ' px')
        self.integer(scan, 'interpolation_points', '第 1、3、5… 段插值点数', 1, 1000)
        self.integer(scan, 'alternate_interpolation_points', '第 2、4、6… 段插值点数', 1, 1000)

        mask = self.tab('掩码与 SAM2')
        self.shrink_mode = QComboBox()
        self.shrink_mode.addItem('按物理距离', 'metric')
        self.shrink_mode.addItem('按固定像素', 'pixels')
        mask.addRow('边缘腐蚀方式', self.shrink_mode)
        self.decimal(mask, 'mask_safety_margin_mm', '向内收缩', 0., 1000., 2, ' mm')
        radius = self.integer(mask, 'shrink_factor', '固定腐蚀半径', 0, 4096, ' px')
        radius.setToolTip('设为 0 可关闭腐蚀')
        self.decimal(mask, 'mask_min_area_ratio', '掩码最小面积占比', 0., 100., 4, ' %')
        self.decimal(mask, 'mask_max_area_ratio', '掩码最大面积占比', 0., 100., 4, ' %')
        self.decimal(mask, 'mask_min_depth_valid_ratio', '最低有效深度占比', 0., 100., 2, ' %')
        self.decimal(mask, 'sam_confidence', 'SAM2 置信度阈值', 0., 100., 2, ' %')
        self.device = QLineEdit()
        self.device.setPlaceholderText('auto、cpu 或显卡编号，例如 0')
        mask.addRow('SAM2 推理设备', self.device)

        transfer = self.tab('转场与绕行')
        self.decimal(transfer, 'transfer_lift_mm', '沿探头法向退离距离', 0.01, 1000., 2, ' mm')
        self.decimal(transfer, 'transfer_clearance_mm', '巡航间隙', 0.01, 1000., 2, ' mm')

        self.error = QLabel()
        self.error.setWordWrap(True)
        self.error.setProperty('role', 'fault')
        self.error.hide()
        layout.addWidget(self.error)
        buttons = QDialogButtonBox(
            QDialogButtonBox.Ok | QDialogButtonBox.Cancel | QDialogButtonBox.RestoreDefaults)
        buttons.button(QDialogButtonBox.Ok).setText('应用')
        buttons.button(QDialogButtonBox.Cancel).setText('取消')
        buttons.button(QDialogButtonBox.RestoreDefaults).setText('恢复默认值')
        buttons.button(QDialogButtonBox.RestoreDefaults).clicked.connect(lambda: self.load(self.defaults))
        buttons.accepted.connect(self.apply)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)
        self.shrink_mode.currentIndexChanged.connect(self.update_shrink_mode)
        self.load(current)

    def tab(self, title):
        page = QWidget()
        form = QFormLayout(page)
        self.tabs.addTab(page, title)
        return form

    def integer(self, form, name, title, minimum, maximum, suffix=''):
        field = QSpinBox()
        field.setRange(minimum, maximum)
        field.setSuffix(suffix)
        self.fields[name] = (field, 1)
        form.addRow(title, field)
        return field

    def decimal(self, form, name, title, minimum, maximum, digits, suffix):
        field = QDoubleSpinBox()
        field.setDecimals(digits)
        field.setRange(minimum, maximum)
        field.setSuffix(suffix)
        self.fields[name] = (field, 100 if suffix == ' %' else 1)
        form.addRow(title, field)

    def update_shrink_mode(self):
        metric = self.shrink_mode.currentData() == 'metric'
        self.fields['mask_safety_margin_mm'][0].setEnabled(metric)
        self.fields['shrink_factor'][0].setEnabled(not metric)

    def load(self, settings):
        values = asdict(settings)
        self.direction.setCurrentIndex(self.direction.findData(settings.scan_mode))
        self.shrink_mode.setCurrentIndex(int(settings.shrink_factor >= 0))
        self.device.setText(settings.sam_device)
        for name, (field, factor) in self.fields.items():
            field.setValue(max(field.minimum(), values[name] * factor))
        self.update_shrink_mode()
        self.error.hide()

    def apply(self):
        values = {name: field.value() if factor == 1 else field.value() / factor
                  for name, (field, factor) in self.fields.items()}
        values.update(scan_mode=self.direction.currentData(), sam_device=self.device.text().strip())
        if self.shrink_mode.currentData() == 'metric':
            values['shrink_factor'] = -1
        try:
            self.settings = ScanSettings(**values)
        except ValueError as error:
            self.error.setText(str(error))
            self.error.show()
            return
        self.accept()
