"""UI and ROS bridge for selecting multiple objects on a frozen RGB frame."""
import base64
from dataclasses import asdict
import json
import time
from uuid import uuid4

import cv2
import numpy as np
from pathplanner.scan_settings import ScanSettings
from PyQt5.QtCore import QTimer, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QPainter, QPen
from PyQt5.QtWidgets import QComboBox, QMessageBox, QPlainTextEdit, QPushButton, QHBoxLayout, QWidget
from std_msgs.msg import String

from .images import ImageView
from .scan_settings_dialog import ScanSettingsDialog
from .theme import label, panel

COMMAND = '/path_planner/operator/command'
STATUS = '/path_planner/operator/status'
MOTION = {'submitting', 'submitted', 'executing'}


class ScanPlanningRos:
    def __init__(self, node):
        self.node = node
        self.publisher = node.create_publisher(String, COMMAND, 10)
        node.create_subscription(String, STATUS, self.receive, 10)
        self.owner = None
        self.state = {}
        self.pending = None
        self.queued_preview = None
        self.pending_at = 0.
        self.submitted_at = 0.

    @property
    def moving(self):
        return self.state.get('state') in MOTION

    def command(self, operation, *args):
        if operation == 'preview' and self.pending == 'preview':
            self.queued_preview = args
            return
        if self.moving or self.pending is not None:
            return
        if not self.ready():
            if operation == 'reset':
                self.owner, self.state = None, {}
            else:
                self.state['message'] = '等待唯一的上位机路径规划后端'
            return
        if operation == 'freeze':
            self.owner = uuid4().hex
            self.state = {}
        if not self.owner:
            return
        if operation == 'execute' and not self.state.get('executable'):
            return
        if operation == 'repair' and not self.state.get('repairable'):
            return
        request = dict(owner=self.owner, op=operation)
        if operation in {'plan', 'preview', 'recheck', 'repair', 'invalidate'}:
            self.state['executable'] = False
            self.state['repairable'] = False
        if operation in {'plan', 'invalidate'}:
            self.state['skipped_regions'] = []
        if operation == 'plan':
            request['objects'] = args[0]
            if len(args) > 1:
                request['settings'] = args[1]
        if operation == 'preview':
            request['revision'], request['objects'] = args[:2]
            if len(args) > 2:
                request['settings'] = args[2]
            self.state['mask_preview_request'] = request['revision']
            self.pending, self.pending_at = operation, time.monotonic()
            self.publisher.publish(String(data=json.dumps(request)))
            return
        if operation == 'invalidate':
            self.publisher.publish(String(data=json.dumps(request)))
            return
        if operation == 'reset':
            self.state = {}
        else:
            self.pending, self.pending_at = operation, time.monotonic()
            self.state['state'] = {'freeze': 'freezing', 'plan': 'planning', 'recheck': 'planning',
                                   'repair': 'planning', 'execute': 'submitting'}[operation]
            self.state['message'] = {'freeze': '正在冻结 RGB-D…', 'plan': '正在规划…',
                                     'recheck': '正在检查剩余轨迹…',
                                     'repair': '正在重规划失败区域…',
                                     'execute': '正在提交执行请求…'}[operation]
        self.publisher.publish(String(data=json.dumps(request)))
        if operation == 'reset':
            self.owner = None

    def receive(self, msg):
        try:
            result = json.loads(msg.data)
            if not self.owner or result.get('owner') != self.owner:
                return
            state = result.get('state')
            if state == 'mask_preview':
                if (self.pending != 'preview'
                        or result.get('revision') != self.state.get('mask_preview_request')):
                    return
            if 'image' in result:
                pixels = np.frombuffer(base64.b64decode(result['image'], validate=True), np.uint8)
                image = cv2.imdecode(pixels, cv2.IMREAD_COLOR)
                result['image'] = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
            if state == 'mask_preview':
                self.state.update(mask_preview_revision=result['revision'],
                                  mask_preview_image=result.get('image'),
                                  mask_preview_message=result['message'],
                                  mask_preview_objects=result.get('objects', []))
                self.pending = None
                if self.queued_preview is not None:
                    preview, self.queued_preview = self.queued_preview, None
                    self.command('preview', *preview)
                return
            self.state.update(result)
            if state == 'frozen':
                self.state['frozen_image'] = result.get('image')
            if state != 'planning' and (self.pending != 'preview' or state == 'error'):
                self.pending = None
                self.queued_preview = None
            if state in {'submitted', 'executing', 'completed', 'failed'}:
                self.state['executable'] = False
            if state == 'submitted':
                self.submitted_at = time.monotonic()
        except (ValueError, TypeError, AttributeError, cv2.error) as error:
            self.node.get_logger().warning(f'无法读取批量规划结果：{error}')

    def ready(self):
        return self.publisher.get_subscription_count() == 1 and self.node.count_publishers(STATUS) == 1

    def snapshot(self):
        if self.state.get('state') == 'submitted' and time.monotonic() - self.submitted_at > 5:
            self.state['message'] = '尚未收到驱动确认，请现场核对状态，执行请求不会自动重发'
        if self.pending and time.monotonic() - self.pending_at > 5:
            if self.pending == 'execute':
                self.state['message'] = '驱动确认超时，请现场核对状态，执行请求不会自动重发'
            elif self.pending not in {'plan', 'preview', 'recheck', 'repair'} or not self.ready():
                self.pending = None
                self.queued_preview = None
                self.state.update(state='error', message='规划后端未响应，请核对连接')
        return dict(self.state, ready=self.ready(), pending=self.pending is not None,
                    preview_pending=self.pending == 'preview')


class SelectionImage(ImageView):
    selected = pyqtSignal(int, int)

    def __init__(self):
        super().__init__('等待 RGB 图像')
        self.points = []
        self.selectable = False

    def image_bounds(self):
        pixmap = self.pixmap()
        if not pixmap or pixmap.isNull():
            return None
        bounds = self.contentsRect()
        return (bounds.x() + (bounds.width() - pixmap.width()) // 2,
                bounds.y() + (bounds.height() - pixmap.height()) // 2,
                pixmap.width(), pixmap.height())

    def mousePressEvent(self, event):
        bounds = self.image_bounds()
        if self.selectable and bounds and event.button() == Qt.LeftButton:
            left, top, width, height = bounds
            x, y = event.x() - left, event.y() - top
            if 0 <= x < width and 0 <= y < height:
                rows, columns = self.rgb.shape[:2]
                self.selected.emit(x * columns // width, y * rows // height)

    def paintEvent(self, event):
        super().paintEvent(event)
        bounds = self.image_bounds()
        if not bounds or not self.points:
            return
        left, top, width, height = bounds
        rows, columns = self.rgb.shape[:2]
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        for index, x, y, mark in self.points:
            x, y = left + int((x+.5)*width/columns), top + int((y+.5)*height/rows)
            painter.setPen(QPen(QColor('white'), 2))
            painter.setBrush(QColor('#1b7356' if mark else '#a63845'))
            painter.drawEllipse(x-10, y-10, 20, 20)
            painter.drawText(x-10, y-10, 20, 20, Qt.AlignCenter, f'{"+" if mark else "−"}{index}')


class ScanPlanningPage(QWidget):
    def __init__(self, submit, launch, rviz, *, stop_backend=None):
        super().__init__()
        self.submit = submit
        self.state = {}
        self.objects = []
        self.edits = []
        self.dirty = False
        self.planning_image = None
        self.scan_settings = None
        self.mask_revision = 0
        self.mask_timer = QTimer(self)
        self.mask_timer.setSingleShot(True)
        self.mask_timer.setInterval(160)
        self.mask_timer.timeout.connect(self.request_mask_preview)
        self.live = None
        self.waiting = False
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)
        image_panel, image_layout = panel()
        header = QHBoxLayout()
        header.addWidget(label('彩色图像与选点', 'panel-title'), 1)
        self.image_mode = label('实时画面', 'muted')
        header.addWidget(self.image_mode)
        image_layout.addLayout(header)
        prompts = QHBoxLayout()
        prompts.addWidget(label('选点方式', 'muted'))
        self.point_mode = QComboBox()
        self.point_mode.addItems(['新物体', '加正点 (+)', '加负点 (−)'])
        prompts.addWidget(self.point_mode)
        self.selected_object = QComboBox()
        self.selected_object.setAccessibleName('要修正的物体')
        self.selected_object.setMinimumContentsLength(7)
        prompts.addWidget(self.selected_object)
        prompts.addStretch(1)
        image_layout.addLayout(prompts)
        self.image = SelectionImage()
        self.image.selected.connect(self.add_point)
        image_layout.addWidget(self.image, 1)
        layout.addWidget(image_panel, 1)
        control_panel, controls = panel('扫描任务')
        control_panel.setFixedWidth(256)
        layout.addWidget(control_panel)

        def button(label, callback, target=controls):
            widget = QPushButton(label)
            widget.clicked.connect(callback)
            target.addWidget(widget)
            return widget

        self.start = button('启动规划后端', launch)
        if stop_backend is not None:
            self.stop_backend = button('停止规划后端', stop_backend)
            self.stop_backend.setEnabled(False)
        self.freeze = button('冻结 RGB-D', self.freeze_frame)
        self.settings_button = button('规划设置', self.edit_scan_settings)
        selection_tools = QHBoxLayout()
        controls.addLayout(selection_tools)
        self.undo = button('撤销末点', self.undo_point, selection_tools)
        self.clear = button('回到直播', self.clear_frame, selection_tools)
        self.clear.setToolTip('清空选点并返回实时画面')
        self.plan = button('分割并生成轨迹', self.plan_objects)
        self.repair = button('重规划失败区域', self.repair_route)
        self.execute = button('确认执行整批', self.execute_route)
        self.recheck = button('重查未完成物体', self.recheck_route)
        self.plan.setProperty('primary', True)
        self.execute.setProperty('primary', True)
        button('打开轨迹 RViz', rviz)
        self.info = label(role='readout')
        self.info.setWordWrap(True)
        controls.addWidget(self.info)
        self.results = QPlainTextEdit()
        self.results.setReadOnly(True)
        self.results.setPlaceholderText('各物体的规划结果')
        controls.addWidget(self.results, 1)
        self.refresh({}, None)

    def reset_points(self):
        self.mask_timer.stop()
        self.mask_revision += 1
        self.objects.clear()
        self.edits.clear()
        self.selected_object.clear()
        self.point_mode.setCurrentIndex(0)
        self.dirty = False
        self.planning_image = None

    def freeze_frame(self):
        self.reset_points()
        self.waiting = True
        self.submit('scan_command', 'freeze')
        self.refresh(self.state, self.live)

    def undo_point(self):
        if self.edits:
            index = self.edits.pop()
            self.objects[index].pop()
            if not self.objects[index]:
                self.objects.pop()
                self.selected_object.removeItem(index)
            self.mark_edited()
        self.refresh(self.state, self.live)

    def clear_frame(self):
        self.reset_points()
        self.waiting = True
        self.submit('scan_command', 'reset')
        self.refresh(self.state, self.live)

    def plan_objects(self):
        self.waiting = True
        self.planning_image = self.state.get('image')
        self.submit('scan_command', 'plan', self.object_prompts(), asdict(self.current_scan_settings()))
        self.refresh(self.state, self.live)

    def current_scan_settings(self):
        return self.scan_settings or ScanSettings().override(self.state.get('scan_settings_defaults', {}))

    def edit_scan_settings(self):
        defaults = ScanSettings().override(self.state.get('scan_settings_defaults', {}))
        current = self.current_scan_settings()
        dialog = ScanSettingsDialog(current, defaults, self)
        if dialog.exec_() != ScanSettingsDialog.Accepted or dialog.settings == current:
            return
        self.scan_settings = dialog.settings
        if self.objects:
            self.mark_edited()
        self.refresh(self.state, self.live)

    def object_prompts(self):
        return [{'points': [(x, y) for x, y, _ in points],
                 'labels': [mark for _, _, mark in points]} for points in self.objects]

    def request_mask_preview(self):
        if not self.objects or not self.dirty or not self.state.get('ready'):
            return
        self.submit('scan_command', 'preview', self.mask_revision, self.object_prompts(),
                    asdict(self.current_scan_settings()))

    def execute_route(self):
        detail = '请确认工作区已清空，实际工件位置与冻结画面一致，并已检查整批路径。'
        skipped = self.skipped_description()
        if skipped:
            detail += f'\n{skipped}。请确认可以接受这些区域漏扫。'
        answer = QMessageBox.question(
            self, '执行机械臂轨迹', detail + '\n现在执行？',
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer == QMessageBox.Yes and self.state.get('executable') and not self.waiting and not self.dirty:
            self.waiting = True
            self.submit('scan_command', 'execute')
            self.refresh(self.state, self.live)

    def skipped_description(self):
        regions = self.state.get('skipped_regions', [])
        return '；'.join(
            f"物体 #{region['object_id']} 跳过第 {region['first_point']}–{region['last_point']} 点"
            for region in regions)

    def repair_route(self):
        self.waiting = True
        self.submit('scan_command', 'repair')
        self.refresh(self.state, self.live)

    def recheck_route(self):
        self.waiting = True
        self.submit('scan_command', 'recheck')
        self.refresh(self.state, self.live)

    def add_point(self, x, y):
        if not self.image.selectable:
            return
        mode = self.point_mode.currentIndex()
        if mode == 0:
            if len(self.objects) >= 20 or any((x, y) == points[0][:2] for points in self.objects):
                return
            index = len(self.objects)
            self.objects.append([])
            self.selected_object.addItem(f'物体 #{index + 1}')
            self.selected_object.setCurrentIndex(index)
        else:
            index = self.selected_object.currentIndex()
            if index < 0 or any((x, y) == point[:2] for point in self.objects[index]):
                return
        self.objects[index].append((x, y, int(mode != 2)))
        self.edits.append(index)
        self.mark_edited()
        self.refresh(self.state, self.live)

    def mark_edited(self):
        if not self.dirty and (self.state.get('executable') or self.state.get('repairable')):
            self.submit('scan_command', 'invalidate')
        self.dirty = True
        self.planning_image = None
        self.mask_revision += 1
        if self.objects:
            self.mask_timer.start()
        else:
            self.mask_timer.stop()

    def refresh(self, state, live):
        if self.state is not state:
            self.waiting = False
        self.state, self.live = state, live
        ready = state.get('ready', False)
        phase = state.get('state')
        frozen = state.get('image')
        if phase == 'planned' and self.planning_image is not None and frozen is not self.planning_image:
            self.planning_image = None
            self.dirty = False
        locked = self.waiting or state.get('pending') or phase in MOTION
        editable = (ready and frozen is not None and (not locked or state.get('preview_pending'))
                    and not state.get('resumable')
                    and not state.get('completed') and phase in {'frozen', 'error', 'planned'})
        preview_ready = state.get('mask_preview_revision') == self.mask_revision
        show_mask = self.dirty and bool(self.objects) and preview_ready
        mask_image = state.get('mask_preview_image') if show_mask else None
        displayed = state.get('frozen_image', frozen) if self.dirty else frozen
        if mask_image is not None:
            displayed = mask_image
        self.image.selectable = editable
        self.image.points = ([(index, *point) for index, points in enumerate(self.objects, 1) for point in points]
                             if frozen is not None else [])
        self.image.display((displayed, None) if displayed is not None else live)
        self.image.update()
        self.image_mode.setText('掩码预览' if mask_image is not None
                                else '冻结帧' if frozen is not None else '实时画面')
        self.start.setEnabled(not ready and not locked)
        self.freeze.setEnabled(ready and not locked)
        self.settings_button.setEnabled(not locked and not state.get('resumable')
                                        and not state.get('completed'))
        self.point_mode.setEnabled(editable)
        self.selected_object.setEnabled(editable and bool(self.objects))
        self.undo.setEnabled(editable and bool(self.edits))
        self.clear.setEnabled(not locked and frozen is not None)
        self.plan.setEnabled(editable and not locked and bool(self.objects) and preview_ready)
        self.repair.setVisible(bool(state.get('repairable')))
        self.repair.setEnabled(ready and not locked and not self.dirty and bool(state.get('repairable')))
        self.execute.setEnabled(ready and not locked and not self.dirty and bool(state.get('executable')))
        self.recheck.setVisible(bool(state.get('resumable')))
        self.recheck.setEnabled(ready and not locked)
        message = state.get('message') or ('冻结画面后，按执行顺序点击多个物体。' if ready
                                          else '等待路径规划后端')
        if self.dirty and self.objects and phase in {'frozen', 'planned'}:
            message = state['mask_preview_message'] if show_mask else '正在生成掩码预览…'
        elif skipped := self.skipped_description():
            message += f' · {skipped}'
        self.info.setText(message + (f' · 已选择 {len(self.objects)} 个物体' if self.objects else ''))
        completed = state.get('completed', [])
        current = state.get('current_object')
        partial = {region['object_id'] for region in state.get('skipped_regions', [])}
        if self.dirty and phase in {'frozen', 'planned'}:
            entries = state.get('mask_preview_objects', []) if show_mask else []
            results = '\n'.join(f"#{entry['id']}  {entry['error'] or '掩码已生成'}" for entry in entries)
        else:
            results = '\n'.join(
                f"#{entry['id']}  " + (
                    '已完成保留段' if entry['id'] in completed and entry['id'] in partial else
                    '已完成' if entry['id'] in completed else
                    '执行中' if entry['id'] == current and phase == 'executing' else
                    '未完成，待重查' if entry['id'] == current and phase == 'failed' else
                    entry['error'] or f"{entry['count']} 个轨迹位姿")
                for entry in state.get('objects', []))
        if self.results.toPlainText() != results:
            self.results.setPlainText(results)
