"""UI and ROS bridge for selecting multiple objects on a frozen RGB frame."""
import base64
import json
import time
from uuid import uuid4

import cv2
import numpy as np
from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtGui import QColor, QPainter, QPen
from PyQt5.QtWidgets import QMessageBox, QPlainTextEdit, QPushButton, QHBoxLayout, QWidget
from std_msgs.msg import String

from .images import ImageView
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
        self.pending_at = 0.
        self.submitted_at = 0.

    @property
    def moving(self):
        return self.state.get('state') in MOTION

    def command(self, operation, *args):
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
        request = dict(owner=self.owner, op=operation)
        if operation in {'plan', 'recheck'}:
            self.state['executable'] = False
        if operation == 'plan':
            request['points'] = args[0]
        if operation == 'reset':
            self.state = {}
        else:
            self.pending, self.pending_at = operation, time.monotonic()
            self.state['state'] = {'freeze': 'freezing', 'plan': 'planning', 'recheck': 'planning',
                                   'execute': 'submitting'}[operation]
            self.state['message'] = {'freeze': '正在冻结 RGB-D…', 'plan': '正在规划…',
                                     'recheck': '正在检查剩余轨迹…',
                                     'execute': '正在提交执行请求…'}[operation]
        self.publisher.publish(String(data=json.dumps(request)))
        if operation == 'reset':
            self.owner = None

    def receive(self, msg):
        try:
            result = json.loads(msg.data)
            if not self.owner or result.get('owner') != self.owner:
                return
            if 'image' in result:
                pixels = np.frombuffer(base64.b64decode(result['image'], validate=True), np.uint8)
                image = cv2.imdecode(pixels, cv2.IMREAD_COLOR)
                result['image'] = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
            self.state.update(result)
            state = result.get('state')
            if state != 'planning':
                self.pending = None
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
            elif self.pending not in {'plan', 'recheck'} or not self.ready():
                self.pending = None
                self.state.update(state='error', message='规划后端未响应，请核对连接')
        return dict(self.state, ready=self.ready(), pending=self.pending is not None)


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
        for index, (x, y) in enumerate(self.points, 1):
            x, y = left + int((x+.5)*width/columns), top + int((y+.5)*height/rows)
            painter.setPen(QPen(QColor('white'), 2))
            painter.setBrush(QColor('#1459b5'))
            painter.drawEllipse(x-10, y-10, 20, 20)
            painter.drawText(x-10, y-10, 20, 20, Qt.AlignCenter, str(index))


class ScanPlanningPage(QWidget):
    def __init__(self, submit, launch, rviz):
        super().__init__()
        self.submit = submit
        self.state = {}
        self.points = []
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

        self.start = button('启动规划预览后端', launch)
        self.freeze = button('冻结 RGB-D', self.freeze_frame)
        selection_tools = QHBoxLayout()
        controls.addLayout(selection_tools)
        self.undo = button('撤销末点', self.undo_point, selection_tools)
        self.clear = button('回到直播', self.clear_frame, selection_tools)
        self.clear.setToolTip('清空选点并返回实时画面')
        self.plan = button('分割并生成轨迹', self.plan_objects)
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

    def freeze_frame(self):
        self.points.clear()
        self.waiting = True
        self.submit('scan_command', 'freeze')
        self.refresh(self.state, self.live)

    def undo_point(self):
        if self.points:
            self.points.pop()
        self.refresh(self.state, self.live)

    def clear_frame(self):
        self.points.clear()
        self.waiting = True
        self.submit('scan_command', 'reset')
        self.refresh(self.state, self.live)

    def plan_objects(self):
        self.waiting = True
        self.submit('scan_command', 'plan', list(self.points))
        self.refresh(self.state, self.live)

    def execute_route(self):
        answer = QMessageBox.question(
            self, '执行机械臂轨迹',
            '请确认工作区已清空，实际工件位置与冻结画面一致，并已检查整批路径。现在执行？',
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer == QMessageBox.Yes and self.state.get('executable') and not self.waiting:
            self.waiting = True
            self.submit('scan_command', 'execute')
            self.refresh(self.state, self.live)

    def recheck_route(self):
        self.waiting = True
        self.submit('scan_command', 'recheck')
        self.refresh(self.state, self.live)

    def add_point(self, x, y):
        if self.image.selectable and len(self.points) < 20 and (x, y) not in self.points:
            self.points.append((x, y))
        self.refresh(self.state, self.live)

    def refresh(self, state, live):
        if self.state is not state:
            self.waiting = False
        self.state, self.live = state, live
        ready = state.get('ready', False)
        phase = state.get('state')
        frozen = state.get('image')
        locked = self.waiting or state.get('pending') or phase in MOTION
        editable = (ready and frozen is not None and not locked and not state.get('executable')
                    and phase in {'frozen', 'error'})
        self.image.selectable = editable
        self.image.points = self.points if frozen is not None else []
        self.image.display((frozen, None) if frozen is not None else live)
        self.image.update()
        self.image_mode.setText('冻结帧' if frozen is not None else '实时画面')
        self.start.setEnabled(not ready and not locked)
        self.freeze.setEnabled(ready and not locked)
        self.undo.setEnabled(editable and bool(self.points))
        self.clear.setEnabled(not locked and frozen is not None)
        self.plan.setEnabled(editable and bool(self.points))
        self.execute.setEnabled(ready and not locked and bool(state.get('executable')))
        self.recheck.setVisible(bool(state.get('resumable')))
        self.recheck.setEnabled(ready and not locked)
        message = state.get('message') or ('冻结画面后，按执行顺序点击多个物体。' if ready
                                          else '等待路径规划后端')
        self.info.setText(message + (f' · 已选择 {len(self.points)} 个物体' if self.points else ''))
        completed = state.get('completed', [])
        current = state.get('current_object')
        results = '\n'.join(
            f"#{entry['id']}  " + ('已完成' if entry['id'] in completed else
                                  '执行中' if entry['id'] == current and phase == 'executing' else
                                  '未完成，待重查' if entry['id'] == current and phase == 'failed' else
                                  entry['error'] or f"{entry['count']} 个轨迹位姿")
            for entry in state.get('objects', []))
        if self.results.toPlainText() != results:
            self.results.setPlainText(results)
