"""Occupancy map, vehicle pose, route and point selection in a Qt widget."""
import math

import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QPushButton, QHBoxLayout, QWidget

from .theme import label, panel


class MapView(QWidget):
    picked = pyqtSignal(float, float, object)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(360, 300)
        self.grid = self.image = None
        self.path = ()
        self.robot = self.goal = None
        self.selectable = False
        self.zoom = 1.
        self.pan = QPointF()
        self.press = self.drag = self.pan_start = None

    def display(self, state, selectable):
        grid = state.get('grid')
        if grid is not self.grid:
            self.grid = grid
            self.image = None
            self.press = self.drag = None
            if grid is not None:
                cells = np.frombuffer(grid.cells, dtype=np.uint8).reshape(grid.height, grid.width)
                pixels = np.where(cells > 100, 157, 247 - cells.astype(np.int16)*2).astype(np.uint8)
                pixels = np.ascontiguousarray(pixels[::-1])
                self.image = QImage(pixels.data, grid.width, grid.height, pixels.strides[0],
                                    QImage.Format_Grayscale8).copy()
            self.reset_view()
        self.path, self.robot, self.goal = state.get('path', ()), state.get('robot'), state.get('goal')
        if self.selectable and not selectable:
            self.press = self.drag = None
        self.selectable = selectable
        self.setCursor(Qt.CrossCursor if selectable else Qt.ArrowCursor)
        self.update()

    def reset_view(self):
        self.zoom = 1.
        self.pan = QPointF()
        self.update()

    def placement(self):
        scale = min(self.width()/self.grid.width, self.height()/self.grid.height) * self.zoom
        origin = self.pan + QPointF((self.width() - scale*self.grid.width)/2,
                                   (self.height() - scale*self.grid.height)/2)
        return origin, scale

    def from_screen(self, point):
        origin, scale = self.placement()
        relative = point - origin
        return self.grid.to_world(relative.x()/scale, relative.y()/scale)

    def to_screen(self, x, y):
        origin, scale = self.placement()
        u, v = self.grid.to_image(x, y)
        return origin + QPointF(scale*u, scale*v)

    def paintEvent(self, _):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor('#101923'))
        if self.image is None:
            painter.setPen(QColor('#a5b8cb'))
            painter.drawText(self.rect(), Qt.AlignCenter, '等待地图话题')
            return
        origin, scale = self.placement()
        painter.drawImage(QRectF(origin.x(), origin.y(), self.grid.width*scale,
                                self.grid.height*scale), self.image)
        painter.setRenderHint(QPainter.Antialiasing)
        if self.path:
            painter.setPen(QPen(QColor('#008573'), 3, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            painter.drawPolyline(QPolygonF([self.to_screen(x, y) for x, y in self.path]))
        if self.goal is not None:
            self.arrow(painter, self.goal, '#d14c19')
        if self.robot is not None:
            self.arrow(painter, self.robot, '#175ccb')
        if self.press is not None and self.drag is not None:
            painter.setPen(QPen(QColor('#d14c19'), 2, Qt.DashLine))
            painter.drawLine(self.press, self.drag)

    def arrow(self, painter, pose, color):
        x, y, yaw = pose
        center = self.to_screen(x, y)
        heading = yaw - self.grid.origin[2]
        forward = QPointF(math.cos(heading), -math.sin(heading))
        side = QPointF(-forward.y(), forward.x())
        painter.setPen(QPen(QColor('white'), 1.5))
        painter.setBrush(QColor(color))
        painter.drawPolygon(QPolygonF([center + 14*forward,
                                      center - 8*forward + 7*side,
                                      center - 8*forward - 7*side]))

    def wheelEvent(self, event):
        if self.grid is None:
            return
        cursor = event.posF()
        origin, scale = self.placement()
        self.zoom = min(30., max(.35, self.zoom * (1.2 if event.angleDelta().y() > 0 else 1/1.2)))
        new_origin, new_scale = self.placement()
        self.pan += cursor - (new_origin + (new_scale/scale)*(cursor - origin))
        self.update()

    def mousePressEvent(self, event):
        if self.grid is None:
            return
        if event.button() == Qt.RightButton:
            self.pan_start = event.localPos()
        elif event.button() == Qt.LeftButton and self.selectable:
            self.press = event.localPos()

    def mouseMoveEvent(self, event):
        point = event.localPos()
        if self.pan_start is not None:
            self.pan += point - self.pan_start
            self.pan_start = point
        elif self.press is not None:
            self.drag = point
        self.update()

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.RightButton:
            self.pan_start = None
        elif event.button() == Qt.LeftButton and self.press is not None:
            start, end = self.press, event.localPos()
            self.press = self.drag = None
            if self.grid is not None and self.selectable:
                x, y = self.from_screen(start)
                yaw = None
                if (end - start).manhattanLength() >= 8:
                    end_x, end_y = self.from_screen(end)
                    yaw = math.atan2(end_y-y, end_x-x)
                self.picked.emit(x, y, yaw)
        self.update()


class NavigationPage(QWidget):
    def __init__(self, submit):
        super().__init__()
        self.submit = submit
        self.state = {}
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)
        map_panel, map_layout = panel()
        toolbar = QHBoxLayout()
        toolbar.addWidget(label('二维地图', 'panel-title'), 1)
        reset = QPushButton('复位视图')
        toolbar.addWidget(reset)
        map_layout.addLayout(toolbar)
        self.map = MapView()
        self.map.picked.connect(self.pick)
        reset.clicked.connect(self.map.reset_view)
        map_layout.addWidget(self.map, 1)
        map_layout.addWidget(label('滚轮缩放 · 右键平移 · 左键点选，拖动指定朝向', 'hint'))
        layout.addWidget(map_panel, 1)

        controls, controls_layout = panel('导航任务')
        controls.setFixedWidth(246)
        self.mode = label(role='readout')
        self.mode.setWordWrap(True)
        self.status = label()
        self.status.setWordWrap(True)
        controls_layout.addWidget(self.mode)
        controls_layout.addWidget(self.status)
        self.arm = QPushButton('允许地图点选导航')
        self.arm.setProperty('primary', True)
        self.arm.setCheckable(True)
        self.arm.clicked.connect(self.toggle_execution)
        controls_layout.addWidget(self.arm)
        self.cancel = QPushButton('取消任务')
        self.cancel.setProperty('danger', True)
        self.cancel.clicked.connect(lambda: submit('navigation_cancel'))
        controls_layout.addWidget(self.cancel)
        controls_layout.addSpacing(10)
        controls_layout.addWidget(label('地图坐标  ·  m', 'muted'))
        self.robot_position = label(role='readout')
        self.robot_position.setStyleSheet('color: #9fc5ff;')
        self.goal_position = label(role='readout')
        self.goal_position.setStyleSheet('color: #ffc18c;')
        controls_layout.addWidget(self.robot_position)
        controls_layout.addWidget(self.goal_position)
        controls_layout.addStretch(1)
        layout.addWidget(controls)
        self.refresh({})

    def toggle_execution(self, checked):
        self.arm.setEnabled(False)
        self.submit('navigation_enable', checked)

    def pick(self, x, y, yaw):
        self.submit('navigation_select', x, y, yaw, self.state['version'], self.state['execute'])

    def refresh(self, state):
        self.state = state
        busy, execute = state.get('busy', False), state.get('execute', False)
        reason = state.get('reason', '等待 ROS')
        self.arm.setChecked(execute)
        self.arm.setText('退出地图点选导航' if execute else '允许地图点选导航')
        self.arm.setEnabled(execute or (not busy and not reason))
        self.cancel.setEnabled(busy)
        self.map.display(state, not busy and (not reason if execute else state.get('preview_ready', False)))
        if execute:
            mode = '地图点选导航 · 单击发送目标'
        elif state.get('preview_ready'):
            mode = '规划预览 · 单击生成路径 · ' + (reason or '可启用导航')
        else:
            mode = reason or '等待路径规划服务'
        self.mode.setText(mode)
        detail = state.get('detail', '')
        if state.get('remaining') is not None:
            detail += f" · 剩余 {state['remaining']:.2f} m"
        self.status.setText(detail)
        robot, goal = state.get('robot'), state.get('goal')
        self.robot_position.setText(f'车体  {robot[0]:.2f}, {robot[1]:.2f}' if robot else '车体  —')
        self.goal_position.setText(f'目标  {goal[0]:.2f}, {goal[1]:.2f}' if goal else '目标  —')
