"""Operator console with status, camera, manual control and live robot model."""
import argparse
from datetime import datetime
import math
import os
from pathlib import Path
import signal
import sys
import time

from ament_index_python.packages import get_package_share_directory
from handeye_calibration.gui import CalibrationWindow
from PyQt5.QtCore import QSettings, QSize, Qt, QTimer
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QGridLayout, QGroupBox,
    QFrame, QHBoxLayout, QLabel, QLineEdit, QListWidget, QListWidgetItem, QMainWindow, QPlainTextEdit,
    QPushButton, QScrollArea, QSplitter, QStackedWidget, QTabWidget, QVBoxLayout, QWidget,
)
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
import yaml

from .arm_targets import ArmTargets
from .images import ImageView
from .model import RobotModel
from .navigation_view import NavigationPage
from .processes import Processes, ipv4_address, launch_command
from .ros_worker import RosWorker
from .scan_planning import MOTION, ScanPlanningPage
from .theme import apply_theme, label, navigation_icon, panel, tone
from .workcell import HistoryDialog, ScanTask, WorkflowPage

DEVICES = ('相机', '机械臂', 'AGV')


def spinbox(minimum, maximum, value, suffix):
    field = QDoubleSpinBox()
    field.setRange(minimum, maximum)
    field.setDecimals(2)
    field.setValue(value)
    field.setSuffix(' ' + suffix)
    return field


def button(label, action, layout):
    widget = QPushButton(label)
    widget.clicked.connect(action)
    layout.addWidget(widget)
    return widget


class OperatorWindow(QMainWindow):
    def __init__(self, config, enable_rendering=True):
        super().__init__()
        self.config = config
        self.worker = RosWorker(config)
        self.processes = Processes(self)
        self.processes.log.connect(self.write_log)
        self.seen_ready = set()
        self.retry = set()
        self.agv_velocity = (0., 0., 0.)
        self.drive_button = None
        self.closing_at = None
        self.close_complete = False
        self.snap = {}
        self.last_errors = {}
        self.logged_status = {}
        self.connection_targets = {}
        self.arm_route = False
        self.setWindowTitle('AGV 上位机')
        self.resize(1380, 880)
        central = QWidget()
        central.setObjectName('console')
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)
        layout.setContentsMargins(14, 12, 14, 10)
        layout.setSpacing(9)
        top_bar = QFrame()
        top_bar.setObjectName('topBar')
        header = QHBoxLayout(top_bar)
        header.setContentsMargins(14, 8, 10, 8)
        header.addWidget(label('AGV 上位机', 'brand'))
        header.addStretch(1)
        layout.addWidget(top_bar)
        self.badges = {device: label(f'{device} · 等待 ROS', 'device') for device in DEVICES}
        for badge in self.badges.values():
            header.addWidget(badge)
        header.addSpacing(8)
        button('部分启动…', lambda: self.show_page('连接与日志'), header)
        self.start_all = button('一键启动全部', lambda: self.start_devices(DEVICES), header)
        self.start_all.setProperty('primary', True)
        self.alert = label(role='alert')
        self.alert.setWordWrap(True)
        self.alert.hide()
        layout.addWidget(self.alert)
        self.workspace = QSplitter(Qt.Vertical)
        self.workspace.setChildrenCollapsible(False)
        self.workspace.setHandleWidth(4)
        layout.addWidget(self.workspace, 1)
        content = QWidget()
        body = QHBoxLayout(content)
        body.setContentsMargins(0, 0, 0, 0)
        self.workspace.addWidget(content)
        self.nav = QListWidget()
        self.nav.setObjectName('pageList')
        self.nav.setIconSize(QSize(20, 20))
        self.nav.setFixedWidth(172)
        body.addWidget(self.nav)
        main = QVBoxLayout()
        main.setContentsMargins(7, 0, 0, 0)
        body.addLayout(main, 1)
        self.page_title = label(role='page-title')
        main.addWidget(self.page_title)
        self.pages = QStackedWidget()
        main.addWidget(self.pages, 1)
        self.build_overview(enable_rendering)
        self.build_arm()
        self.build_agv()
        self.build_camera()
        self.build_connections()
        self.build_calibration()
        self.navigation_page = NavigationPage(self.command)
        self.pages.addWidget(self.navigation_page)
        self.scan_page = ScanPlanningPage(
            self.command, self.launch_planner, self.open_planner_rviz,
            stop_backend=self.stop_scan_backend)
        self.pages.addWidget(self.scan_page)
        self.scan_task = ScanTask(self.processes, self.submit, self.write_log)
        self.workflow_page = WorkflowPage(
            self.start_scan_task, self.end_scan_task, self.task_nav_command,
            self.task_scan_command, self.open_planner_rviz, self.open_scan_history,
            config['task_navigation_profile'])
        self.pages.addWidget(self.workflow_page)
        self.build_logs()
        page_titles = ('总览', '机械臂', 'AGV', '相机', '连接与日志', '手眼标定', '导航', '路径规划', '到站扫描')
        self.page_by_title = {name: self.pages.widget(index) for index, name in enumerate(page_titles)}
        self.nav_items = {}
        for name in ('总览', '到站扫描', '导航', '路径规划', '机械臂', 'AGV', '相机', '手眼标定', '连接与日志'):
            item = QListWidgetItem(navigation_icon(name), name, self.nav)
            self.nav_items[name] = item
        apply_theme(self)
        self.nav.currentTextChanged.connect(self.set_page)
        self.show_page('总览')
        QApplication.instance().applicationStateChanged.connect(self.focus_changed)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(50)
        self.worker.start()

    def build_overview(self, enable_rendering):
        page = QWidget()
        layout = QHBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)
        model_panel, model_layout = panel()
        model_header = QHBoxLayout()
        model_header.addWidget(label('机器人模型', 'panel-title'), 1)
        button('打开 RViz', lambda: self.processes.start('RViz', launch_command('RViz', self.config)),
               model_header)
        model_layout.addLayout(model_header)
        self.model = RobotModel(enable_rendering)
        model_layout.addWidget(self.model, 1)
        layout.addWidget(model_panel, 3)
        summary = QVBoxLayout()
        layout.addLayout(summary, 2)
        camera_panel, camera_layout = panel('彩色相机')
        self.overview_image = ImageView('等待彩色图像')
        camera_layout.addWidget(self.overview_image, 1)
        summary.addWidget(camera_panel, 1)
        agv_panel, agv_layout = panel('AGV 实测速度')
        self.summary = label('等待速度反馈', 'readout')
        self.summary.setWordWrap(True)
        agv_layout.addWidget(self.summary)
        summary.addWidget(agv_panel)
        self.pages.addWidget(page)

    def build_arm(self):
        page = QWidget()
        columns = QHBoxLayout(page)
        columns.setContentsMargins(0, 0, 0, 0)
        controls, layout = panel('手动控制')
        columns.addWidget(controls, 2)
        feedback, feedback_layout = panel('实际反馈')
        feedback.setMinimumWidth(275)
        columns.addWidget(feedback, 1)
        actions = QHBoxLayout()
        layout.addLayout(actions)
        choice = QComboBox()
        choice.addItem('arm2')
        actions.addWidget(choice)
        self.arm_status = label('等待机械臂反馈', 'readout')
        self.arm_status.setWordWrap(True)
        feedback_layout.addWidget(self.arm_status)
        self.arm_enable = button('使能手动控制', lambda: self.command('arm_enable'), actions)
        self.arm_stop = button('停止并释放控制', lambda: self.command('arm_stop'), actions)
        self.arm_enable.setProperty('primary', True)
        self.arm_stop.setProperty('danger', True)
        actions.addStretch(1)
        self.arm_positions = label(role='readout')
        self.arm_positions.setWordWrap(True)
        feedback_layout.addWidget(label('关节角度', 'muted'))
        feedback_layout.addWidget(self.arm_positions)
        self.arm_tcp = QLabel()
        self.arm_tcp.setWordWrap(True)
        feedback_layout.addWidget(label('末端位姿', 'muted'))
        feedback_layout.addWidget(self.arm_tcp)
        feedback_layout.addStretch(1)
        tabs = QTabWidget()
        layout.addWidget(tabs)
        joint = QWidget()
        joint_form = QFormLayout(joint)
        joint_form.setContentsMargins(13, 12, 13, 12)
        self.joint_step = spinbox(0.01, 5, 0.5, '°')
        self.joint_speed = spinbox(1, 100, 5, '%')
        joint_form.addRow('关节步长', self.joint_step)
        joint_form.addRow('关节速度倍率', self.joint_speed)
        joint_axes, self.joint_buttons = self.axis_buttons(
            ('J1', 'J2', 'J3', 'J4', 'J5', 'J6'), self.jog)
        joint_form.addRow(joint_axes)
        tabs.addTab(joint, '关节点动')
        cart = QWidget()
        cart_form = QFormLayout(cart)
        cart_form.setContentsMargins(13, 12, 13, 12)
        self.frame = QComboBox()
        self.frame.addItems(['SDK 工件参考系', '工具坐标系'])
        self.linear_step = spinbox(0.01, 5, 0.5, 'mm')
        self.angular_step = spinbox(0.01, 2, 0.5, '°')
        self.linear_speed = spinbox(0.1, 300, 5, 'mm/s')
        self.angular_speed = spinbox(0.1, 90, 5, '°/s')
        for title, field in (('参考坐标系', self.frame), ('平移步长', self.linear_step),
                             ('旋转步长', self.angular_step), ('平移速度', self.linear_speed),
                             ('旋转速度', self.angular_speed)):
            cart_form.addRow(title, field)
        cart_axes, self.cart_buttons = self.axis_buttons(
            ('X', 'Y', 'Z', 'Rx', 'Ry', 'Rz'), self.cartesian)
        cart_form.addRow(cart_axes)
        tabs.addTab(cart, '笛卡尔点动')
        self.joint_targets = ArmTargets(False, self.command)
        self.cartesian_targets = ArmTargets(True, self.command)
        tabs.addTab(self.joint_targets, '关节目标')
        tabs.addTab(self.cartesian_targets, 'TCP 目标')
        layout.addStretch()
        self.pages.addWidget(page)

    def axis_buttons(self, labels, action):
        group = QWidget()
        grid = QGridLayout(group)
        buttons = []
        for index, label in enumerate(labels):
            grid.addWidget(QLabel(label), index // 3 * 2, index % 3 * 2, 1, 2, Qt.AlignCenter)
            for offset, direction in enumerate((-1, 1)):
                widget = QPushButton('−' if direction < 0 else '+')
                widget.setProperty('compact', True)
                widget.setAccessibleName(label + widget.text())
                widget.clicked.connect(lambda checked=False, a=index, d=direction: action(a, d))
                grid.addWidget(widget, index // 3 * 2 + 1, index % 3 * 2 + offset)
                buttons.append(widget)
        return group, buttons

    def build_agv(self):
        page = QWidget()
        columns = QHBoxLayout(page)
        columns.setContentsMargins(0, 0, 0, 0)
        motion, layout = panel('手动控制')
        columns.addWidget(motion, 2)
        feedback, feedback_layout = panel('车辆反馈')
        feedback.setMinimumWidth(275)
        columns.addWidget(feedback, 1)
        self.agv_status = label(role='readout')
        self.agv_status.setWordWrap(True)
        self.agv_feedback = QLabel()
        self.agv_feedback.setWordWrap(True)
        feedback_layout.addWidget(self.agv_status)
        feedback_layout.addWidget(self.agv_feedback)
        feedback_layout.addStretch(1)
        controls = QHBoxLayout()
        layout.addLayout(controls)
        self.agv_enable = button('使能手动控制', lambda: self.command('agv_enable'), controls)
        self.agv_stop = button('停止并释放控制', self.stop_agv, controls)
        self.agv_enable.setProperty('primary', True)
        self.agv_stop.setProperty('danger', True)
        controls.addStretch(1)
        group = QGroupBox('按住移动，松开停止')
        grid = QGridLayout(group)
        self.agv_linear = spinbox(0.01, 0.1, 0.03, 'm/s')
        self.agv_angular = spinbox(0.01, 0.15, 0.05, 'rad/s')
        grid.addWidget(QLabel('线速度'), 0, 0)
        grid.addWidget(self.agv_linear, 0, 1)
        grid.addWidget(QLabel('角速度'), 1, 0)
        grid.addWidget(self.agv_angular, 1, 1)
        self.agv_buttons = []
        for direction_label, direction, row, col in (
            ('前进', (1, 0, 0), 2, 1), ('后退', (-1, 0, 0), 4, 1),
            ('左移', (0, 1, 0), 3, 0), ('右移', (0, -1, 0), 3, 2),
            ('左转', (0, 0, 1), 4, 0), ('右转', (0, 0, -1), 4, 2),
        ):
            drive = QPushButton(direction_label)
            drive.pressed.connect(lambda vector=direction, widget=drive: self.drive(vector, widget))
            drive.released.connect(lambda widget=drive: self.release_drive(widget))
            grid.addWidget(drive, row, col)
            self.agv_buttons.append(drive)
        layout.addWidget(group)
        layout.addStretch()
        self.pages.addWidget(page)

    def build_camera(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        toolbar = QHBoxLayout()
        toolbar.addStretch(1)
        button('重新订阅相机', lambda: self.command('camera_resubscribe'), toolbar)
        layout.addLayout(toolbar)
        streams = QHBoxLayout()
        layout.addLayout(streams, 1)
        self.camera_stream_status = {}
        for key, title in (('color_view', '彩色图'), ('depth_view', '深度图')):
            group, column = panel(title)
            view = ImageView('等待' + title)
            setattr(self, key, view)
            column.addWidget(view, 1)
            status = label('等待发布者', 'hint')
            status.setWordWrap(True)
            self.camera_stream_status[key.split('_')[0]] = status
            column.addWidget(status)
            if key == 'depth_view':
                distance = label('移动鼠标查看像素深度', 'hint')
                view.sample.connect(lambda sample: distance.setText(sample or '移动鼠标查看像素深度'))
                column.addWidget(distance)
            streams.addWidget(group, 1)
        self.pages.addWidget(page)

    def build_connections(self):
        page = QWidget()
        columns = QHBoxLayout(page)
        columns.setContentsMargins(0, 0, 0, 0)
        settings, layout = panel('设备网络连接')
        columns.addWidget(settings, 1)
        form = QFormLayout()
        form.setFieldGrowthPolicy(QFormLayout.AllNonFixedFieldsGrow)
        form.setRowWrapPolicy(QFormLayout.WrapLongRows)
        layout.addLayout(form)
        self.fields = {}
        self.start_buttons = {}
        self.connection_states = {}
        self.connection_settings = QSettings('AGV', 'OperatorUI')
        saved_ips = self.connection_settings.value('connections/defaults', {}, type=dict)
        network_devices = {'arm_ip': '机械臂', 'agv_ip': 'AGV'}
        placeholders = {'arm_ip': '例如 192.168.1.10', 'agv_ip': '例如 192.168.1.20',
                        'arm_local_ip': 'auto 或本机网卡 IPv4'}
        for key, title in (
            ('arm_ip', '机械臂 IP'), ('arm_local_ip', '本机网卡 IP'),
            ('agv_ip', 'AGV IP'), ('agv_odometry_params', 'AGV 里程计配置'),
            ('agv_lidar_mounts', '双雷达安装配置'), ('agv_manual_profile', 'AGV 手动守卫配置'),
        ):
            field = QLineEdit(saved_ips.get(key, self.config[key]) if key in network_devices else self.config[key])
            field.setPlaceholderText(placeholders.get(key, ''))
            self.fields[key] = field
            if device := network_devices.get(key):
                row = QHBoxLayout()
                row.addWidget(field, 1)
                connect = button(f'连接{device}', lambda checked=False, name=device: self.start_device(name), row)
                connect.setEnabled(False)
                self.start_buttons[device] = connect
                field.returnPressed.connect(connect.click)
                if device == '机械臂':
                    self.disconnect_arm = button('断开机械臂', self.disconnect_manual_arm, row)
                    self.disconnect_arm.setEnabled(False)
                form.addRow(title, row)
                state = label('未连接', 'hint')
                state.setWordWrap(True)
                self.connection_states[device] = state
                form.addRow('', state)
            else:
                form.addRow(title, field)
        self.save_connection_ips = button('保存为默认地址', self.save_default_ips, layout)
        self.default_ips_status = label(role='hint')
        self.default_ips_status.setWordWrap(True)
        layout.addWidget(self.default_ips_status)
        layout.addStretch(1)
        startup, startup_layout = panel('设备启动')
        columns.addWidget(startup, 1)
        self.device_selection = {}
        for device in DEVICES:
            row = QHBoxLayout()
            selection = QCheckBox(device)
            selection.toggled.connect(self.update_selection)
            self.device_selection[device] = selection
            row.addWidget(selection)
            if device == '相机':
                self.start_buttons[device] = button('启动相机', lambda: self.start_device('相机'), row)
                self.connection_states[device] = QLabel()
                row.addWidget(self.connection_states[device], 1)
            else:
                row.addStretch(1)
            startup_layout.addLayout(row)
        self.start_selected = button('启动所选', self.start_selected_devices, startup_layout)
        self.start_selected.setProperty('primary', True)
        self.start_selected.setEnabled(False)
        startup_layout.addStretch(1)
        self.pages.addWidget(page)

    def save_default_ips(self):
        try:
            addresses = {'arm_ip': ipv4_address(self.fields['arm_ip'].text(), '机械臂'),
                         'agv_ip': ipv4_address(self.fields['agv_ip'].text(), 'AGV')}
        except ValueError as error:
            self.default_ips_status.setText(str(error))
            return
        self.connection_settings.setValue('connections/defaults', addresses)
        self.connection_settings.sync()
        saved = self.connection_settings.status() == QSettings.NoError
        self.default_ips_status.setText('已保存，下次打开会自动填入' if saved else '默认地址保存失败')

    def build_calibration(self):
        self.calibration = CalibrationWindow(embedded=True, use_sim_time=self.config['use_sim_time'])
        self.calibration.setWindowFlags(Qt.Widget)
        self.calibration.log_message.connect(lambda message: self.write_log('[手眼标定] ' + message))
        for field, config_key in (('image_topic', 'color_topic'),
                                  ('arm_service_prefix', 'arm_service_prefix'),
                                  ('arm_feedback_topic', 'arm_feedback_topic')):
            self.calibration.fields[field].setText(self.config[config_key])
        self.calibration_scroll = QScrollArea()
        self.calibration_scroll.setWidgetResizable(True)
        self.calibration_scroll.setWidget(self.calibration)
        self.pages.addWidget(self.calibration_scroll)

    def build_logs(self):
        log_panel, layout = panel()
        layout.setContentsMargins(9, 5, 9, 7)
        header = QHBoxLayout()
        header.addWidget(label('运行日志', 'panel-title'))
        header.addStretch(1)
        self.log_toggle = button('折叠', self.toggle_logs, header)
        self.log_toggle.setProperty('compact', True)
        layout.addLayout(header)
        self.logs = QPlainTextEdit()
        self.logs.setObjectName('operatorLog')
        self.logs.setReadOnly(True)
        self.logs.setMaximumBlockCount(1500)
        self.logs.setMinimumHeight(37)
        self.logs.setPlaceholderText('等待设备与操作日志')
        layout.addWidget(self.logs, 1)
        self.workspace.addWidget(log_panel)
        self.workspace.setStretchFactor(0, 1)
        self.workspace.setStretchFactor(1, 0)
        self.workspace.setSizes([650, 150])

    def toggle_logs(self):
        if self.logs.isHidden():
            self.logs.show()
            self.workspace.setSizes(self.expanded_log_sizes)
            self.log_toggle.setText('折叠')
        else:
            self.expanded_log_sizes = self.workspace.sizes()
            self.logs.hide()
            self.workspace.setSizes([sum(self.expanded_log_sizes), 0])
            self.log_toggle.setText('展开')

    def write_log(self, message):
        message = message.rstrip()
        if not message:
            return
        scrollbar = self.logs.verticalScrollBar()
        follow_latest = scrollbar.value() == scrollbar.maximum()
        self.logs.appendPlainText(f'{datetime.now():%H:%M:%S}  {message}')
        if follow_latest:
            scrollbar.setValue(scrollbar.maximum())

    def log_status(self, source, message):
        if message and self.logged_status.get(source) != message:
            self.write_log(f'[{source}] {message}')
        self.logged_status[source] = message

    def update_selection(self):
        self.start_selected.setEnabled(bool(self.snap.get('ready')) and any(
            checkbox.isChecked() for checkbox in self.device_selection.values()))

    def start_selected_devices(self):
        self.start_devices(device for device, checkbox in self.device_selection.items()
                           if checkbox.isChecked())

    def start_devices(self, devices):
        for device in devices:
            self.start_device(device)

    def launch_planner(self):
        if self.scan_task.active:
            return
        if self.snap.get('planner_running'):
            self.scan_page.info.setText('已有路径规划节点。请使用 operator_mode:=true 的启动入口。')
            return
        command = ['ros2', 'launch', 'pathplanner', 'ros2_pathplanner_launch.py',
                   'operator_mode:=true', 'preview_rviz:=false',
                   'operator_shared_arm:=' + str(not self.config['use_sim_time']).lower(),
                   'operator_record_directory:=' + str(Path(self.config['scan_history_directory']).expanduser()),
                   'color_topic:=' + self.config['color_topic'],
                   'depth_topic:=' + self.config['depth_topic'],
                   'use_sim_time:=' + str(self.config['use_sim_time']).lower()]
        if self.config['planner_model_path']:
            command.append('model_path:=' + self.config['planner_model_path'])
        self.processes.start('路径规划', command)

    def open_planner_rviz(self):
        share = Path(get_package_share_directory('handeye_calibration'))
        command = ['rviz2', '-d', str(share / 'rviz/pathplanner_debug.rviz')]
        if self.config['use_sim_time']:
            command.extend(['--ros-args', '-p', 'use_sim_time:=true'])
        self.processes.start('轨迹 RViz', command)

    def stop_scan_backend(self):
        if (self.scan_motion() or self.scan_task.active or self.scan_page.waiting
                or self.snap.get('scan_planning', {}).get('pending')):
            return
        self.submit('scan_command', 'reset')
        self.scan_page.reset_points()
        self.processes.stop('路径规划')

    def can_disconnect_manual_arm(self):
        return ('机械臂' in self.processes.running and '机械臂' not in self.retry
                and not self.scan_task.active and not self.calibration_live()
                and not self.scan_motion() and not self.scan_page.waiting
                and self.snap.get('arm_handoff', False))

    def disconnect_manual_arm(self):
        if self.can_disconnect_manual_arm():
            self.processes.stop('机械臂')

    def start_device(self, device):
        if not self.snap.get('ready') or self.snap['ready'][device]:
            return
        if self.scan_task.active:
            self.write_log(f'[{device}] 请在到站扫描任务结束后单独启动设备')
            return
        if device != '相机' and self.scan_motion():
            self.write_log(f'[{device}] 正在执行机械臂批量轨迹')
            return
        if device == '机械臂' and self.snap['navigation']:
            self.write_log('[机械臂] 导航执行链正在运行，结束导航后再启动机械臂')
            return
        if device in self.processes.running:
            if self.status(device)[0] in {'故障', '数据过期'}:
                self.retry.add(device)
                self.processes.stop(device)
            return
        if self.snap['present'][device]:
            self.write_log(f'[{device}] 已发现外部节点，等待其反馈')
            return
        config = dict(self.config, **{key: field.text().strip() for key, field in self.fields.items()})
        try:
            command = launch_command(device, config)
        except ValueError as error:
            self.processes.errors[device] = str(error)
            self.write_log(f'[{device}] {error}')
            return
        self.processes.start(device, command)
        if device in {'机械臂', 'AGV'}:
            key = 'arm_ip' if device == '机械臂' else 'agv_ip'
            self.connection_targets[device] = config[key]
            self.write_log(f'[{device}] 正在连接 {config[key]}')
        self.seen_ready.discard(device)

    def start_scan_task(self, profile):
        if self.calibration_live() or self.scan_motion():
            self.scan_task.message = '请先结束实时标定或当前扫描'
            return
        agv_field = self.fields['agv_ip']
        self.scan_task.start(profile, self.snap, self.config, self.fields['arm_ip'].text().strip(),
                             self.fields['arm_local_ip'].text().strip(), agv_field.text().strip(),
                             prefer_entered_agv_ip=agv_field.isModified())
        if self.scan_task.phase == 'starting_odometry':
            self.submit('scan_command', 'reset')

    def end_scan_task(self):
        if self.workflow_page.scan.waiting:
            self.scan_task.message = '请等待本次扫描操作确认后再结束任务'
            return
        self.scan_task.end(self.snap)

    def task_nav_command(self, name, *args):
        if self.scan_task.phase == 'navigation' and (name != 'navigation_select' or args[-1]):
            self.submit(name, *args)

    def task_scan_command(self, name, *args):
        if self.scan_task.phase == 'scan':
            self.submit(name, *args)

    def open_scan_history(self):
        HistoryDialog(self.config['scan_history_directory'], self).exec_()

    def submit(self, name, *args):
        self.worker.commands.put((name, args))

    def command(self, name, *args):
        if self.scan_task.active and name in {'navigation_select', 'navigation_enable', 'navigation_cancel',
                                               'scan_command', 'arm_enable', 'jog', 'cartesian', 'arm_target', 'agv_enable'}:
            self.write_log('[到站扫描] 请在任务页操作')
            return
        self.submit(name, *args)

    def jog(self, axis, direction):
        self.command('jog', axis, math.radians(self.joint_step.value()) * direction,
                     self.joint_speed.value() / 100)

    def cartesian(self, axis, direction):
        delta = self.linear_step.value() / 1000 if axis < 3 else math.radians(self.angular_step.value())
        self.command('cartesian', axis, self.frame.currentIndex(), delta * direction,
                     self.linear_speed.value() / 1000, math.radians(self.angular_speed.value()))

    def drive(self, direction, widget):
        if self.drive_button is not None or not self.snap.get('agv_owned'):
            return
        self.drive_button = widget
        x, y, yaw = direction
        self.agv_velocity = (x * self.agv_linear.value(), y * self.agv_linear.value(),
                             yaw * self.agv_angular.value())
        self.worker.update_input(self.agv_velocity)

    def release_drive(self, widget):
        if self.drive_button is widget:
            self.drive_button = None
            self.agv_velocity = (0., 0., 0.)
            self.worker.update_input(self.agv_velocity)

    def stop_agv(self):
        self.release_drive(self.drive_button)
        self.command('agv_stop')

    def show_page(self, name):
        self.nav.setCurrentItem(self.nav_items[name])

    def set_page(self, name):
        if name not in self.page_by_title:
            return
        self.pages.setCurrentWidget(self.page_by_title[name])
        self.page_title.setText(name)
        self.page_title.setVisible(name != '手眼标定')
        self.sync_calibration_route()
        if name != 'AGV':
            self.stop_agv()

    def focus_changed(self, state):
        self.sync_calibration_route()
        if state != Qt.ApplicationActive:
            self.command('arm_stop')
            self.stop_agv()

    def calibration_live(self):
        worker = self.calibration.worker
        return worker is not None and worker.session_path is None

    def scan_motion(self):
        return self.snap.get('scan_planning', {}).get('state') in MOTION

    def sync_calibration_route(self):
        page = self.pages.currentWidget()
        active = (self.closing_at is None and not self.snap.get('fatal') and not self.scan_motion() and
                  not self.scan_task.active and
                  QApplication.applicationState() == Qt.ApplicationActive)
        arm_route = active and page is self.page_by_title['机械臂'] and not self.calibration_live()
        if arm_route != self.arm_route:
            self.arm_route = arm_route
            self.command('arm_route', arm_route)
        self.calibration.set_motion_available(bool(active and page is self.calibration_scroll
                                                  and self.snap.get('arm_handoff')))

    def status(self, key):
        ready = self.snap.get('ready', {}).get(key)
        if ready:
            return '就绪', ''
        if error := self.processes.errors.get(key):
            return '故障', error
        if key in self.seen_ready:
            return '数据过期', '等待新反馈'
        started = self.processes.started.get(key)
        if started is not None and time.monotonic() - started >= self.config['startup_timeout']:
            return '故障', '启动超时，尚未收到有效反馈'
        if started is not None or self.snap.get('present', {}).get(key):
            return '启动中', '等待设备反馈'
        return '未连接', ''

    def refresh(self):
        if self.closing_at is not None:
            self.finish_close()
            return
        self.worker.update_input(self.agv_velocity)
        self.snap = self.worker.latest_snapshot()
        self.sync_calibration_route()
        if not self.snap:
            return
        if fatal := self.snap.get('fatal'):
            self.log_status('ROS', '工作线程已停止：' + fatal)
            self.alert.setText('ROS 工作线程已停止：' + fatal)
            self.alert.show()
            self.start_all.setEnabled(False)
            self.update_selection()
            self.navigation_page.refresh({'reason': 'ROS 工作线程已停止'})
            self.scan_page.refresh({'message': 'ROS 工作线程已停止'}, None)
            self.scan_page.stop_backend.setEnabled(False)
            self.disconnect_arm.setEnabled(False)
            for widget in (*self.start_buttons.values(), self.arm_enable, self.agv_enable,
                           *self.joint_buttons, *self.cart_buttons, *self.agv_buttons):
                widget.setEnabled(False)
            return
        self.update_selection()
        for key, error in self.snap['errors'].items():
            if self.last_errors.get(key) != error:
                self.write_log(f'[{key}] {error}')
        self.last_errors = self.snap['errors']
        self.seen_ready.update(key for key, ready in self.snap['ready'].items() if ready)
        alerts = []
        tones = {'就绪': 'ready', '未连接': 'idle', '启动中': 'waiting',
                 '数据过期': 'waiting', '故障': 'fault'}
        for device in DEVICES:
            if device in self.retry and device not in self.processes.running and not self.snap['present'][device]:
                self.retry.remove(device)
                self.start_device(device)
            state, detail = self.status(device)
            if state != '未连接' or self.logged_status.get(device):
                self.log_status(device, f'{state} · {detail}' if detail else state)
            self.badges[device].setText(device + ' · ' + state)
            tone(self.badges[device], tones[state])
            address = self.connection_targets.get(device) if device in self.processes.running else None
            self.connection_states[device].setText(' · '.join(value for value in (state, address, detail) if value))
            self.start_buttons[device].setEnabled(state not in {'就绪', '启动中'} and device not in self.retry)
            if state in {'故障', '数据过期'}:
                alerts.append(device + state)
        recent_faults = (key for key in ('机械臂', 'AGV', 'AGV 守卫', '操作', 'color', 'depth')
                         if key in self.last_errors)
        self.alert.setText('  ·  '.join(alerts + [self.last_errors[key] for key in recent_faults]))
        self.alert.setVisible(bool(self.alert.text()))
        self.alert.setToolTip(self.alert.text())
        self.update_motion()
        navigation = self.snap['navigation_ui']
        planning = self.snap['scan_planning']
        self.scan_task.update(self.snap)
        self.workflow_page.refresh(self.scan_task, self.snap)
        self.log_status('导航', navigation.get('detail') or '')
        self.log_status('路径规划任务', planning.get('message') or '')
        self.navigation_page.refresh(navigation)
        self.summary.setText(self.agv_feedback.text())
        images = self.snap['images']
        self.scan_page.refresh(planning, images.get('color'))
        self.scan_page.stop_backend.setEnabled(
            '路径规划' in self.processes.running and not self.scan_task.active
            and not planning.get('pending') and not self.scan_motion())
        self.disconnect_arm.setEnabled(self.can_disconnect_manual_arm())
        self.overview_image.display(images.get('color'))
        self.color_view.display(images.get('color'))
        self.depth_view.display(images.get('depth'))
        for key, stream in self.snap['camera_streams'].items():
            age = stream['age']
            if stream['error']:
                status = '解码失败 · ' + stream['error']
            elif not stream['publisher']:
                status = '等待发布者'
            elif age is None:
                status = '等待新帧'
            else:
                state = '实时' if images.get(key) is not None else '数据过期'
                status = f'{state} · 最新帧 {age:.2f} 秒前'
            if stream['retries']:
                status += f" · 重订阅 {stream['retries']} 次"
            self.camera_stream_status[key].setText(status)
        self.model.update_model(self.snap['description'], self.snap['model'])

    def update_motion(self):
        arm = self.snap['arm']
        self.arm_status.setText('手眼标定实时会话正在运行，请在标定页控制机械臂。' if self.calibration_live()
                               else arm['message'])
        self.arm_positions.setText('\n'.join(f'J{i + 1}     {value:.2f}°'
                                             for i, value in enumerate(arm['positions_deg'] or []))
                                   or '等待关节反馈')
        self.arm_tcp.setText(arm['sdk_pose_text'])
        self.arm_enable.setEnabled(self.arm_route and arm['services_ready'] and arm['exclusive'] and arm['stationary']
                                   and not arm['enabled'] and not arm['owned'])
        self.arm_stop.setEnabled(arm['enabled'] or arm['owned'] or arm['busy'])
        can_jog = self.arm_route and arm['enabled'] and arm['owned'] and arm['stationary'] and arm['exclusive']
        for widget in self.joint_buttons:
            widget.setEnabled(can_jog)
        for widget in self.cart_buttons:
            widget.setEnabled(can_jog and arm['cartesian_ready'])
        self.joint_targets.update_arm(arm, can_jog)
        self.cartesian_targets.update_arm(arm, can_jog)
        current = self.snap['odom']
        self.agv_feedback.setText(
            '速度  vx {:.3f} m/s  vy {:.3f} m/s  ω {:.3f} rad/s'.format(*current)
            if current is not None else '等待 AGV 速度反馈')
        state = '导航' if self.snap['navigation'] else '手动已使能' if self.snap['agv_owned'] else (
            '申请手动控制中' if self.snap['agv_pending'] else
            '手动未使能' if self.snap['agv_available'] else '只读监控')
        guard = self.snap['guard_state']
        self.agv_status.setText('AGV 模式 · ' + state + ('  ·  ' + guard if guard else ''))
        self.agv_enable.setEnabled(self.snap['agv_available'] and current is not None
                                   and not self.snap['agv_owned'] and not self.snap['agv_pending'])
        self.agv_stop.setEnabled(self.snap['agv_owned'] or self.snap['agv_pending'])
        for widget in self.agv_buttons:
            widget.setEnabled(self.snap['agv_owned'] and not self.snap['navigation'])
        if not self.snap['agv_owned']:
            self.release_drive(self.drive_button)

    def closeEvent(self, event):
        if self.close_complete:
            event.accept()
            return
        event.ignore()
        if (self.scan_motion() or self.scan_page.waiting
                or (self.scan_task.active and self.workflow_page.scan.waiting)):
            self.write_log('[路径规划] 请等待当前规划操作或机械臂执行结果后再退出上位机')
            return
        if self.closing_at is None:
            self.closing_at = time.monotonic()
            self.centralWidget().setEnabled(False)
            self.sync_calibration_route()
            self.calibration.stop_session()
            self.worker.requestInterruption()

    def finish_close(self):
        if self.calibration.worker is not None:
            if time.monotonic() - self.closing_at > 3:
                self.calibration.worker.requestInterruption()
            return
        if self.worker.isRunning():
            return
        if not getattr(self, 'stopping_launches', False):
            self.stopping_launches = True
            for name in tuple(self.processes.running):
                self.processes.stop(name)
        if self.processes.running:
            return
        self.close_complete = True
        self.timer.stop()
        self.model.finalize()
        self.close()


def load_config(path):
    share = Path(get_package_share_directory('agv_operator_ui'))
    config = yaml.safe_load((share / 'config/operator.yaml').read_text(encoding='utf-8'))
    if path:
        overrides = yaml.safe_load(Path(path).expanduser().read_text(encoding='utf-8'))
        if not isinstance(overrides, dict) or overrides.keys() - config.keys():
            raise ValueError('上位机配置包含未知字段或不是 YAML 映射')
        config.update(overrides)
    for key, value in config.items():
        if key in {'feedback_timeout', 'startup_timeout', 'depth_16u_to_mm', 'depth_display_max_mm'}:
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError(key + ' 必须为正数')
        elif not isinstance(value, str):
            raise ValueError(key + ' 必须为字符串')
    return config


def main(args=None):
    arguments = sys.argv if args is None else ['operator_ui', *args]
    parser = argparse.ArgumentParser()
    parser.add_argument('--config')
    parser.add_argument('--use-sim-time', action='store_true')
    options = parser.parse_args(remove_ros_args(args=arguments)[1:])
    config = load_config(options.config)
    config['use_sim_time'] = options.use_sim_time
    app = QApplication(arguments[:1])
    app.setStyle('Fusion')
    rclpy.init(args=arguments, signal_handler_options=SignalHandlerOptions.NO)
    try:
        headless = os.environ.get('QT_QPA_PLATFORM') in {'offscreen', 'minimal'}
        window = OperatorWindow(config, enable_rendering=not headless)
        for signum in (signal.SIGINT, signal.SIGTERM):
            signal.signal(signum, lambda *_: window.close())
        window.show()
        return app.exec_()
    finally:
        rclpy.try_shutdown()
