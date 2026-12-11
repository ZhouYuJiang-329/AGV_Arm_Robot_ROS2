"""Sequential navigation/scan handoff using only processes owned by the console."""
from datetime import datetime, timezone
import json
import os
from pathlib import Path
from tempfile import mkdtemp
import time

from PyQt5.QtCore import Qt, QUrl
from PyQt5.QtGui import QDesktopServices, QPixmap
from PyQt5.QtWidgets import (
    QDialog, QFileDialog, QHBoxLayout, QLabel, QLineEdit, QListWidget, QListWidgetItem, QPlainTextEdit,
    QPushButton, QScrollArea, QStackedWidget, QVBoxLayout, QWidget,
)
import yaml

from .navigation_view import NavigationPage
from .processes import ipv4_address
from .scan_planning import MOTION, ScanPlanningPage

ODOMETRY = '任务里程计'
NAVIGATION = '任务导航'
SCANNER = '任务扫描'
CONFLICTS = {'seer_odometry', 'navigation_guard', 'bt_navigator', 'controller_server',
             'operator_manual_agv_gate', 'robot_move', 'robot_move_node', 'universal_robot_driver',
             'robot_state_publisher', 'controller_manager', 'agv_hardware_topic_node',
             'pathplanner_ros2_node', 'map_server', 'lidar_node', 'seer_localization'}
NAV_GRAPH = {'navigation_guard', 'agv_navigation_execution_gate', 'bt_navigator',
             'controller_server', 'map_server', 'seer_localization', 'lidar_node'}
PROFILE_FILES = ('map', 'params_file', 'commissioning_file', 'guard_params', 'lidar_params',
                 'odom_params', 'localization_params', 'lidar_mounts_file')


def launch_commands(filename, agv_ip='', *, prefer_entered_agv_ip=True):
    source = Path(filename).expanduser().resolve()
    data = yaml.safe_load(source.read_text(encoding='utf-8'))
    if not isinstance(data, dict) or set(data) - {'connection'} != set(PROFILE_FILES):
        raise ValueError('现场 YAML 需要 ' + '、'.join(PROFILE_FILES))
    configured = data.get('connection', '')
    address = (agv_ip or configured) if prefer_entered_agv_ip else (configured or agv_ip)
    if not isinstance(address, str):
        raise ValueError('现场 YAML 的 connection 需要 IPv4 地址')
    data['connection'] = ipv4_address(address, 'AGV')
    for key in PROFILE_FILES:
        value = data[key]
        if not isinstance(value, str) or not value.strip():
            raise ValueError(key + ' 需要文件路径')
        path = (source.parent / Path(value).expanduser()).resolve()
        if not path.is_file():
            raise ValueError(f'{key} 文件不存在：{path}')
        data[key] = str(path)
    odometry = ['ros2', 'launch', 'robot_move', 'seer_odometry.launch.py',
                'connection:=' + data['connection'], 'params_file:=' + data['odom_params']]
    navigation = ['ros2', 'launch', 'agv_bringup', 'agv_navigation_real.launch.py',
                  'mode:=execute', 'rviz:=false', 'reuse_odometry:=true', 'reuse_lidar:=false',
                  'reuse_localization:=false', 'reuse_description:=false',
                  'domain_id:=' + os.environ.get('ROS_DOMAIN_ID', '0'),
                  *(f'{key}:={value}' for key, value in data.items())]
    return odometry, navigation, data['map']


def save_manifest(directory, data):
    temporary = directory / 'task.tmp'
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    temporary.replace(directory / 'task.json')


class ScanTask:
    def __init__(self, processes, submit, log):
        self.processes, self.submit, self.log = processes, submit, log
        self.phase = 'idle'
        self.message = '填写现场导航配置，再启动任务。'
        self.directory = None
        self.meta = {}
        self.armed = False
        self.handoff_requested = False
        self.final_state = ''

    @property
    def active(self):
        return self.phase != 'idle'

    def change(self, phase, message):
        self.phase, self.message = phase, message
        self.log('[到站扫描] ' + message)
        if self.directory:
            self.meta.update(state=phase, message=message)
            try:
                save_manifest(self.directory, self.meta)
            except OSError as error:
                self.log(f'[到站扫描] 写入任务记录失败：{error}')

    def start(self, profile, snapshot, config, arm_ip, local_ip, agv_ip='', *,
              prefer_entered_agv_ip=True):
        if self.active:
            return
        try:
            if config['use_sim_time']:
                raise ValueError('到站扫描使用真车现场配置，请用实机时间启动上位机')
            if not snapshot.get('task_graph'):
                raise ValueError('请等待 ROS 图就绪')
            if occupied := CONFLICTS.intersection(snapshot['task_graph']):
                raise ValueError('请先结束已有链路：' + '、'.join(sorted(occupied)))
            arm_ip = ipv4_address(arm_ip, '机械臂')
            local_ip = ipv4_address(local_ip, '本机网卡', allow_auto=True)
            self.odometry, self.navigation, map_file = launch_commands(
                profile, agv_ip, prefer_entered_agv_ip=prefer_entered_agv_ip)
            root = Path(config['scan_history_directory']).expanduser().resolve()
            root.mkdir(parents=True, exist_ok=True)
            directory = Path(mkdtemp(prefix='task-' + datetime.now().strftime('%Y%m%d-%H%M%S-'),
                                     dir=root))
            meta = {'created_at': datetime.now(timezone.utc).isoformat(),
                    'map': map_file, 'state': 'starting_odometry'}
            save_manifest(directory, meta)
        except (ValueError, OSError, yaml.YAMLError) as error:
            self.message = str(error)
            self.log('[到站扫描] ' + self.message)
            return
        self.directory, self.meta = directory, meta
        self.scan_command = [
            'ros2', 'launch', 'handeye_calibration', 'arm2_pathplanner_debug.launch.py',
            'operator_mode:=true', 'execute_paths:=true', 'require_stationary:=true', 'rviz:=false',
            'robot_ip:=' + arm_ip, 'local_ip:=' + (local_ip or 'auto'),
            'record_directory:=' + str(self.directory),
            'color_topic:=' + config['color_topic'], 'depth_topic:=' + config['depth_topic'],
        ]
        self.finish_sequence = snapshot['navigation_ui']['finish_sequence']
        self.armed = self.handoff_requested = False
        self.final_state = ''
        self.timeout = config['startup_timeout']
        self.processes.start(ODOMETRY, self.odometry)
        self.change('starting_odometry', '正在启动独立底盘里程计')

    def failed(self, process):
        if error := self.processes.errors.get(process):
            return error
        started = self.processes.started.get(process)
        if started is not None and time.monotonic() - started > self.timeout:
            return '启动超时'
        return ''

    def update(self, snapshot):
        if not self.active:
            return
        graph = snapshot.get('task_graph', set())
        nav = snapshot.get('navigation_ui', {})
        scan = snapshot.get('scan_planning', {})
        if self.phase == 'starting_odometry':
            if 'seer_odometry' in graph and snapshot.get('odom') is not None:
                self.processes.start(NAVIGATION, self.navigation)
                self.change('navigation', '等待真车导航就绪，随后在地图点选目标')
            elif error := self.failed(ODOMETRY):
                self.change('fault', '里程计：' + error)
        elif self.phase == 'navigation':
            if nav.get('navigating') and nav.get('goal') and self.meta.get('goal') != nav['goal']:
                self.meta['goal'] = nav['goal']
                self.change('navigation', '已提交扫描工位导航目标')
            if self.armed and nav.get('finish_sequence', 0) > self.finish_sequence:
                self.finish_sequence = nav['finish_sequence']
                if nav.get('outcome') == 'arrived':
                    self.meta['goal'] = nav.get('goal')
                    self.change('waiting_stop', '已到达，等待底盘停稳确认')
                else:
                    self.message = nav.get('detail') or '导航结束，请重新点选目标'
            elif not self.armed and not nav.get('reason'):
                self.submit('navigation_enable', True)
                self.armed = True
            elif not self.armed and (error := self.failed(NAVIGATION)):
                self.change('fault', '导航：' + error)
            elif self.armed and not nav.get('execute') and not nav.get('busy'):
                self.armed = False
        elif self.phase == 'waiting_stop':
            if not self.handoff_requested and snapshot.get('task_stopped'):
                self.submit('task_park', self.finish_sequence)
                self.handoff_requested = True
            elif self.handoff_requested:
                if snapshot.get('task_parked') == self.finish_sequence and snapshot.get('task_stopped'):
                    self.processes.stop(NAVIGATION)
                    self.change('handoff', '底盘已停稳，等待导航执行链退出')
                elif not snapshot.get('task_stopped'):
                    self.handoff_requested = False
            if NAVIGATION not in self.processes.running and self.phase == 'waiting_stop':
                self.change('fault', '导航进程退出，未收到有效的停稳交接')
        elif self.phase == 'handoff':
            if NAVIGATION not in self.processes.running and not graph.intersection(
                    NAV_GRAPH | {'robot_state_publisher', 'controller_manager', 'agv_hardware_topic_node',
                                 'pathplanner_ros2_node'}):
                camera_running = snapshot.get('present', {}).get('相机', False)
                self.processes.start(SCANNER, [*self.scan_command,
                                              f'start_camera:={str(not camera_running).lower()}'])
                self.change('starting_scan', '正在启动机械臂扫描链路')
        elif self.phase == 'starting_scan':
            if scan.get('ready') and snapshot.get('ready', {}).get('机械臂') and snapshot.get('ready', {}).get('相机'):
                self.change('scan', '扫描就绪，冻结 RGB-D、选点并检查路径')
            elif error := self.failed(SCANNER):
                self.change('fault', '扫描链路：' + error)
        elif self.phase == 'scan':
            if scan.get('state') == 'completed':
                self.final_state = 'completed'
                self.change('complete', '机械臂轨迹已完成，可查看记录或结束任务')
            elif SCANNER not in self.processes.running:
                self.change('fault', '扫描进程已退出，请在记录中核对执行状态')
        elif self.phase == 'ending' and not any(
                process in self.processes.running for process in (SCANNER, NAVIGATION, ODOMETRY)):
            self.change(self.final_state or 'ended', '任务已结束，记录已保留')
            self.phase = 'idle'
            self.directory = None

    def end(self, snapshot):
        if not self.active or self.phase == 'ending':
            return
        if snapshot.get('scan_planning', {}).get('state') in MOTION:
            self.message = '机械臂执行中，请等待驱动结果'
            return
        if snapshot.get('navigation_ui', {}).get('busy'):
            self.submit('navigation_cancel')
            self.message = '正在取消导航，收到取消结果后可结束任务'
            return
        self.submit('navigation_enable', False)
        self.submit('scan_command', 'reset')
        for process in (SCANNER, NAVIGATION, ODOMETRY):
            self.processes.stop(process)
        self.change('ending', '正在结束本次任务启动的进程')


class WorkflowPage(QWidget):
    def __init__(self, start, end, nav_submit, scan_submit, rviz, history, profile):
        super().__init__()
        layout = QVBoxLayout(self)
        toolbar = QHBoxLayout()
        toolbar.addWidget(QLabel('现场配置'))
        self.profile = QLineEdit(profile)
        self.profile.setPlaceholderText('选择真车导航现场 YAML')
        toolbar.addWidget(self.profile, 1)
        browse = QPushButton('选择…')
        browse.clicked.connect(self.browse)
        toolbar.addWidget(browse)
        self.start = QPushButton('启动任务')
        self.start.setProperty('primary', True)
        self.start.clicked.connect(lambda: start(self.profile.text().strip()))
        toolbar.addWidget(self.start)
        self.end = QPushButton('结束任务')
        self.end.clicked.connect(end)
        toolbar.addWidget(self.end)
        history_button = QPushButton('任务记录')
        history_button.clicked.connect(history)
        toolbar.addWidget(history_button)
        layout.addLayout(toolbar)
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.status.setProperty('role', 'readout')
        layout.addWidget(self.status)
        self.steps = QStackedWidget()
        self.map = NavigationPage(nav_submit)
        self.map.arm.hide()
        self.scan = ScanPlanningPage(scan_submit, lambda: None, rviz)
        self.scan.start.hide()
        self.steps.addWidget(self.map)
        self.steps.addWidget(self.scan)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(self.steps)
        layout.addWidget(scroll, 1)

    def browse(self):
        filename, _ = QFileDialog.getOpenFileName(self, '选择导航现场配置', self.profile.text(),
                                                   'YAML (*.yaml *.yml)')
        if filename:
            self.profile.setText(filename)

    def refresh(self, task, snapshot):
        navigation = snapshot.get('navigation_ui', {})
        message = task.message
        if task.phase == 'navigation' and navigation.get('execute'):
            message = 'AGV 正在前往扫描工位' if navigation.get('busy') else '单击地图设定扫描工位'
        self.status.setText(message)
        self.start.setEnabled(not task.active)
        self.end.setEnabled(task.active and task.phase != 'ending')
        self.profile.setReadOnly(task.active)
        if task.phase in {'starting_scan', 'scan', 'complete'}:
            self.steps.setCurrentWidget(self.scan)
            self.scan.setEnabled(task.phase == 'scan')
            self.scan.refresh(snapshot.get('scan_planning', {}), snapshot.get('images', {}).get('color'))
        else:
            self.steps.setCurrentWidget(self.map)
            if task.phase == 'navigation':
                self.map.refresh(dict(navigation, preview_ready=False))
            elif task.phase in {'waiting_stop', 'handoff'}:
                self.map.refresh(dict(navigation, execute=False, preview_ready=False))
            else:
                self.map.refresh({})


class HistoryDialog(QDialog):
    def __init__(self, root, parent=None):
        super().__init__(parent)
        self.root = Path(root).expanduser().resolve()
        self.setWindowTitle('扫描任务记录')
        self.resize(820, 520)
        layout = QHBoxLayout(self)
        self.items = QListWidget()
        self.items.setMinimumWidth(245)
        layout.addWidget(self.items)
        right = QVBoxLayout()
        layout.addLayout(right, 1)
        self.preview = QLabel('选择任务查看记录')
        self.preview.setAlignment(Qt.AlignCenter)
        self.preview.setMinimumHeight(230)
        right.addWidget(self.preview, 1)
        self.content = QPlainTextEdit()
        self.content.setReadOnly(True)
        right.addWidget(self.content, 1)
        self.open_button = QPushButton('打开记录目录')
        self.open_button.clicked.connect(self.open_directory)
        right.addWidget(self.open_button)
        self.items.currentItemChanged.connect(self.display)
        for path in sorted(self.root.glob('*'), key=lambda item: item.name, reverse=True):
            if (path / 'task.json').is_file() or (path / 'scan.json').is_file():
                self.add_record(path.name, path)
                for scan in sorted(path.glob('scan-*/scan.json'), reverse=True):
                    self.add_record('    ' + scan.parent.name, scan.parent)
        if self.items.count():
            self.items.setCurrentRow(0)
        else:
            self.content.setPlainText('暂无记录')
            self.open_button.setEnabled(False)

    def open_directory(self):
        item = self.items.currentItem()
        if item:
            QDesktopServices.openUrl(QUrl.fromLocalFile(item.data(Qt.UserRole)))

    def add_record(self, title, path):
        item = QListWidgetItem(title, self.items)
        item.setData(Qt.UserRole, str(path))

    def display(self, item, previous):
        if item is None:
            return
        root = Path(item.data(Qt.UserRole))
        plans = sorted(root.glob('*/scan.json'))
        if (root / 'scan.json').is_file():
            plans.append(root / 'scan.json')
        try:
            task = json.loads((root / 'task.json').read_text()) if (root / 'task.json').is_file() else {}
            scans = [json.loads(plan.read_text()) for plan in plans]
            self.content.setPlainText(json.dumps(dict(task=task, scans=scans), indent=2, ensure_ascii=False))
            if plans:
                directory = plans[-1].parent.resolve()
                image = (directory / scans[-1].get('preview', 'rgb.png')).resolve()
                if image.is_relative_to(directory):
                    pixmap = QPixmap(str(image))
                    if not pixmap.isNull():
                        self.preview.setPixmap(pixmap.scaled(490, 250, Qt.KeepAspectRatio,
                                                              Qt.SmoothTransformation))
                        return
            self.preview.setText('本任务还没有 RGB 预览')
        except (ValueError, OSError) as error:
            self.preview.setText('记录暂时无法读取')
            self.content.setPlainText(str(error))
