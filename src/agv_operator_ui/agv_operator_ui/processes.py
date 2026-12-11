"""Own local launches and leave externally started devices attached."""
from ipaddress import IPv4Address
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from PyQt5.QtCore import QObject, QProcess, QTimer, pyqtSignal


class Processes(QObject):
    log = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.running = {}
        self.started = {}
        self.errors = {}

    def start(self, key, command):
        if key in self.running:
            return
        self.errors.pop(key, None)
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(
            lambda: self.log.emit(f'[{key}] ' + bytes(process.readAllStandardOutput())
                                  .decode(errors='replace').rstrip()))
        process.errorOccurred.connect(lambda _: self.failed(key, process, process.errorString()))
        process.finished.connect(lambda code, _: self.failed(key, process, f'进程退出（{code}）'))
        self.running[key] = process
        self.started[key] = time.monotonic()
        process.start(command[0], command[1:])

    def failed(self, key, process, reason):
        if self.running.get(key) is not process:
            return
        if process.state() == QProcess.NotRunning:
            self.running.pop(key)
            self.started.pop(key, None)
            process.deleteLater()
        self.errors[key] = reason
        self.log.emit(f'[{key}] {reason}')

    def stop(self, key):
        process = self.running.get(key)
        if process:
            # ROS launch handles SIGINT by stopping all children in dependency order.
            import os
            import signal
            pid = int(process.processId())
            if pid:
                try:
                    os.kill(pid, signal.SIGINT)
                except ProcessLookupError:
                    return
                QTimer.singleShot(7000, lambda: self.terminate_if_running(key, process))

    def terminate_if_running(self, key, process):
        if self.running.get(key) is process and process.state() != QProcess.NotRunning:
            process.terminate()


def ipv4_address(value, device, *, allow_auto=False):
    value = value.strip()
    if allow_auto and value in ('', 'auto'):
        return 'auto'
    if not value:
        raise ValueError(f'请填写{device} IP')
    try:
        return str(IPv4Address(value))
    except ValueError:
        raise ValueError(f'{device} IP 格式无效，请输入 IPv4 地址（例如 192.168.1.10）') from None


def launch_command(device, config):
    if device == '相机':
        return ['ros2', 'launch', 'camera', 'camera_with_tf.launch.py']
    if device == '机械臂':
        address = ipv4_address(config['arm_ip'], '机械臂')
        local = ipv4_address(config['arm_local_ip'], '本机网卡', allow_auto=True)
        return ['ros2', 'launch', 'handeye_calibration', 'arm2_manual_hardware.launch.py',
                'robot_ip:=' + address, 'local_ip:=' + local, 'enable_shared_scan:=true']
    if device == 'AGV':
        args = ['connection:=' + ipv4_address(config['agv_ip'], 'AGV')]
        if config['agv_manual_profile']:
            return ['ros2', 'launch', 'agv_operator_ui', 'manual_agv.launch.py', *args,
                    'profile:=' + config['agv_manual_profile'],
                    'odometry:=' + config['agv_odometry_params'],
                    'mounts:=' + config['agv_lidar_mounts']]
        if config['agv_odometry_params']:
            args.append('params_file:=' + config['agv_odometry_params'])
        return ['ros2', 'launch', 'robot_move', 'seer_odometry.launch.py', *args]
    share = Path(get_package_share_directory('agv_description'))
    command = ['rviz2', '-d', str(share / 'rviz/urdf_config.rviz')]
    if config.get('use_sim_time'):
        command.extend(['--ros-args', '-p', 'use_sim_time:=true'])
    return command
