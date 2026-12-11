import json
from types import SimpleNamespace

from geometry_msgs.msg import Pose
import numpy as np
from pathplanner_ros.operator_batch import OperatorBatch, object_boundaries
from pathplanner_ros.scan_archive import ScanArchive
from std_msgs.msg import String
from builtin_interfaces.msg import Time
import yaml

from agv_operator_ui.workcell import NAVIGATION, ODOMETRY, SCANNER, PROFILE_FILES, ScanTask, launch_commands


class Processes:
    def __init__(self):
        self.running, self.errors, self.started = {}, {}, {}
        self.stops = []

    def start(self, name, command):
        self.running[name] = command

    def stop(self, name):
        self.stops.append(name)


def test_task_requires_arrival_stop_and_nav_shutdown(tmp_path):
    profile = {key: f'{key}.yaml' for key in PROFILE_FILES}
    for filename in profile.values():
        (tmp_path / filename).touch()
    path = tmp_path / 'site.yaml'
    path.write_text(yaml.safe_dump(dict(profile, connection='192.0.2.1')))
    assert 'connection:=192.0.2.1' in launch_commands(path)[0]
    assert 'connection:=192.0.2.4' in launch_commands(path, '192.0.2.4')[1]
    assert 'connection:=192.0.2.1' in launch_commands(
        path, '192.168.1.109', prefer_entered_agv_ip=False)[1]
    path.write_text(yaml.safe_dump(profile))
    processes = Processes()
    commands = []
    task = ScanTask(processes, lambda *request: commands.append(request), lambda _: None)
    snapshot = {'task_graph': {'agv_operator_ui'}, 'navigation_ui': {'finish_sequence': 7}}
    task.start(str(path), snapshot, dict(use_sim_time=False, scan_history_directory=str(tmp_path),
               startup_timeout=25., color_topic='/rgb', depth_topic='/depth'), '192.0.2.2', 'auto', '192.0.2.4')
    assert task.phase == 'starting_odometry'
    assert set(processes.running) == {ODOMETRY}
    assert 'connection:=192.0.2.4' in processes.running[ODOMETRY]
    snapshot['task_graph'].add('seer_odometry')
    snapshot['odom'] = (0., 0., 0.)
    task.update(snapshot)
    assert task.phase == 'navigation'
    assert 'reuse_odometry:=true' in processes.running[NAVIGATION]
    assert SCANNER not in processes.running
    snapshot['navigation_ui'].update(execute=True, reason='')
    task.update(snapshot)
    assert commands[-1] == ('navigation_enable', True)
    snapshot['navigation_ui'].update(finish_sequence=8, outcome='arrived', goal=(1., 2., .1))
    task.update(snapshot)
    assert task.phase == 'waiting_stop'
    assert not processes.stops
    snapshot.update(task_stopped=True, task_parked=7)
    task.update(snapshot)
    assert commands[-1] == ('task_park', 8)
    assert not processes.stops
    snapshot['task_parked'] = 8
    task.update(snapshot)
    assert processes.stops == [NAVIGATION]
    assert SCANNER not in processes.running
    del processes.running[NAVIGATION]
    snapshot['task_graph'].add('navigation_guard')
    task.update(snapshot)
    assert SCANNER not in processes.running
    snapshot['task_graph'].remove('navigation_guard')
    task.update(snapshot)
    assert 'require_stationary:=true' in processes.running[SCANNER]
    assert ODOMETRY in processes.running
    snapshot.update(scan_planning={'ready': True}, ready={'机械臂': True, '相机': True})
    task.update(snapshot)
    assert task.phase == 'scan'
    snapshot['scan_planning']['state'] = 'completed'
    task.update(snapshot)
    assert task.phase == 'complete'
    assert json.loads((task.directory / 'task.json').read_text())['goal'] == [1., 2., .1]


def test_progress_persists_boundaries_and_resume_rechecks_only_remaining(tmp_path, monkeypatch):
    record = ScanArchive(tmp_path, (np.zeros((2, 2, 3), np.uint8), np.ones((2, 2)), Time(sec=1)), None)
    record.attempt('1:2', [1, 2, 3])
    report = {'object_order': [1, 2, 3], 'objects': [{'segments': [
        {'to_label': '#1:1'}, {'to_label': '#1:2'}, {'to_label': 'retract'},
        {'to_label': 'approach #2:1'}, {'to_label': '#2:2'},
        {'to_label': 'approach #3:1'},
    ]}]}
    assert object_boundaries(report) == {1: 2, 2: 5, 3: 6}
    batch = object.__new__(OperatorBatch)
    batch.completed = set()
    batch.done_points = 0
    batch.route_stamp = '1:2'
    batch.owner = 'test'
    batch.boundaries = object_boundaries(report)
    batch.record = record
    batch.can_resume = False
    batch.last_results = [(SimpleNamespace(object_id=index), [Pose()], None) for index in (1, 2, 3)]
    batch.last_results[0][1][0].position.z = 2.
    received = []
    batch.publish = lambda *args, **kwargs: received.append((args, kwargs))
    batch.driver_status(String(data='1:2|progress|2|到位'))
    batch.driver_status(String(data='1:2|failed|4|停止下发'))
    assert received[-1][1]['completed'] == [1]
    assert received[-1][1]['current_object'] == 2
    assert received[-1][1]['resumable']
    report_on_disk = json.loads((record.directory / 'scan.json').read_text())
    assert report_on_disk['attempts'][0]['done_points'] == 4
    assert report_on_disk['completed_objects'] == [1]

    monkeypatch.setattr(batch, 'stopped_joints', lambda: True)
    prepared = []
    batch.check_route = lambda rows, obstacle: prepared.append(
        ([row[0].object_id for row in rows], obstacle)) or '检查通过'
    monkeypatch.setattr('pathplanner_ros.operator_batch.threading.Thread',
                        lambda target, args, **kwargs: SimpleNamespace(start=lambda: target(*args)))
    batch.start_recheck('test')
    assert prepared == [([2, 3], 2.)]
    assert received[-1][0][1] == 'planned'
    assert received[-1][1]['executable']
