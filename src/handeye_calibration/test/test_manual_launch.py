"""Expand the production URDF without starting SDK, controller or launch processes."""

import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET
from launch import LaunchContext


def test_manual_entry_has_no_moveit_or_chassis_connection(monkeypatch):
    package = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location('manual_hardware_launch',
        package / 'launch/arm2_manual_hardware.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda name: str(package.parent / name))
    monkeypatch.setattr(module, 'Node', lambda **kwargs: kwargs)
    context = LaunchContext()
    context.launch_configurations.update(robot_ip='127.0.0.2', local_ip='')
    actions = module.hardware_actions(context)
    assert [a['executable'] for a in actions] == ['robot_state_publisher', 'ros2_control_node', 'spawner']
    assert actions[2]['arguments'][0] == 'joint_state_broadcaster'
    model = ET.fromstring(actions[0]['parameters'][0]['robot_description'])
    params = {p.attrib['name']: p.text for p in model.findall('.//ros2_control/hardware/param')}
    assert params['external_navigation'] == 'true'
    assert params['agv_init_set_do'] == params['agv_init_relocate'] == 'false'
    assert params['manual_start_unpowered'] == 'true'
    assert params['enable_shared_scan'] == 'false'
    assert params['robot_ip'] == '127.0.0.2'
    assert params['local_ip'] == 'auto'
    context.launch_configurations['enable_shared_scan'] = 'true'
    model = ET.fromstring(module.hardware_actions(context)[0]['parameters'][0]['robot_description'])
    params = {p.attrib['name']: p.text for p in model.findall('.//ros2_control/hardware/param')}
    assert params['enable_shared_scan'] == 'true'
