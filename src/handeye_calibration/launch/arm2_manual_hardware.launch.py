"""Connect SDK and read joints first; operator enables power from the GUI."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def hardware_actions(context):
    description_share = Path(get_package_share_directory('agv_description'))
    calibration_share = Path(get_package_share_directory('handeye_calibration'))
    document = xacro.process_file(
        str(description_share / 'urdf/agv_robot.urdf.xacro'),
        mappings={'external_navigation': 'true', 'agv_init_set_do': 'false',
                  'agv_init_relocate': 'false', 'enable_front_lidar_tf': 'false',
                  'enable_back_lidar_tf': 'false'})
    hardware = document.getElementsByTagName('hardware')[0]
    parameters = {'manual_start_unpowered': 'true',
                  'enable_shared_scan': LaunchConfiguration('enable_shared_scan', default='false').perform(context),
                  'local_ip': LaunchConfiguration('local_ip').perform(context) or 'auto'}
    robot_ip = LaunchConfiguration('robot_ip').perform(context)
    if robot_ip:
        parameters['robot_ip'] = robot_ip
    for name, value in parameters.items():
        element = document.createElement('param')
        element.setAttribute('name', name)
        element.appendChild(document.createTextNode(value))
        hardware.appendChild(element)
    description = document.toxml()
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', parameters=[{'robot_description': description}],
             output='screen'),
        Node(package='controller_manager', executable='ros2_control_node', output='screen',
             parameters=[str(calibration_share / 'config/manual_controllers.yaml')],
             remappings=[('~/robot_description', '/robot_description')]),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager']),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value=''),
        DeclareLaunchArgument('local_ip', default_value='auto'),
        DeclareLaunchArgument('enable_shared_scan', default_value='false', choices=['false', 'true']),
        OpaqueFunction(function=hardware_actions),
    ])
