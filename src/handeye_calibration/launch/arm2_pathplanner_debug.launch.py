"""Start Astra S, arm2 feedback, and PathPlanner without the AGV chassis.

Path execution is opt-in. With execute_paths:=false the arm connects read-only,
stays unpowered, and drops planned Cartesian paths. Setting it true powers the
arm during hardware activation and allows each PathPlanner PoseArray to execute.
"""

from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def check_operator_graph(start_camera):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    context = Context()
    rclpy.init(args=[], context=context, signal_handler_options=SignalHandlerOptions.NO)
    probe = rclpy.create_node('arm2_operator_launch_probe', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(probe)
    try:
        deadline = time.monotonic() + .75
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.05)
        conflicts = {'controller_manager', 'agv_hardware_topic_node', 'robot_state_publisher',
                     'navigation_guard', 'bt_navigator', 'operator_manual_agv_gate',
                     'pathplanner_ros2_node'}
        if start_camera:
            conflicts.update({'astraS_camera', 'astraS_camera_node', 'camera_node'})
        found = conflicts.intersection(probe.get_node_names())
        if found:
            raise ValueError('已有设备或控制链路运行，请先结束：' + ', '.join(sorted(found)))
    finally:
        executor.shutdown()
        probe.destroy_node()
        rclpy.try_shutdown(context=context)


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    execute_paths = value('execute_paths')
    if execute_paths not in ('true', 'false'):
        raise ValueError('execute_paths must be true or false')
    robot_ip = value('robot_ip')
    local_ip = value('local_ip')
    start_camera = value('start_camera') == 'true'
    if value('operator_mode') == 'true':
        check_operator_graph(start_camera)

    description_share = Path(get_package_share_directory('agv_description'))
    calibration_share = Path(get_package_share_directory('handeye_calibration'))
    camera_share = Path(get_package_share_directory('camera'))
    planner_share = Path(get_package_share_directory('pathplanner'))
    rviz_config = calibration_share / 'rviz/pathplanner_debug.rviz'
    xacro_doc = xacro.process_file(
        str(description_share / 'urdf/agv_robot.urdf.xacro'),
        mappings={
            'external_navigation': 'true',
            'agv_init_set_do': 'false',
            'agv_init_relocate': 'false',
            'enable_front_lidar_tf': 'false',
            'enable_back_lidar_tf': 'false',
        },
    )
    hardware = xacro_doc.getElementsByTagName('hardware')[0]
    hardware_params = {
        'manual_start_unpowered': 'true' if execute_paths == 'false' else 'false',
        'local_ip': local_ip or 'auto',
        'external_navigation': 'true',
        'agv_init_set_do': 'false',
        'agv_init_relocate': 'false',
    }
    if robot_ip:
        hardware_params['robot_ip'] = robot_ip
    for name, parameter_value in hardware_params.items():
        element = xacro_doc.createElement('param')
        element.setAttribute('name', name)
        element.appendChild(xacro_doc.createTextNode(parameter_value))
        hardware.appendChild(element)

    return [
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='screen',
            parameters=[{'robot_description': xacro_doc.toxml()}],
        ),
        Node(
            package='controller_manager', executable='ros2_control_node', output='screen',
            parameters=[str(calibration_share / 'config/manual_controllers.yaml')],
            remappings=[('~/robot_description', '/robot_description')],
        ),
        Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        ),
        *([Node(
            package='camera', executable='camera_node', name='astraS_camera', output='screen',
            parameters=[str(camera_share / 'config/camera_tf.yaml')],
        )] if start_camera else []),
        Node(
            package='pathplanner', executable='pathplanner_ros2_node',
            name='pathplanner_ros2_node', output='screen',
            parameters=[
                str(planner_share / 'config/params.yaml'),
                {
                    'color_topic': value('color_topic'),
                    'depth_topic': value('depth_topic'),
                    'click_point_topic': '/click_point',
                    'output_3d_path_topic': '/path_planner/path_3d',
                    'output_cartesian_path_topic': '/path_planner/cartesian_path',
                    'interactive_mode': value('interactive_mode') == 'true',
                    'batch_mode': value('batch_mode') == 'true',
                    'operator_mode': value('operator_mode') == 'true',
                    'operator_require_stationary': value('require_stationary') == 'true',
                    'operator_record_directory': value('record_directory'),
                    'model_path': value('model_path'),
                    'batch_execute': execute_paths == 'true',
                    'enable_visualization': value('enable_visualization') == 'true',
                },
            ],
        ),
        *([Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', str(rviz_config)],
        )] if value('rviz') == 'true' else []),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value=''),
        DeclareLaunchArgument('local_ip', default_value='auto'),
        DeclareLaunchArgument(
            'execute_paths', default_value='false', choices=['false', 'true'],
            description='false: read-only/unpowered; true: power arm and execute planned paths',
        ),
        DeclareLaunchArgument('interactive_mode', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('batch_mode', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('operator_mode', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('start_camera', default_value='true', choices=['false', 'true']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['false', 'true']),
        DeclareLaunchArgument('color_topic', default_value='/color/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/depth/image_raw'),
        DeclareLaunchArgument('require_stationary', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('record_directory', default_value=str(Path.home() / 'agv_scan_tasks')),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument('enable_visualization', default_value='false', choices=['false', 'true']),
        OpaqueFunction(function=setup),
    ])
