"""Launch the independent, commissioned manual chassis control chain."""
from pathlib import Path
import math
import time

from agv_operator_ui.manual_agv import LIMIT_ANGULAR, LIMIT_LINEAR, NAVIGATION_NODES
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
import yaml


def setup(context):
    connection, profile, odometry, mounts = (
        LaunchConfiguration(key).perform(context)
        for key in ('connection', 'profile', 'odometry', 'mounts')
    )
    if not connection or not all(Path(path).is_file() for path in (profile, odometry, mounts)):
        raise ValueError('手动模式需要底盘地址和已验证的守卫、里程计、双雷达安装配置')
    with open(profile, encoding='utf-8') as stream:
        params = yaml.safe_load(stream)['navigation_guard']['ros__parameters']
    for key in ('base_transform_confirmed', 'motion_enabled',
                'input_freshness_contract_verified', 'require_execution_heartbeat'):
        if params.get(key) is not True:
            raise ValueError(f'手动守卫配置需要明确启用 {key}')
    linear = min(float(params['max_linear_speed']), LIMIT_LINEAR)
    angular = min(float(params['max_angular_speed']), LIMIT_ANGULAR)
    if not all(math.isfinite(value) and value > 0 for value in (linear, angular)):
        raise ValueError('守卫配置的速度上限必须为有限正数')
    check_graph()
    collision = Path(get_package_share_directory('agv_operator_ui')) / 'config/manual_collision.yaml'

    def include(package, filename, **arguments):
        path = Path(get_package_share_directory(package)) / 'launch' / filename
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                        launch_arguments=arguments.items())

    return [
        include('agv_description', 'robot_description.launch.py', model='front_only',
                front_lidar_tf_owner='standalone', back_lidar_tf_owner='standalone',
                lidar_mounts_file=mounts),
        include('lidar', 'seer_lidar.launch.py', connection=connection),
        include('robot_move', 'seer_odometry.launch.py', connection=connection, params_file=odometry),
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='operator_collision_monitor', parameters=[str(collision)], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='operator_collision_lifecycle',
             parameters=[{'autostart': True, 'node_names': ['operator_collision_monitor']}]),
        Node(package='robot_move', executable='navigation_guard_node', name='navigation_guard',
             parameters=[profile, {
                 'connection': connection,
                 'max_linear_speed': linear,
                 'max_angular_speed': angular,
                 'required_scan_topics': ['/scan_front', '/scan_back'],
                 'required_tf_edges': ['odom->base_link'],
                 'required_static_tf_edges': ['base_link->laser_front_link', 'base_link->laser_back_link'],
                 'localization_diagnostic': '',
             }],
             remappings=[('cmd_vel', '/operator_agv/manual_guarded'),
                         ('/navigation/execution_heartbeat', '/operator_agv/heartbeat')]),
        Node(package='agv_operator_ui', executable='manual_agv_gate', output='screen',
             parameters=[{'max_linear_speed': linear, 'max_angular_speed': angular}]),
    ]


def check_graph():
    context = Context()
    rclpy.init(args=[], context=context, signal_handler_options=SignalHandlerOptions.NO)
    probe = rclpy.create_node('operator_manual_launch_probe', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(probe)
    try:
        deadline = time.monotonic() + 0.75
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        occupied = NAVIGATION_NODES | {
            'navigation_guard', 'operator_manual_agv_gate', 'operator_collision_monitor',
            'seer_odometry', 'lidar_node', 'front_lidar_state_publisher',
        }
        if occupied.intersection(probe.get_node_names()):
            raise ValueError('当前 ROS 域已有 AGV、导航或雷达节点，请先结束已有运行链路')
    finally:
        executor.shutdown()
        probe.destroy_node()
        rclpy.try_shutdown(context=context)


def generate_launch_description():
    return LaunchDescription([
        *(DeclareLaunchArgument(key) for key in ('connection', 'profile', 'odometry', 'mounts')),
        OpaqueFunction(function=setup),
    ])
