import os
from pathlib import Path

import pathplanner
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """
    ROS2路径规划节点启动文件
    默认通过点击点或一组 SAM2 提示触发，也可启用交互窗口。
    """
    
    # 获取参数文件路径（从包的 share 目录）
    params_file = os.path.join(
        get_package_share_directory('pathplanner'),
        'config',
        'params.yaml'
    )
    
    # 声明启动参数
    scan_mode_arg = DeclareLaunchArgument(
        'scan_mode',
        default_value='Long',
        description='扫描模式: Long, Short'
    )
    
    spacing_arg = DeclareLaunchArgument(
        'spacing',
        default_value='10',
        description='步进间隔（像素）'
    )
    
    shrink_factor_arg = DeclareLaunchArgument(
        'shrink_factor',
        default_value='-1',
        description='-1 使用毫米安全边界，大于等于 0 使用固定像素半径'
    )
    mask_margin_arg = DeclareLaunchArgument('mask_safety_margin_mm', default_value='10.0')
    model_path_arg = DeclareLaunchArgument('model_path', default_value='')
    interactive_mode_arg = DeclareLaunchArgument(
        'interactive_mode', default_value='false', choices=['false', 'true']
    )
    batch_mode_arg = DeclareLaunchArgument(
        'batch_mode', default_value='false', choices=['false', 'true'],
        description='交互选择多个物体，只发布批量规划预览',
    )
    preview_rviz_arg = DeclareLaunchArgument(
        'preview_rviz', default_value=LaunchConfiguration('batch_mode'),
        choices=['false', 'true'],
    )
    
    interpolation_points_arg = DeclareLaunchArgument(
        'interpolation_points',
        default_value='5',
        description='两点之间的插值点数'
    )
    
    attention_method_arg = DeclareLaunchArgument(
        'attention_method',
        default_value='EGA',
        description='注意力计算方法: Advanced, Geometric, Anisotropic, EGA'
    )
    
    k_neighbors_arg = DeclareLaunchArgument(
        'k_neighbors',
        default_value='45',
        description='邻居点数量'
    )
    
    result_dir_arg = DeclareLaunchArgument(
        'result_dir',
        default_value='./result',
        description='结果保存目录'
    )
    
    trigger_mode_arg = DeclareLaunchArgument(
        'trigger_mode',
        default_value='topic',
        description='触发模式: topic(等待点击点话题), auto(自动中心)'
    )
    
    auto_center_arg = DeclareLaunchArgument(
        'auto_center',
        default_value='false',
        description='是否自动使用图像中心'
    )
    
    click_point_topic_arg = DeclareLaunchArgument(
        'click_point_topic',
        default_value='/click_point',
        description='点击点话题名称'
    )
    
    # 创建ROS2路径规划节点
    pathplanner_ros2_node = Node(
        package='pathplanner',
        executable='pathplanner_ros2_node',
        name='pathplanner_ros2_node',
        output='screen',
        parameters=[
            params_file,  # 加载YAML参数文件
            {
                # 这些参数会覆盖YAML文件中的值
                'color_topic': LaunchConfiguration('color_topic'),
                'depth_topic': LaunchConfiguration('depth_topic'),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'click_point_topic': LaunchConfiguration('click_point_topic'),
                'model_path': ParameterValue(LaunchConfiguration('model_path'), value_type=str),
                'interactive_mode': ParameterValue(LaunchConfiguration('interactive_mode'), value_type=bool),
                'batch_mode': ParameterValue(LaunchConfiguration('batch_mode'), value_type=bool),
                'operator_mode': ParameterValue(LaunchConfiguration('operator_mode'), value_type=bool),
                'operator_shared_arm': ParameterValue(
                    LaunchConfiguration('operator_shared_arm'), value_type=bool),
                'operator_record_directory': ParameterValue(
                    LaunchConfiguration('operator_record_directory'), value_type=str),
                'mask_safety_margin_mm': ParameterValue(
                    LaunchConfiguration('mask_safety_margin_mm'), value_type=float),
                'shrink_factor': ParameterValue(LaunchConfiguration('shrink_factor'), value_type=int),
                'output_3d_path_topic': '/path_planner/path_3d',
                'output_cartesian_path_topic': '/path_planner/cartesian_path',
            }
        ],
        remappings=[
            # 可以在这里重映射话题名称
            # ('color/image_raw', '/camera/color/image_raw'),
            # ('depth/image_raw', '/camera/depth/image_raw'),
            # ('input/camera_info', '/camera/color/camera_info'),
        ]
    )
    preview_rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', str(Path(pathplanner.__file__).resolve().parent
                             / 'rviz' / 'batch_preview.rviz')],
        condition=IfCondition(LaunchConfiguration('preview_rviz')),
    )
    
    return LaunchDescription([
        scan_mode_arg,
        spacing_arg,
        shrink_factor_arg,
        mask_margin_arg,
        model_path_arg,
        interactive_mode_arg,
        batch_mode_arg,
        DeclareLaunchArgument('operator_mode', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('operator_shared_arm', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('operator_record_directory', default_value=str(Path.home() / 'agv_scan_tasks')),
        DeclareLaunchArgument('color_topic', default_value='/color/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/depth/image_raw'),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['false', 'true']),
        preview_rviz_arg,
        interpolation_points_arg,
        attention_method_arg,
        k_neighbors_arg,
        result_dir_arg,
        trigger_mode_arg,
        auto_center_arg,
        click_point_topic_arg,
        pathplanner_ros2_node,
        preview_rviz,
    ])
