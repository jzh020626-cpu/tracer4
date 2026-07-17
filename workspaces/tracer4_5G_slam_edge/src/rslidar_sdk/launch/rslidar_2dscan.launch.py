#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch.actions import GroupAction
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # ======================
    # 1. 参数配置
    # ======================
    robot_id_arg = DeclareLaunchArgument(
        'robot_id',
        default_value='tracer4',
        description='Robot ID (tracer1/tracer2/tracer3/tracer4)'
    )
    robot_id = LaunchConfiguration('robot_id')

    # ======================
    # 2. 节点定义
    # ======================
    nodes = GroupAction(
        actions=[
            # 核心：设置命名空间（如 /tracer2）
            PushRosNamespace(robot_id),

            # ----------------------
            # 2.1 雷达驱动节点
            # ----------------------
            Node(
                package='rslidar_sdk',
                executable='rslidar_sdk_node',
                name='rslidar_sdk_node',
                output='screen',
                parameters=[{
                    'frame_id': 'rslidar',  # 注意：相对名称，不要加前缀
                    'config_file': get_package_share_directory('rslidar_sdk') + '/config/config.yaml'
                }],
                # 强制覆盖可能存在的全局话题名
                remappings=[
                    ('/rslidar_points', 'rslidar_points')  # 将全局话题转为命名空间化
                ]
            ),

            # ----------------------
            # 2.2 静态坐标变换
            # ----------------------
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='lidar_tf_publisher',
                arguments=[
                    '--x', '0.2', '--y', '0', '--z', '0.15',
                    '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                    '--frame-id', '/tracer4/base_link',  # 自动变为 /tracer2/base_link
                    '--child-frame-id', '/tracer4/rslidar'  # 自动变为 /tracer2/rslidar
                ],
                output='screen'
            ),

            # ----------------------
            # 2.3 点云转激光
            # ----------------------
            Node(
                package='pointcloud_to_laserscan',
                executable='pointcloud_to_laserscan_node',
                name='pc2laser_converter',
                remappings=[
                    ('cloud_in', 'rslidar_points'),  # 输入：/tracer2/rslidar_points
                    ('scan', 'scan')                 # 输出：/tracer2/scan
                ],
                parameters=[{
                    'target_frame': '',
                    'transform_tolerance': 0.1,
                    'min_height': -0.2,
                    'max_height': 0.2,
                    'angle_min': -3.1415,
                    'angle_max': 3.1415,
                    'angle_increment': 0.0349,
                    'scan_time': 0.1,
                    'range_min': 0.1,
                    'range_max': 10.0,
                    'use_inf': True,
                    'inf_epsilon': 1.0
                }],
                output='screen'
            )
        ]
    )

    # ======================
    # 3. 启动描述
    # ======================
    return LaunchDescription([
        robot_id_arg,
        LogInfo(msg=['正确配置命名空间：', robot_id]),
        nodes
    ])