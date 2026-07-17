#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    robot_id = LaunchConfiguration('robot_id')
    
    nodes = GroupAction(
        actions=[
            PushRosNamespace(robot_id),

            # 1. 雷达驱动节点
            Node(
                package='rslidar_sdk',
                executable='rslidar_sdk_node',
                name='rslidar_sdk_node',
                output='screen',
                parameters=[{
                    # 'frame_id': 'rslidar',
                    # 'use_sim_time': False, # [增加]
                    'config_file': get_package_share_directory('rslidar_sdk') + '/config/config.yaml'
                }],
                remappings=[('/rslidar_points', 'rslidar_points')]
            ),

            # 2. 静态坐标变换 (修复动态命名)
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='lidar_tf_publisher',
                arguments=[
                    '--x', '0.2', '--y', '0', '--z', '0.15',
                    '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                    # [修复] 动态拼接 frame-id，例如 tracer4/base_link
                    '--frame-id', [robot_id, '/base_link'],  
                    '--child-frame-id', [robot_id, '/rslidar']
                ],
                parameters=[{'use_sim_time': False}], # [增加]
                output='screen'
            ),

            # 3. 点云转激光
            Node(
                package='pointcloud_to_laserscan',
                executable='pointcloud_to_laserscan_node',
                name='pc2laser_converter',
                parameters=[{
                    'use_sim_time': False,
                    'queue_size': 1,
                    # 重要：将坐标系转换到 base_link，这样高度过滤就是相对于地面的
                    'target_frame': [robot_id, '/base_link'], 
                    'transform_tolerance': 0.1,
                    # 重要：地面以上 0.1 米到 0.5 米。这样雷达既扫不到地面，也扫不到机器人车体
                    'min_height': 0.2,  
                    'max_height': 0.5,
                    'angle_min': -3.1415,
                    'angle_max': 3.1415,
                    'angle_increment': 0.035, # 0.0349 稍微有点粗，可以改为 0.0174 (1度)
                    'scan_time': 0.1,
                    'range_min': 0.6,          # 重要：避开车体边缘，设为 0.6
                    'range_max': 8.0,
                    'use_inf': True,
                    'inf_epsilon': 1.0
                }],
                remappings=[
                    ('cloud_in', 'rslidar_points'), 
                    ('scan', 'scan')                 
                ],
                output='screen'
            )
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='tracer4'),
        LogInfo(msg=['Starting Lidar for: ', robot_id]),
        nodes
        ])
