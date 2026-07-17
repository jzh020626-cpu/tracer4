import os
from launch import LaunchDescription
from launch.actions import GroupAction, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.actions import PushRosNamespace

def generate_launch_description():
    ns_arg = DeclareLaunchArgument(
        'namespace', 
        default_value='robot1',
        description='Robot namespace'
    )

    # 获取参数值对象
    namespace_conf = LaunchConfiguration('namespace')

    # 定义生成单个探索节点的函数
    def create_explore_node(namespace_conf):
        return GroupAction([
            PushRosNamespace(namespace_conf),
            
            Node(
                package='explore_lite',
                executable='explore',
                name='explore_node',
                output='screen',
                parameters=[{
                    # 1. 关键：机器人基座标系 (必须与 Nav2 里的设置一致)
                    'robot_base_frame': [namespace_conf, '/base_link'], 
                    
                    # 2. 订阅 Nav2 的全局代价地图
                    # 它是 Nav2 在 namespace 下发布的，所以相对路径即可
                    'costmap_topic': ['/',namespace_conf, '/global_costmap/costmap'],
                    'costmap_updates_topic':['/', namespace_conf, '/global_costmap/costmap_updates'],
                    # 'costmap_updates_topic': '/merged_global_costmap_updates_dummy', # explore_lite 需要这个话题，但我们不需要更新，所以给个假的

                    # 3. 探索参数调优
                    'visualize': True,       # 在 Rviz 中显示边界点
                    'planner_frequency': 1.0, # 规划频率，越低越节省 CPU
                    'progress_timeout': 30.0, # 如果多久没动就认为卡住了
                    'potential_scale': 2.0,   # 距离权重
                    'orientation_scale': 0.0, # 方向权重
                    'gain_scale': 4.0,        # 收益权重（未知区域大小）
                    'transform_tolerance': 2.0,
                    'min_frontier_size': 0.5, # 忽略太小的边界
                    'use_sim_time': False
                }],
                # 4. 确保能读到全局 TF
                remappings=[
                    ('tf', '/tf'),
                    ('tf_static', '/tf_static')
                ]
            )
        ])

    ld = LaunchDescription()
    ld.add_action(ns_arg)
    ld.add_action(create_explore_node(namespace_conf))


    return ld