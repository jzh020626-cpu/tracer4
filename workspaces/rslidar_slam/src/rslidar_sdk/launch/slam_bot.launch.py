import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace

def generate_launch_description():
    # ========================================================================
    # 1. 设置参数文件路径
    # ========================================================================
    slam_pkg_path = get_package_share_directory('slam_toolbox')
    # 建议拷贝一份默认配置到你自己的包里进行修改，这里暂时使用默认的
    config_file = os.path.join(slam_pkg_path, 'config', 'mapper_params_online_async.yaml')
    
    # ========================================================================
    # 2. 声明启动参数 (Launch Arguments)
    # ========================================================================
    ns_arg = DeclareLaunchArgument(
        'namespace', 
        default_value='robot1',
        description='Robot namespace'
    )

    # 获取参数值对象
    namespace_conf = LaunchConfiguration('namespace')

    # ========================================================================
    # 3. 定义 SLAM 组
    # ========================================================================
    slam_group = GroupAction([
        # 将整个组放入指定的命名空间 (例如 /robot1)
        PushRosNamespace(namespace_conf),

        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[
                config_file,  # 1. 加载 YAML 配置文件
                {             # 2. 用以下参数覆盖 YAML 中的设置
                    'use_sim_time': False,
                    
                    # === 关键修正：参数拼接 ===
                    # 必须使用列表形式 [LaunchConfig, String] 来拼接
                    # 假设你的 TF 树中 Frame 名字是带有前缀的 (如 robot1/base_link)
                    'base_frame': [namespace_conf, '/base_link'],
                    'odom_frame': [namespace_conf, '/odom'],
                    'map_frame':  [namespace_conf, '/map'],
                    
                    # 扫描话题：在 PushRosNamespace 作用下，'scan' 会自动变成 '/robot1/scan'
                    'scan_topic': 'scan', 
                    
                    # 如果需要修改 map 的名字，通常保持默认为 map，因为已经在 namespace 下了
                    # 这里的 map_name 只是作为服务名或话题名的一部分
                    # 'map_name': [namespace_conf, '_map'] 
                }
            ],
            # 话题重映射
            remappings=[
                # 将 slam_toolbox 默认发布的 /map 重映射为相对路径 map
                # 结果：/robot1/map
                ('/map', 'map'), 
                ('/map_metadata', 'map_metadata')
            ]
        )
    ])

    ld = LaunchDescription()

    ld.add_action(ns_arg)
    ld.add_action(slam_group) # 记得把定义好的动作加进来

    return ld