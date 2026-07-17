import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

def generate_launch_description():
    pkg_share = get_package_share_directory('tracer_navigation2')
    nav_config_path = os.path.join(pkg_share, 'config', 'nav2_params_rrp.yaml')
    
    lifecycle_nodes = [
        'controller_server', 'smoother_server', 'planner_server',
        'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother'
    ]

    ns_arg = DeclareLaunchArgument('namespace', default_value='tracer4')
    namespace_conf = LaunchConfiguration('namespace')
    
    def create_nav_group(namespace_conf):
        configured_params = RewrittenYaml(
            source_file=nav_config_path,
            root_key=namespace_conf,
            param_rewrites={
                'global_frame': [namespace_conf, '/map'],
                'robot_base_frame': [namespace_conf, '/base_link'],
                'odom_topic': 'odom',
                'scan_topic': 'scan',
                'map_topic': 'map'
            },
            convert_types=True
        )

        tf_remappings = [('tf', '/tf'), ('tf_static', '/tf_static')]
        nav_nodes = []
        common_params = [configured_params, {'use_sim_time': False}]

        # 1. 添加所有的 Nav2 服务器节点
        nav_nodes.append(Node(
            package='nav2_controller', executable='controller_server', name='controller_server',
            output='screen', namespace=namespace_conf,
            parameters=common_params, remappings=tf_remappings + [('cmd_vel', 'cmd_vel_nav')]
        ))

        nav_nodes.append(Node(
            package='nav2_smoother', executable='smoother_server', name='smoother_server',
            output='screen', namespace=namespace_conf, parameters=common_params, remappings=tf_remappings
        ))

        nav_nodes.append(Node(
            package='nav2_planner', executable='planner_server', name='planner_server',
            output='screen', namespace=namespace_conf, parameters=common_params, remappings=tf_remappings
        ))

        nav_nodes.append(Node(
            package='nav2_behaviors', executable='behavior_server', name='behavior_server',
            output='screen', namespace=namespace_conf, parameters=common_params, remappings=tf_remappings
        ))

        nav_nodes.append(Node(
            package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
            output='screen', namespace=namespace_conf, parameters=common_params, remappings=tf_remappings
        ))

        nav_nodes.append(Node(
            package='nav2_waypoint_follower', executable='waypoint_follower', name='waypoint_follower',
            output='screen', namespace=namespace_conf, parameters=common_params, remappings=tf_remappings
        ))

        nav_nodes.append(Node(
            package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
            output='screen', namespace=namespace_conf, parameters=common_params,
            remappings=tf_remappings + [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]
        ))

        # 2. 将生命周期管理器单独拿出来
        lifecycle_manager_node = Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
            output='screen', namespace=namespace_conf,
            parameters=[
                {'use_sim_time': False},
                {'autostart': True},
                {'node_names': lifecycle_nodes}
            ],
            remappings=tf_remappings
        )

        # 3. 使用 TimerAction 延迟启动生命周期管理器 (比如延迟 8 秒)
        # 这给了 DDS 网络发现和其他节点初始化留出了充足的时间
        delayed_lifecycle_manager = TimerAction(
            period=8.0, 
            actions=[lifecycle_manager_node]
        )

        nav_nodes.append(delayed_lifecycle_manager)

        return GroupAction(nav_nodes)

    ld = LaunchDescription()
    ld.add_action(ns_arg)
    ld.add_action(create_nav_group(namespace_conf))

    return ld