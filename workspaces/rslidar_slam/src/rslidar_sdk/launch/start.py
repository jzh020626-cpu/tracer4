from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 获取rviz配置文件的路径
    rviz_config = get_package_share_directory('rslidar_sdk') + '/rviz/rviz2.rviz'

    # 定义一个rviz2节点
    rviz_node = Node(
        namespace='rviz2',
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        name='rviz2_node'
    )

    # 定义rslidar_sdk节点
    rslidar_node = Node(
        namespace='rslidar_sdk',
        package='rslidar_sdk',
        executable='rslidar_sdk_node',
        name='rslidar_sdk_node',
        output='screen'
    )

    # 定义一个static_transform_publisher节点
    static_transform_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_transform_publisher',
        arguments=[
            '0.2', '0', '0.15',  # x, y, z positions in meters
            '0', '0', '0', '1',  # qx, qy, qz, qw (quaternion for rotation)
            'tracer4/base_link', 'rslidar'  # parent frame_id, child frame_id
        ]
    )

    return LaunchDescription([
        rslidar_node,
       # rviz_node,
        static_transform_node
    ])
