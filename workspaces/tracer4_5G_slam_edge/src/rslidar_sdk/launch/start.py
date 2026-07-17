
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def launch_setup(context, *args, **kwargs):
    robot_ns = LaunchConfiguration("robot_ns").perform(context)
    config_path = LaunchConfiguration("config_path").perform(context)

    # topics
    rslidar_points = f"/{robot_ns}/rslidar_points"
    scan_topic = f"/{robot_ns}/scan"

    # frames (NO leading slash in TF frame id)
    base_link = f"{robot_ns}/base_link"
    laser_link = f"{robot_ns}/laser_link"

    nodes = []

    nodes.append(
        Node(
            namespace=robot_ns,
            package="rslidar_sdk",
            executable="rslidar_sdk_node",
            name="rslidar_sdk_node",
            output="screen",
            parameters=[{"config_path": config_path}],
            remappings=[
                ("rslidar_points", rslidar_points),
                ("/rslidar_points", rslidar_points),
            ],
        )
    )

    nodes.append(
        Node(
            namespace=robot_ns,
            package="pointcloud_to_laserscan",
            executable="pointcloud_to_laserscan_node",
            name="pointcloud_to_laserscan",
            output="screen",
            remappings=[
                ("cloud_in", rslidar_points),
                ("scan", scan_topic),
            ],
            parameters=[{
                "target_frame": laser_link,
                "transform_tolerance": 0.05,
                "min_height": 0.2,
                "max_height": 2.0,
                "angle_min": -3.141592653589793,
                "angle_max":  3.141592653589793,
                "angle_increment": 0.2 / 180.0 * 3.141592653589793,
                "scan_time": 0.1,
                "range_min": 0.2,
                "range_max": 50.0,
                "use_inf": True,
                "inf_epsilon": 1.0,
            }],
        )
    )

    nodes.append(
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name=f"{robot_ns}_base_to_laser",
            output="screen",
            arguments=[
                "0.2", "0.0", "0.15",
                "0.0", "0.0", "0.0", "1.0",
                base_link, laser_link,
            ],
        )
    )

    return nodes


def generate_launch_description():
    pkg_share = get_package_share_directory("rslidar_sdk")
    default_config = pkg_share + "/config.yaml"

    return LaunchDescription([
        DeclareLaunchArgument(
            "robot_ns",
            default_value=TextSubstitution(text="tracer4"),
            description="Robot namespace, e.g. tracer1/tracer2/tracer3",
        ),
        DeclareLaunchArgument(
            "config_path",
            default_value=TextSubstitution(text=default_config),
            description="Path to rslidar_sdk config yaml",
        ),
        OpaqueFunction(function=launch_setup),
    ])
