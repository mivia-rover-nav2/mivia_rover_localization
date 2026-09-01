from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_dir = get_package_share_directory("ekf_configuration")
    ekf_yaml = os.path.join(pkg_dir, "config", "ekf.yaml")
    ekf_local_yaml = os.path.join(pkg_dir, "config", "ekf_local.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    enable_ekf_local = LaunchConfiguration("enable_ekf_local")

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation clock if true",
        ),
        DeclareLaunchArgument(
            "enable_ekf_local",
            default_value="true",
            description=(
                "Enable the local EKF (world_frame: odom, no absolute sources). "
                "Feeds navsat_transform_node; does not publish tf (the diff_drive "
                "controller already publishes odom->base_footprint)."
            ),
        ),

        # Global EKF (existing): world_frame=map, fuses UWB (+ soon GPS).
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[
                ekf_yaml,
                {"use_sim_time": use_sim_time},
            ],
        ),

        # Local EKF (new): world_frame=odom, no absolute sources, publish_tf=false.
        # Remapped so it never collides with the global instance's default topics.
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node_local",
            output="screen",
            parameters=[
                ekf_local_yaml,
                {"use_sim_time": use_sim_time},
            ],
            remappings=[
                ("odometry/filtered", "odometry/filtered_local"),
                ("accel/filtered", "accel/filtered_local"),
                ("set_pose", "set_pose_local"),
            ],
            condition=IfCondition(enable_ekf_local),
        ),
    ])
