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
    navsat_yaml = os.path.join(pkg_dir, "config", "navsat_transform.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    enable_ekf_local = LaunchConfiguration("enable_ekf_local")
    enable_navsat_transform = LaunchConfiguration("enable_navsat_transform")
    enable_datum_trigger = LaunchConfiguration("enable_datum_trigger")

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
        DeclareLaunchArgument(
            "enable_navsat_transform",
            default_value="true",
            description=(
                "Enable navsat_transform_node (GNSS -> cartesian odometry). "
                "wait_for_datum: true - stays silent until datum_trigger_node "
                "calls /datum."
            ),
        ),
        DeclareLaunchArgument(
            "enable_datum_trigger",
            default_value="true",
            description=(
                "Enable datum_trigger_node: calls /datum once RTK-fix + active "
                "UWB coincide (one registration per session)."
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

        # GNSS -> cartesian odometry. Fed with the LOCAL EKF's output on
        # purpose (not the global one): the global EKF is itself corrected by
        # GPS, so using its output here would create a feedback loop where a
        # new GPS fix gets partly interpreted through past GPS corrections.
        # The local EKF never sees GPS/UWB, so it's a clean reference.
        Node(
            package="robot_localization",
            executable="navsat_transform_node",
            name="navsat_transform_node",
            output="screen",
            parameters=[
                navsat_yaml,
                {"use_sim_time": use_sim_time},
            ],
            remappings=[
                ("imu", "imu/data"),
                ("gps/fix", "gnss"),
                ("odometry/filtered", "odometry/filtered_local"),
                ("odometry/gps", "odometry/gps"),
            ],
            condition=IfCondition(enable_navsat_transform),
        ),

        # Dynamic datum registration. No remappings needed: gnss, status,
        # uwb/pose and odometry/filtered already match the real topic names
        # unnamespaced (/gnss, /status, /uwb/pose, /odometry/filtered).
        Node(
            package="ekf_configuration",
            executable="datum_trigger_node",
            name="datum_trigger_node",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
            condition=IfCondition(enable_datum_trigger),
        ),
    ])
