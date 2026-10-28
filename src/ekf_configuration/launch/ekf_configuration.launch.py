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
    enable_alignment = LaunchConfiguration("enable_alignment")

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
                "wait_for_datum: true - stays silent until uwb_gnss_alignment_node "
                "calls /datum."
            ),
        ),
        DeclareLaunchArgument(
            "enable_alignment",
            default_value="true",
            description=(
                "Enable uwb_gnss_alignment_node: estimates the UWB map <-> GNSS "
                "alignment over a stretch of trajectory, then calls /datum once "
                "(one registration per session). Also passes only RTK-fixed GNSS to "
                "navsat_transform_node and republishes the Xsens heading in the map frame."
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

        # GNSS -> cartesian odometry, output directly in the map frame. With a
        # manual datum (wait_for_datum: true) navsat_transform_node computes
        # its transform from the datum alone - the datum's lat/lon is its world
        # origin, the datum's heading its world X axis - and takes only the
        # world frame id (and the heading for the antenna offset) from this
        # odometry. So it is fed with the GLOBAL EKF, as in robot_localization's
        # dual_ekf_navsat_example: no feedback loop, and /odometry/gps lands in
        # the same frame as /uwb/pose. The GNSS input is the gated topic.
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
                ("gps/fix", "gnss/gated"),
                ("odometry/filtered", "odometry/filtered"),
                ("odometry/gps", "odometry/gps"),
            ],
            condition=IfCondition(enable_navsat_transform),
        ),

        # UWB <-> GNSS alignment and datum registration. No remappings needed:
        # gnss, uwb/pose, imu/data, gnss/gated, imu/data_map and datum already
        # match the real topic names unnamespaced.
        Node(
            package="ekf_configuration",
            executable="uwb_gnss_alignment_node",
            name="uwb_gnss_alignment_node",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
            condition=IfCondition(enable_alignment),
        ),
    ])
