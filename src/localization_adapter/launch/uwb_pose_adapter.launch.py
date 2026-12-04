from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    # --------------------
    # LaunchConfigurations (CLI-overridable)
    # --------------------
    use_sim_time = LaunchConfiguration("use_sim_time")

    input_point_topic = LaunchConfiguration("input_point_topic")
    input_quality_topic = LaunchConfiguration("input_quality_topic")

    global_frame = LaunchConfiguration("global_frame")
    base_frame = LaunchConfiguration("base_frame")

    quality_is_percentage = LaunchConfiguration("quality_is_percentage")
    sigma_xy_min = LaunchConfiguration("sigma_xy_min")
    sigma_xy_max = LaunchConfiguration("sigma_xy_max")
    sigma_z_scale = LaunchConfiguration("sigma_z_scale")
    quality_mapping = LaunchConfiguration("quality_mapping")

    pose_topic = LaunchConfiguration("pose_topic")

    # --------------------
    # Launch arguments
    # --------------------
    declare_args = [
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation clock if true.",
        ),

        DeclareLaunchArgument(
            "input_point_topic",
            default_value="/dwm1001_les_mode/tag/position",
            description="Input UWB tag position topic (geometry_msgs/PointStamped).",
        ),
        DeclareLaunchArgument(
            "input_quality_topic",
            default_value="/dwm1001_les_mode/tag/quality",
            description="Input UWB quality topic (e.g., std_msgs/Float64 or custom stamped).",
        ),

        DeclareLaunchArgument(
            "global_frame",
            default_value="map",
            description="Global reference frame for the produced pose (e.g., map).",
        ),
        DeclareLaunchArgument(
            "base_frame",
            default_value="base_link",
            description="Robot base frame id (e.g., base_link or base_footprint).",
        ),

        DeclareLaunchArgument(
            "quality_is_percentage",
            default_value="true",
            description="If true, quality is interpreted as [0..100]; otherwise [0..1].",
        ),
        DeclareLaunchArgument(
            "sigma_xy_min",
            default_value="0.20",
            description="Minimum XY sigma (meters) used for covariance generation.",
        ),
        DeclareLaunchArgument(
            "sigma_xy_max",
            default_value="1.00",
            description="Maximum XY sigma (meters) used for covariance generation.",
        ),
        DeclareLaunchArgument(
            "sigma_z_scale",
            default_value="2.0",
            description="Scale factor applied to Z sigma w.r.t. XY sigma.",
        ),
        DeclareLaunchArgument(
            "quality_mapping",
            default_value="log",
            description='Quality mapping function. Supported: "log" or "linear".',
        ),

        DeclareLaunchArgument(
            "pose_topic",
            default_value="/uwb/pose",
            description="Output pose topic published by the adapter.",
        ),
        DeclareLaunchArgument(
            "tag_frame",
            default_value="",
            description="Frame of the UWB tag on the robot (e.g. uwb_link): its offset from "
                        "base_frame is removed from the position. Empty: no correction.",
        ),
        DeclareLaunchArgument(
            "min_quality",
            default_value="-1.0",
            description="Drop fixes below this quality (input scale). Negative: keep all.",
        ),
    ]

    # --------------------
    # Node
    # --------------------
    node = Node(
        package="localization_adapter",
        executable="uwb_pose_adapter_node",
        name="uwb_pose_adapter_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,

                "input_point_topic": input_point_topic,
                "input_quality_topic": input_quality_topic,

                "global_frame": global_frame,
                "base_frame": base_frame,

                "quality_is_percentage": quality_is_percentage,
                "sigma_xy_min": sigma_xy_min,
                "sigma_xy_max": sigma_xy_max,
                "sigma_z_scale": sigma_z_scale,
                "quality_mapping": quality_mapping,

                "pose_topic": pose_topic,
                "tag_frame": LaunchConfiguration("tag_frame"),
                "min_quality": LaunchConfiguration("min_quality"),
            }
        ],
    )

    return LaunchDescription(declare_args + [node])