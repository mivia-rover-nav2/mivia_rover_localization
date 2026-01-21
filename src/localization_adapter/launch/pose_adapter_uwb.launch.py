from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # --- LaunchConfigurations (CLI-overridable) ---
    use_sim_time = LaunchConfiguration("use_sim_time")

    input_point_topic = LaunchConfiguration("input_point_topic")
    input_quality_topic = LaunchConfiguration("input_quality_topic")

    global_frame = LaunchConfiguration("global_frame")
    base_frame = LaunchConfiguration("base_frame")
    tag_frame = LaunchConfiguration("tag_frame")

    tag_offset_x = LaunchConfiguration("tag_offset_x")
    tag_offset_y = LaunchConfiguration("tag_offset_y")
    tag_offset_z = LaunchConfiguration("tag_offset_z")

    quality_is_percentage = LaunchConfiguration("quality_is_percentage")
    sigma_xy_min = LaunchConfiguration("sigma_xy_min")
    sigma_xy_max = LaunchConfiguration("sigma_xy_max")
    sigma_z_scale = LaunchConfiguration("sigma_z_scale")
    quality_mapping = LaunchConfiguration("quality_mapping")

    pose_topic = LaunchConfiguration("pose_topic")

    return LaunchDescription([
        # --------------------
        # Args (defaults = quelli del tuo nodo / vecchio launch)
        # --------------------
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation clock if true.",
        ),

        DeclareLaunchArgument(
            "input_point_topic",
            default_value="/dwm_les_publisher/tag/position",
            description="Input UWB tag position topic (PointStamped).",
        ),
        DeclareLaunchArgument(
            "input_quality_topic",
            default_value="/dwm_les_publisher/tag/quality",
            description="Input UWB quality topic (Float64Stamped).",
        ),

        DeclareLaunchArgument("global_frame", default_value="map"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("tag_frame", default_value="uwb_tag"),

        DeclareLaunchArgument("tag_offset_x", default_value="0.12"),
        DeclareLaunchArgument("tag_offset_y", default_value="0.0"),
        DeclareLaunchArgument("tag_offset_z", default_value="0.05"),

        DeclareLaunchArgument("quality_is_percentage", default_value="true"),
        DeclareLaunchArgument("sigma_xy_min", default_value="0.20"),
        DeclareLaunchArgument("sigma_xy_max", default_value="1.00"),
        DeclareLaunchArgument("sigma_z_scale", default_value="2.0"),
        DeclareLaunchArgument(
            "quality_mapping",
            default_value="log",
            description='Quality mapping: "log" or "linear".',
        ),

        DeclareLaunchArgument("pose_topic", default_value="/uwb/pose"),

        # --------------------
        # Node
        # --------------------
        Node(
            package="localization_adapter",
            executable="pose_adapter_uwb_node",
            name="pose_adapter_uwb_node",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,

                "input_point_topic": input_point_topic,
                "input_quality_topic": input_quality_topic,

                "global_frame": global_frame,
                "base_frame": base_frame,
                "tag_frame": tag_frame,

                "tag_offset_x": tag_offset_x,
                "tag_offset_y": tag_offset_y,
                "tag_offset_z": tag_offset_z,

                "quality_is_percentage": quality_is_percentage,
                "sigma_xy_min": sigma_xy_min,
                "sigma_xy_max": sigma_xy_max,
                "sigma_z_scale": sigma_z_scale,
                "quality_mapping": quality_mapping,

                "pose_topic": pose_topic,
            }],
        ),
    ])
