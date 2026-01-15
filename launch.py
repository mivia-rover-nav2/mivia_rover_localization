from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Declare launch arguments for initial position
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "init_x",
            default_value="0.0",
            description="Initial X position of the robot in map frame",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "init_y",
            default_value="0.0",
            description="Initial Y position of the robot in map frame",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "init_z",
            default_value="0.0",
            description="Initial Z position of the robot in map frame",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "init_qx",
            default_value="0.0",
            description="Initial quaternion X (roll component)",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "init_qy",
            default_value="0.0",
            description="Initial quaternion Y (pitch component)",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "init_qz",
            default_value="0.0",
            description="Initial quaternion Z (yaw component)",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "init_qw",
            default_value="1.0",
            description="Initial quaternion W (rotation component)",
        )
    )

    # Get launch configuration values
    init_x = LaunchConfiguration("init_x")
    init_y = LaunchConfiguration("init_y")
    init_z = LaunchConfiguration("init_z")
    init_qx = LaunchConfiguration("init_qx")
    init_qy = LaunchConfiguration("init_qy")
    init_qz = LaunchConfiguration("init_qz")
    init_qw = LaunchConfiguration("init_qw")

    # Static transform publisher: map -> odom with initial position
    static_transform_publisher = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            "--x", init_x,
            "--y", init_y,
            "--z", init_z,
            "--qx", init_qx,
            "--qy", init_qy,
            "--qz", init_qz,
            "--qw", init_qw,
            "--frame-id", "map",
            "--child-frame-id", "odom",
        ],
        output="screen",
    )

    nodes = [
        static_transform_publisher,
    ]

    return LaunchDescription(declared_arguments + nodes)
