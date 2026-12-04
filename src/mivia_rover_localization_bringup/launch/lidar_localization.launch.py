"""
LiDAR localization for the Mivia Rover (lidar_localization_ros2, NDT on a GLIM map).

Starts:
- lidar_localization_node (lifecycle, activated by start_lifecycle_node.py):
  /velodyne_points + map -> /pcl_pose (base_link in `lidar_map`), no TF;
  Topics: /pcl_pose (pose_topic), /alignment_status, /lidar_localization/initial_map
  (the loaded map, for RViz), /lidar_localization/path;
- static_transform_publisher map -> lidar_map, read from map_to_lidar_map.yaml
  (from compare_uwb.py), so the EKF can bring /pcl_pose into `map`.

- initial_pose_relay: /initialpose (RViz "2D Pose Estimate", in any frame TF
  knows, e.g. `map`) -> `lidar_map` -> /lidar_localization/initialpose, the
  node's input (it accepts only poses in its own global frame).

Arguments:
  map_path              .pcd map (default ~/mivia_rover_maps/lab/map.pcd)
  params_file           node parameters (default config/lidar_localization.yaml)
  map_to_lidar_map_file static transform (default config/map_to_lidar_map.yaml)
  cloud_topic           default /velodyne_points
  pose_topic            output, default /pcl_pose (the EKF's pose1). Use another
                        name (e.g. /pcl_pose_test) to run it next to the EKF
                        before map_to_lidar_map.yaml is calibrated.
  use_sim_time          default false
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = "mivia_rover_localization_bringup"


def _nodes(context):
    share = get_package_share_directory(PKG)
    map_path = os.path.expanduser(LaunchConfiguration("map_path").perform(context))
    params_file = LaunchConfiguration("params_file").perform(context) or os.path.join(
        share, "config", "lidar_localization.yaml")
    tf_file = LaunchConfiguration("map_to_lidar_map_file").perform(context) or os.path.join(
        share, "config", "map_to_lidar_map.yaml")
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"

    actions = []
    if not os.path.isfile(map_path):
        actions.append(LogInfo(msg=f"[lidar_localization] WARNING: map not found: {map_path}"))

    with open(tf_file, encoding="utf-8") as f:
        tf = yaml.safe_load(f) or {}
    values = {k: float(tf.get(k, 0.0)) for k in ("x", "y", "z", "yaw", "pitch", "roll")}
    if not any(values.values()):
        actions.append(LogInfo(
            msg=f"[lidar_localization] WARNING: {tf_file} is the identity (not calibrated)"))

    actions.append(Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_to_lidar_map_tf",
        arguments=[
            "--x", str(values["x"]), "--y", str(values["y"]), "--z", str(values["z"]),
            "--yaw", str(values["yaw"]), "--pitch", str(values["pitch"]),
            "--roll", str(values["roll"]),
            "--frame-id", "map", "--child-frame-id", "lidar_map",
        ],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    ))
    actions.append(Node(
        package="lidar_localization_ros2",
        executable="lidar_localization_node",
        name="lidar_localization",
        parameters=[
            params_file,
            {"map_path": map_path, "use_sim_time": use_sim_time},
        ],
        remappings=[
            ("/cloud", LaunchConfiguration("cloud_topic").perform(context)),
            ("/initialpose", "/lidar_localization/initialpose"),
            ("/pcl_pose", LaunchConfiguration("pose_topic").perform(context)),
            # Generic names moved out of the way: on the rover /map is Nav2's
            # OccupancyGrid, while this node subscribes a PointCloud2 there.
            ("/map", "/lidar_localization/map"),
            ("/initial_map", "/lidar_localization/initial_map"),
            ("/path", "/lidar_localization/path"),
        ],
        output="screen",
    ))
    # /initialpose (RViz, any frame) -> lidar_map -> the node above.
    actions.append(Node(
        package=PKG,
        executable="initial_pose_relay",
        name="lidar_initial_pose_relay",
        parameters=[{
            "use_sim_time": use_sim_time,
            "input_topic": "/initialpose",
            "output_topic": "/lidar_localization/initialpose",
            "target_frame": "lidar_map",
        }],
        output="screen",
    ))
    actions.append(Node(
        package="lidar_localization_ros2",
        executable="start_lifecycle_node.py",
        arguments=["lidar_localization"],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("map_path", default_value="~/mivia_rover_maps/lab/map.pcd",
                              description="GLIM map (.pcd) to localize in."),
        DeclareLaunchArgument("params_file", default_value="",
                              description="lidar_localization_ros2 parameters (default: package config)."),
        DeclareLaunchArgument("map_to_lidar_map_file", default_value="",
                              description="Static transform map -> lidar_map (default: package config)."),
        DeclareLaunchArgument("cloud_topic", default_value="/velodyne_points"),
        DeclareLaunchArgument("pose_topic", default_value="/pcl_pose",
                              description="Output pose topic (the EKF reads /pcl_pose)."),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=_nodes),
    ])
