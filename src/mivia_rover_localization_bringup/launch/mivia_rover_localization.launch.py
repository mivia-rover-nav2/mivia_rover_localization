#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Top-level bringup for Mivia Rover localization stack.

Includes:
- ekf_configuration (robot_localization EKF)
- localization_adapter (UWB pose adapter)
- madgwick_configuration (imu_filter_madgwick)
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, TextSubstitution


def generate_launch_description():
    # --------------------
    # Common args
    # --------------------
    use_sim_time = LaunchConfiguration("use_sim_time")

    enable_ekf = LaunchConfiguration("enable_ekf")
    enable_adapter = LaunchConfiguration("enable_adapter")
    enable_madgwick = LaunchConfiguration("enable_madgwick")

    # Adapter args (pass-through)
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

    # Magwicks args
    madgwick_imu_raw_topic = LaunchConfiguration("madgwick_imu_raw_topic")
    madgwick_mag_topic = LaunchConfiguration("madgwick_mag_topic")
    madgwick_imu_out_topic = LaunchConfiguration("madgwick_imu_out_topic")

    # --------------------
    # Resolve included launch paths
    # --------------------
    ekf_pkg_share = get_package_share_directory("ekf_configuration")
    ekf_launch_path = os.path.join(ekf_pkg_share, "launch", "ekf_configuration.launch.py")

    adapter_pkg_share = get_package_share_directory("localization_adapter")
    adapter_launch_path = os.path.join(adapter_pkg_share, "launch", "pose_adapter_uwb.launch.py")

    madgwick_pkg_share = get_package_share_directory("madgwick_configuration")
    madgwick_launch_path = os.path.join(madgwick_pkg_share, "launch", "madgwick_configuration.launch.py")


    # --------------------
    # Declarations
    # --------------------
    declare_args = [
        DeclareLaunchArgument(
            "use_sim_time",
            default_value=TextSubstitution(text="false"),
            description="Use simulation clock if true.",
        ),

        DeclareLaunchArgument(
            "enable_ekf",
            default_value=TextSubstitution(text="true"),
            description="Enable EKF (robot_localization).",
        ),
        DeclareLaunchArgument(
            "enable_adapter",
            default_value=TextSubstitution(text="true"),
            description="Enable UWB pose adapter.",
        ),
        DeclareLaunchArgument(
            "enable_madgwick",
            default_value=TextSubstitution(text="true"),
            description="Enable Madgwick IMU filter (imu_filter_madgwick).",
        ),

        DeclareLaunchArgument(
            "input_point_topic",
            default_value=TextSubstitution(text="/dwm1001_les_mode/tag/position"),
            description="Input UWB tag position topic (PointStamped).",
        ),
        DeclareLaunchArgument(
            "input_quality_topic",
            default_value=TextSubstitution(text="/dwm1001_les_mode/tag/quality"),
            description="Input UWB quality topic (Float64Stamped).",
        ),

        DeclareLaunchArgument("global_frame", default_value=TextSubstitution(text="map")),
        DeclareLaunchArgument("base_frame", default_value=TextSubstitution(text="base_link")),
        
        DeclareLaunchArgument("quality_is_percentage", default_value=TextSubstitution(text="true")),
        DeclareLaunchArgument("sigma_xy_min", default_value=TextSubstitution(text="0.05")),
        DeclareLaunchArgument("sigma_xy_max", default_value=TextSubstitution(text="0.50")),
        DeclareLaunchArgument("sigma_z_scale", default_value=TextSubstitution(text="2.0")),
        DeclareLaunchArgument(
            "quality_mapping",
            default_value=TextSubstitution(text="log"),
            description='Quality mapping: "log" or "linear".',
        ),

        DeclareLaunchArgument("pose_topic", default_value=TextSubstitution(text="/uwb/pose")),

        # Madgwick remaps (parametric)
        DeclareLaunchArgument(
            "madgwick_imu_raw_topic",
            default_value=TextSubstitution(text="/zed/zed_node/imu/data_raw"),
            description="Input raw IMU topic for Madgwick (sensor_msgs/Imu).",
        ),
        DeclareLaunchArgument(
            "madgwick_mag_topic",
            default_value=TextSubstitution(text="/zed/zed_node/imu/mag"),
            description="Input magnetometer topic for Madgwick (sensor_msgs/MagneticField).",
        ),
        DeclareLaunchArgument(
            "madgwick_imu_out_topic",
            default_value=TextSubstitution(text="/imu/data_madgwick"),
            description="Output filtered IMU topic from Madgwick (sensor_msgs/Imu).",
        ),
    ]

    # --------------------
    # Include EKF launch
    # --------------------
    include_ekf = [
        LogInfo(msg="[localization_bringup] Including EKF launch..."),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ekf_launch_path),
            condition=IfCondition(enable_ekf),
            launch_arguments={
                "use_sim_time": use_sim_time,
            }.items(),
        ),
    ]

    # --------------------
    # Include adapter launch
    # --------------------
    include_adapter = [
        LogInfo(msg="[localization_bringup] Including UWB pose adapter launch..."),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(adapter_launch_path),
            condition=IfCondition(enable_adapter),
            launch_arguments={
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
            }.items(),
        ),
    ]

    # --------------------
    # Include Madgwick launch
    # --------------------
    include_madgwick = [
        LogInfo(msg="[localization_bringup] Including Madgwick IMU filter launch..."),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(madgwick_launch_path),
            condition=IfCondition(enable_madgwick),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "imu_raw_topic": madgwick_imu_raw_topic,
                "mag_topic": madgwick_mag_topic,
                "imu_out_topic": madgwick_imu_out_topic,
            }.items(),
        ),
    ]

    return LaunchDescription(
        declare_args +
        include_madgwick +
        include_ekf +
        include_adapter
    )
