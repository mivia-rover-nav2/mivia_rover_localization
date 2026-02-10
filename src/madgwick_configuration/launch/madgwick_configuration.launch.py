#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory("madgwick_configuration"), "config")

    use_sim_time = LaunchConfiguration("use_sim_time")
    imu_raw_topic = LaunchConfiguration("imu_raw_topic")
    mag_topic = LaunchConfiguration("mag_topic")
    imu_out_topic = LaunchConfiguration("imu_out_topic")

    declare_args = [
        DeclareLaunchArgument(
            "use_sim_time",
            default_value=TextSubstitution(text="false"),
            description="Use simulation clock if true.",
        ),
        DeclareLaunchArgument(
            "imu_raw_topic",
            default_value=TextSubstitution(text="/zed/zed_node/imu/data_raw"),
            description="Input raw IMU topic (sensor_msgs/Imu).",
        ),
        DeclareLaunchArgument(
            "mag_topic",
            default_value=TextSubstitution(text="/zed/zed_node/imu/mag"),
            description="Input magnetometer topic (sensor_msgs/MagneticField).",
        ),
        DeclareLaunchArgument(
            "imu_out_topic",
            default_value=TextSubstitution(text="/imu/data_madgwick"),
            description="Output filtered IMU topic (sensor_msgs/Imu).",
        ),
    ]

    node = Node(
        package="imu_filter_madgwick",
        executable="imu_filter_madgwick_node",
        name="imu_filter",
        output="screen",
        parameters=[
            os.path.join(config_dir, "imu_filter.yaml"),
            {"use_sim_time": use_sim_time},
        ],
        remappings=[
            ("imu/data_raw", imu_raw_topic),
            ("imu/mag", mag_topic),
            ("imu/data", imu_out_topic),
        ],
    )

    return LaunchDescription(declare_args + [node])
