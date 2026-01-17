#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from __future__ import annotations

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, PointStamped
from tf2_ros import StaticTransformBroadcaster
from message_filters import Subscriber, ApproximateTimeSynchronizer

from dwm1001_msg.msg import Float64Stamped


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


class PoseAdapterNode(Node):
    """
        UWB Pose Adapter Node. Its role is to convert UWB tag position + quality
        into a PoseWithCovarianceStamped message, suitable for localization fusion.
        It can also apply a tag offset in the base frame, and optionally use yaw
        from an odometry source.

        Subscribed topics:
            - PointStamped: UWB tag position in global frame
            - Float64Stamped: UWB tag quality (0-100%)
        Published topics:
            - PoseWithCovarianceStamped: adapted UWB pose with covariance
    """

    def __init__(self) -> None:
        super().__init__("pose_adapter_uwb_node")

        # --------------------
        # Parameters
        # --------------------
        self.declare_parameter("input_point_topic", "/dwm_les_publisher/tag/position")
        self.declare_parameter("input_quality_topic", "/dwm_les_publisher/tag/quality")

        self.declare_parameter("global_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("tag_frame", "uwb_tag")

        # Tag offset in base frame
        self.declare_parameter("tag_offset_x", 0.0)
        self.declare_parameter("tag_offset_y", 0.0)
        self.declare_parameter("tag_offset_z", 0.0)

        # Quality -> sigma (meters)
        self.declare_parameter("quality_is_percentage", True)
        self.declare_parameter("sigma_xy_min", 0.05)
        self.declare_parameter("sigma_xy_max", 0.50)
        self.declare_parameter("sigma_z_scale", 2.0)
        self.declare_parameter("quality_mapping", "log")  # "log" or "linear"

        # Output
        self.declare_parameter("pose_topic", "/uwb/pose")

        # --------------------
        # Load parameters
        # --------------------
        self.global_frame = str(self.get_parameter("global_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.tag_frame = str(self.get_parameter("tag_frame").value)

        self.tag_offset = (
            float(self.get_parameter("tag_offset_x").value),
            float(self.get_parameter("tag_offset_y").value),
            float(self.get_parameter("tag_offset_z").value),
        )

        self.quality_is_percentage = bool(self.get_parameter("quality_is_percentage").value)
        self.sigma_xy_min = float(self.get_parameter("sigma_xy_min").value)
        self.sigma_xy_max = float(self.get_parameter("sigma_xy_max").value)
        self.sigma_z_scale = float(self.get_parameter("sigma_z_scale").value)
        self.quality_mapping = str(self.get_parameter("quality_mapping").value).strip().lower()

        # --------------------
        # Publisher
        # --------------------
        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            str(self.get_parameter("pose_topic").value),
            10
        )

        # --------------------
        # Static TF base_link -> uwb_tag
        # --------------------
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._publish_static_tag_tf()

        # --------------------
        # Sync UWB position + quality
        # --------------------
        point_topic = str(self.get_parameter("input_point_topic").value)
        qual_topic = str(self.get_parameter("input_quality_topic").value)

        self.point_sub = Subscriber(self, PointStamped, point_topic)
        self.qual_sub = Subscriber(self, Float64Stamped, qual_topic)

        self.sync = ApproximateTimeSynchronizer(
            [self.point_sub, self.qual_sub],
            queue_size=30,
            slop=0.05,
        )
        self.sync.registerCallback(self._synced_cb)

        self.get_logger().info("PoseAdapterNode: subscribed topics:")
        self.get_logger().info(f"  in point:   {point_topic}")
        self.get_logger().info(f"  in quality: {qual_topic}")
        # --------------------
        self.get_logger().info("PoseAdapterNode: parameters:")
        self.get_logger().info(f"  out pose:   {self.get_parameter('pose_topic').value}")
        self.get_logger().info(f"  global frame: {self.global_frame}")
        self.get_logger().info(f"  base frame:   {self.base_frame}")
        self.get_logger().info(f"  tag frame:    {self.tag_frame}")

    def _publish_static_tag_tf(self) -> None:
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.base_frame
        t.child_frame_id = self.tag_frame
        t.transform.translation.x = self.tag_offset[0]
        t.transform.translation.y = self.tag_offset[1]
        t.transform.translation.z = self.tag_offset[2]
        t.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(t)


    def _quality_to_sigma_xy(self, q_raw: float) -> float:
        if self.quality_is_percentage:
            q = clamp(q_raw / 100.0, 0.0, 1.0)
        else:
            q = clamp(q_raw, 0.0, 1.0)

        if self.quality_mapping == "linear":
            sigma = self.sigma_xy_max - q * (self.sigma_xy_max - self.sigma_xy_min)
        else:
            ratio = self.sigma_xy_min / max(self.sigma_xy_max, 1e-9)
            sigma = self.sigma_xy_max * (ratio ** q)

        return clamp(sigma, self.sigma_xy_min, self.sigma_xy_max)

    def _synced_cb(self, point_msg: PointStamped, quality_msg: Float64Stamped) -> None:
        stamp = point_msg.header.stamp

        # Tag position (already in map)
        x_tag = float(point_msg.point.x)
        y_tag = float(point_msg.point.y)
        z_tag = float(point_msg.point.z)

        # Covariance
        sigma_xy = self._quality_to_sigma_xy(float(quality_msg.value))
        sigma_z = sigma_xy * self.sigma_z_scale

        cov = [0.0] * 36
        cov[0] = sigma_xy ** 2
        cov[7] = sigma_xy ** 2
        cov[14] = sigma_z ** 2
        cov[21] = 0.00001        # Covariance on roll -> REMBEMBER TO UPDATE PROPERLY WHEN THIS INFORMATION WILL BE AVAILABLE
        cov[28] = 0.00001        # Covariance on pitch -> REMBEMBER TO UPDATE PROPERLY WHEN THIS INFORMATION WILL BE AVAILABLE
        cov[35] = 0.00001        # Covariance on yaw -> REMBEMBER TO UPDATE PROPERLY WHEN THIS INFORMATION WILL BE AVAILABLE

        # Output pose
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.global_frame
        pose.pose.pose.position.x = x_tag
        pose.pose.pose.position.y = y_tag
        pose.pose.pose.position.z = z_tag
        pose.pose.pose.orientation.w = 1.0       # No orientation information from UWB tag
        pose.pose.covariance = cov

        self.pose_pub.publish(pose)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PoseAdapterNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()




if __name__ == "__main__":
    main()
