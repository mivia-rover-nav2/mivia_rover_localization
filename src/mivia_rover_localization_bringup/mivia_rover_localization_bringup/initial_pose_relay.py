"""Relay /initialpose into the LiDAR localization's frame.

lidar_localization_ros2 accepts an initial pose only in its global frame
(`lidar_map`), while RViz's "2D Pose Estimate" publishes in RViz's fixed frame
(`map` on the rover). This node transforms every /initialpose into `lidar_map`
with TF (map -> lidar_map is static) and republishes it on the localization's
input topic, so the operator can click in whatever frame RViz shows.

Parameters:
  input_topic   (default /initialpose)
  output_topic  (default /lidar_localization/initialpose)
  target_frame  (default lidar_map)
"""
import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def transform_pose_2d(msg, tf, target_frame):
    """Planar transform of a PoseWithCovarianceStamped (x, y, yaw; z kept)."""
    t = tf.transform.translation
    tyaw = _yaw(tf.transform.rotation)
    c, s = math.cos(tyaw), math.sin(tyaw)
    p = msg.pose.pose.position
    out = PoseWithCovarianceStamped()
    out.header.stamp = msg.header.stamp
    out.header.frame_id = target_frame
    out.pose.pose.position.x = t.x + c * p.x - s * p.y
    out.pose.pose.position.y = t.y + s * p.x + c * p.y
    out.pose.pose.position.z = p.z
    yaw = _yaw(msg.pose.pose.orientation) + tyaw
    out.pose.pose.orientation.z = math.sin(yaw / 2.0)
    out.pose.pose.orientation.w = math.cos(yaw / 2.0)
    # Rotate the x/y block of the covariance; keep the rest.
    cov = list(msg.pose.covariance)
    sxx, sxy, syy = cov[0], cov[1], cov[7]
    cov[0] = c * c * sxx - 2 * c * s * sxy + s * s * syy
    cov[7] = s * s * sxx + 2 * c * s * sxy + c * c * syy
    cov[1] = cov[6] = c * s * (sxx - syy) + (c * c - s * s) * sxy
    out.pose.covariance = cov
    return out


class InitialPoseRelay(Node):
    def __init__(self):
        super().__init__("initial_pose_relay")
        self.target_frame = self.declare_parameter("target_frame", "lidar_map").value
        input_topic = self.declare_parameter("input_topic", "/initialpose").value
        output_topic = self.declare_parameter(
            "output_topic", "/lidar_localization/initialpose").value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, output_topic, 10)
        self.create_subscription(PoseWithCovarianceStamped, input_topic, self.on_pose, 10)
        self.get_logger().info(f"{input_topic} -> {output_topic} in frame '{self.target_frame}'")

    def on_pose(self, msg):
        source = msg.header.frame_id or self.target_frame
        if source == self.target_frame:
            self.pub.publish(msg)
            return
        try:
            tf = self.tf_buffer.lookup_transform(
                self.target_frame, source, Time(), timeout=Duration(seconds=1.0))
        except TransformException as exc:
            self.get_logger().warn(f"initial pose in '{source}' dropped: {exc}")
            return
        out = transform_pose_2d(msg, tf, self.target_frame)
        self.pub.publish(out)
        p = out.pose.pose.position
        self.get_logger().info(
            f"initial pose from '{source}' -> {self.target_frame}: "
            f"x {p.x:.2f} y {p.y:.2f} yaw {math.degrees(_yaw(out.pose.pose.orientation)):.1f} deg")


def main(args=None):
    rclpy.init(args=args)
    node = InitialPoseRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
