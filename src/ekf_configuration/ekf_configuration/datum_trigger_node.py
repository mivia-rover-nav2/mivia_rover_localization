"""
Dynamic datum registration for navsat_transform_node.

navsat_transform_node is configured with
wait_for_datum: true, so it stays silent (publishes nothing) until this node
calls the /datum service. This avoids a static, hand-measured datum, which
would go silently stale whenever the UWB anchors are redeployed - the anchor
layout can change between experiments (not while the rover is running).

Trigger condition (both must hold at once, for a short debounce period):
  - /status (XsStatusWord, Xsens): rtk_status == 2 (RTK Fix)
  - /uwb/pose: received recently, with a good-enough covariance (i.e. the UWB
    is actively and confidently correcting the global EKF right now)

On trigger: calls /datum once, with the current GNSS position and the current
global EKF orientation as reference, then goes quiet for the rest of the
process lifetime - one registration per session, matching the fact that the
anchors don't move mid-run. If they do move mid-run, or datum was registered
against a bad UWB reading, restart the stack instead of expecting this node
to notice and re-trigger.

Known accepted trade-off: this trusts whatever the UWB says at the exact
trigger instant. If UWB has a systematic error at that spot/moment, that
error becomes a permanent bias for the rest of the session. No purely
automatic mechanism removes this risk entirely.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from geographic_msgs.msg import GeoPose, GeoPoint
from robot_localization.srv import SetDatum

try:
    from xsens_mti_ros2_driver.msg import XsStatusWord
except ImportError:  # pragma: no cover - only hit if xsens_mti_ros2_driver isn't built
    XsStatusWord = None


RTK_FIX = 2


class DatumTriggerNode(Node):

    def __init__(self):
        super().__init__("datum_trigger_node")

        self._declare_parameters()
        self._read_parameters()

        if XsStatusWord is None:
            self.get_logger().error(
                "xsens_mti_ros2_driver.msg.XsStatusWord not importable - "
                "is xsens_mti_ros2_driver built in this workspace? "
                "This node cannot function without it."
            )

        self._triggered = False

        # Debounce state
        self._rtk_fix_since = None      # rclpy Time, or None if not currently RTK-fixed
        self._last_uwb_stamp = None     # rclpy Time of the last good-enough /uwb/pose

        # Latest data needed at trigger time
        self._latest_gnss = None
        self._latest_odom = None

        best_effort_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.create_subscription(NavSatFix, "gnss", self._on_gnss, 10)
        self.create_subscription(Odometry, "odometry/filtered", self._on_odometry, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, "uwb/pose", self._on_uwb_pose, best_effort_qos
        )
        if XsStatusWord is not None:
            self.create_subscription(XsStatusWord, "status", self._on_status, 10)

        self._datum_client = self.create_client(SetDatum, "datum")

        self.create_timer(1.0, self._check_trigger)
        self.create_timer(self._status_log_period_s, self._log_waiting_status)

        self.get_logger().info(
            f"Waiting for rtk_status == {RTK_FIX} sustained "
            f"{self._rtk_debounce_s:.1f}s, with /uwb/pose fresher than "
            f"{self._uwb_freshness_timeout_s:.1f}s and sigma_xy <= "
            f"{self._uwb_max_sigma_xy:.3f} m, before calling /datum."
        )

    # ---- parameters ----

    def _declare_parameters(self):
        self.declare_parameter("rtk_debounce_s", 3.0)
        self.declare_parameter("uwb_freshness_timeout_s", 2.0)
        self.declare_parameter("uwb_max_sigma_xy", 0.15)
        self.declare_parameter("status_log_period_s", 10.0)

    def _read_parameters(self):
        self._rtk_debounce_s = self.get_parameter("rtk_debounce_s").value
        self._uwb_freshness_timeout_s = self.get_parameter("uwb_freshness_timeout_s").value
        self._uwb_max_sigma_xy = self.get_parameter("uwb_max_sigma_xy").value
        self._status_log_period_s = self.get_parameter("status_log_period_s").value

    # ---- subscriptions ----

    def _on_gnss(self, msg: NavSatFix):
        self._latest_gnss = msg

    def _on_odometry(self, msg: Odometry):
        self._latest_odom = msg

    def _on_uwb_pose(self, msg: PoseWithCovarianceStamped):
        sigma_xy = msg.pose.covariance[0] ** 0.5
        if sigma_xy <= self._uwb_max_sigma_xy:
            self._last_uwb_stamp = self.get_clock().now()

    def _on_status(self, msg):
        now = self.get_clock().now()
        if msg.rtk_status == RTK_FIX:
            if self._rtk_fix_since is None:
                self._rtk_fix_since = now
        else:
            self._rtk_fix_since = None

    # ---- trigger logic ----

    def _uwb_is_fresh(self) -> bool:
        if self._last_uwb_stamp is None:
            return False
        age_s = (self.get_clock().now() - self._last_uwb_stamp).nanoseconds * 1e-9
        return age_s <= self._uwb_freshness_timeout_s

    def _rtk_fix_is_stable(self) -> bool:
        if self._rtk_fix_since is None:
            return False
        held_s = (self.get_clock().now() - self._rtk_fix_since).nanoseconds * 1e-9
        return held_s >= self._rtk_debounce_s

    def _check_trigger(self):
        if self._triggered:
            return
        if not (self._rtk_fix_is_stable() and self._uwb_is_fresh()):
            return
        if self._latest_gnss is None or self._latest_odom is None:
            return

        self._triggered = True  # one-shot: never try again this session, success or not
        self._call_set_datum()

    def _call_set_datum(self):
        if not self._datum_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error(
                "/datum service not available - is navsat_transform_node running? "
                "Datum was NOT registered."
            )
            return

        geo_pose = GeoPose()
        geo_pose.position = GeoPoint(
            latitude=self._latest_gnss.latitude,
            longitude=self._latest_gnss.longitude,
            altitude=self._latest_gnss.altitude,
        )
        # Reuse the global EKF's current orientation as-is: with two_d_mode
        # true it already encodes just a yaw rotation, exactly what's needed
        # as the heading reference for the datum.
        geo_pose.orientation = self._latest_odom.pose.pose.orientation

        request = SetDatum.Request()
        request.geo_pose = geo_pose

        self.get_logger().info(
            f"Triggering datum registration: lat={geo_pose.position.latitude:.7f}, "
            f"lon={geo_pose.position.longitude:.7f}, alt={geo_pose.position.altitude:.2f}"
        )

        future = self._datum_client.call_async(request)
        future.add_done_callback(self._on_set_datum_response)

    def _on_set_datum_response(self, future):
        try:
            future.result()
            self.get_logger().info("Datum registered successfully.")
        except Exception as exc:  # noqa: BLE001 - just logging, not handling
            self.get_logger().error(f"/datum call failed: {exc}")

    def _log_waiting_status(self):
        if self._triggered:
            return
        self.get_logger().info(
            f"Still waiting for datum trigger conditions "
            f"(rtk_fix_stable={self._rtk_fix_is_stable()}, "
            f"uwb_fresh={self._uwb_is_fresh()})."
        )


def main(args=None):
    rclpy.init(args=args)
    node = DatumTriggerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
