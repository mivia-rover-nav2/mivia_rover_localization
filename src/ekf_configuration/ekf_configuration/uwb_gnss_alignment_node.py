"""
Automatic UWB map <-> GNSS alignment and datum registration.

The UWB map frame is defined by the anchor layout, which changes between
experiments, so its origin and orientation relative to the Earth are unknown.
This node estimates them from a stretch of trajectory seen by both systems
and hands navsat_transform_node the matching datum, so that /odometry/gps comes
out directly in the map frame:

  1. Collects matched pairs: each GNSS fix accurate enough (horizontal sigma
     <= gnss_max_sigma_alignment) is paired with the UWB position interpolated
     at the same instant. A pair is kept only after the rover has moved
     min_pair_spacing since the previous one, so standing still adds nothing.
  2. Once the pairs span min_path_length, fits u = R(theta) g + t
     (ekf_configuration.alignment) and accepts it only if the residuals are
     consistent with the stated GNSS/UWB accuracy (normalized residual), stay
     below an absolute sanity bound, and the angle uncertainty is small enough;
     otherwise keeps collecting (oldest pairs drop out after max_pairs).
  3. Calls /datum with the lat/lon of the map origin and the ENU heading of the
     map's X axis - what navsat_transform_node expects (its world origin and
     X axis). One registration per session, as the anchors don't move mid-run.

The alignment may use float solutions (they are only accepted when accurate
enough), but what is fused is stricter. The node gates the GNSS fed to
navsat_transform_node (republished on gnss/gated): nothing goes through until
the datum is registered, then only fixes taken while the Xsens reports an RTK
fix: the latest /status must say rtk_status == 2 (the first non-fix status
closes the gate) and be at most rtk_status_timeout_s old (in case /status
stops). Holding
the GNSS back matters: with wait_for_datum and no datum parameter,
navsat_transform_node starts from a datum at lat/lon 0/0 and would publish
nonsense meanwhile.

The gated fixes carry frame_id = gnss_frame_id (the antenna link in the URDF:
the Xsens labels them with its own IMU frame, but the position is the
antenna's), so navsat_transform_node moves them to base_link. They are held
back while that frame is missing from TF: navsat_transform_node publishes a
position of (0, 0) when its TF lookups fail, which the EKF would fuse.

After the alignment, the Xsens orientation (ENU-referenced) is republished on
imu/data_map rotated by theta, i.e. referenced to the map frame, for the
global EKF. Before it, nothing is published there, so the global EKF only
integrates angular rates, as without GNSS.

Known approximation: the UWB tag (~12 cm ahead of base_link) and the GNSS
antenna (~9 cm behind and left) are not the same point. The offset is well
inside the residual threshold; it only matters for very curvy tracks.
"""

from collections import deque
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from geographic_msgs.msg import GeoPose, GeoPoint
from robot_localization.srv import SetDatum

try:
    from xsens_mti_ros2_driver.msg import XsStatusWord
except ImportError:  # pragma: no cover - only hit if xsens_mti_ros2_driver isn't built
    XsStatusWord = None

from ekf_configuration.alignment import (
    fit_rigid_2d,
    geodetic_to_enu,
    map_origin_datum,
    path_length,
)


RTK_FIX = 2


def _stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def _quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


class UwbGnssAlignmentNode(Node):

    def __init__(self):
        super().__init__("uwb_gnss_alignment_node")

        self._declare_parameters()
        self._read_parameters()

        # Recent UWB samples: (t, x, y, sigma_xy). ~6 s at 10 Hz is plenty to
        # bracket a GNSS stamp.
        self._uwb = deque(maxlen=64)
        # GNSS fixes waiting for the UWB sample that follows them: (t, msg, sigma_h)
        self._pending_gnss = deque(maxlen=20)
        # Matched pairs: (lat, lon, alt, x_map, y_map, sigma)
        self._pairs = deque(maxlen=self._max_pairs)
        self._reference = None   # (lat0, lon0, alt0) of the ENU frame used for the fit
        self._last_pair_enu = None
        self._result = None      # accepted AlignmentResult, or None
        self._datum = None       # (lat, lon, alt, heading) to register, once accepted
        self._datum_registered = False
        self._datum_call = None  # in-flight /datum future
        self._yaw_quat = None    # rotation ENU -> map applied to the Xsens orientation
        self._last_reject_reason = "no GNSS fix accurate enough yet"
        self._antenna_tf_ok = False
        self._last_rtk_fix = None  # rclpy Time of the last /status reporting an RTK fix

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        best_effort_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.create_subscription(NavSatFix, "gnss", self._on_gnss, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, "uwb/pose", self._on_uwb_pose, best_effort_qos
        )
        self.create_subscription(Imu, "imu/data", self._on_imu, 50)
        if XsStatusWord is not None:
            self.create_subscription(XsStatusWord, "status", self._on_status, 10)
        else:
            self.get_logger().error(
                "xsens_mti_ros2_driver.msg.XsStatusWord not importable - is "
                "xsens_mti_ros2_driver built in this workspace? Without it the RTK "
                "status is unknown and no GNSS will ever be fused."
            )

        self._gnss_pub = self.create_publisher(NavSatFix, "gnss/gated", 10)
        self._imu_pub = self.create_publisher(Imu, "imu/data_map", 50)
        self._datum_client = self.create_client(SetDatum, "datum")

        self.create_timer(1.0, self._ensure_datum)
        self.create_timer(self._status_log_period_s, self._log_status)

        self.get_logger().info(
            f"Collecting UWB-GNSS pairs (GNSS sigma <= {self._gnss_max_sigma_alignment:.2f} m, "
            f"UWB sigma <= {self._uwb_max_sigma_xy:.2f} m) until they span "
            f"{self._min_path_length:.1f} m; accepting a fit with residuals <= "
            f"{self._max_normalized_residual:.1f}x the stated accuracy (and <= "
            f"{self._max_rms_residual:.2f} m per axis) and sigma_theta <= "
            f"{self._max_sigma_theta_deg:.1f} deg."
        )

    # ---- parameters ----

    def _declare_parameters(self):
        # Pair collection
        self.declare_parameter("gnss_max_sigma_alignment", 0.5)
        self.declare_parameter("uwb_max_sigma_xy", 0.15)
        self.declare_parameter("max_pair_dt", 0.1)
        self.declare_parameter("min_pair_spacing", 0.2)
        self.declare_parameter("max_pairs", 600)
        # Fit acceptance
        self.declare_parameter("min_path_length", 10.0)
        self.declare_parameter("max_normalized_residual", 2.0)
        self.declare_parameter("max_rms_residual", 1.0)
        self.declare_parameter("max_sigma_theta_deg", 2.0)
        # GNSS gating for navsat_transform_node
        self.declare_parameter("gnss_frame_id", "gnss_antenna")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("rtk_status_timeout_s", 1.0)
        self.declare_parameter("status_log_period_s", 10.0)

    def _read_parameters(self):
        p = self.get_parameter
        self._gnss_max_sigma_alignment = p("gnss_max_sigma_alignment").value
        self._uwb_max_sigma_xy = p("uwb_max_sigma_xy").value
        self._max_pair_dt = p("max_pair_dt").value
        self._min_pair_spacing = p("min_pair_spacing").value
        self._max_pairs = p("max_pairs").value
        self._min_path_length = p("min_path_length").value
        self._max_normalized_residual = p("max_normalized_residual").value
        self._max_rms_residual = p("max_rms_residual").value
        self._max_sigma_theta_deg = p("max_sigma_theta_deg").value
        self._gnss_frame_id = p("gnss_frame_id").value
        self._base_frame = p("base_frame").value
        self._rtk_status_timeout_s = p("rtk_status_timeout_s").value
        self._status_log_period_s = p("status_log_period_s").value

    # ---- subscriptions ----

    def _on_uwb_pose(self, msg: PoseWithCovarianceStamped):
        sigma_xy = math.sqrt(max(msg.pose.covariance[0], msg.pose.covariance[7]))
        self._uwb.append(
            (_stamp_s(msg), msg.pose.pose.position.x, msg.pose.pose.position.y, sigma_xy)
        )
        self._process_pending_gnss()

    def _on_status(self, msg):
        if msg.rtk_status == RTK_FIX:
            self._last_rtk_fix = self.get_clock().now()
        else:
            self._last_rtk_fix = None  # fix lost: close the gate at once

    def _rtk_fixed(self):
        if self._last_rtk_fix is None:
            return False
        age_s = (self.get_clock().now() - self._last_rtk_fix).nanoseconds * 1e-9
        return age_s <= self._rtk_status_timeout_s

    def _on_imu(self, msg: Imu):
        if self._yaw_quat is None:
            return
        o = msg.orientation
        x, y, z, w = _quat_mul(self._yaw_quat, (o.x, o.y, o.z, o.w))
        msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = x, y, z, w
        self._imu_pub.publish(msg)

    def _on_gnss(self, msg: NavSatFix):
        sigma_h = self._horizontal_sigma(msg)
        has_fix = msg.status.status >= NavSatStatus.STATUS_FIX

        # Gate for navsat_transform_node: nothing before our datum is
        # registered, then RTK-fixed solutions only.
        if (self._datum_registered and has_fix and self._rtk_fixed()
                and self._antenna_frame_known()):
            msg.header.frame_id = self._gnss_frame_id
            self._gnss_pub.publish(msg)

        if self._result is not None:
            return
        if not has_fix or sigma_h is None or sigma_h > self._gnss_max_sigma_alignment:
            self._last_reject_reason = "GNSS not accurate enough"
            return
        # The UWB sample right after this fix has usually not arrived yet:
        # pair it once it has.
        self._pending_gnss.append((_stamp_s(msg), msg, sigma_h))
        self._process_pending_gnss()

    def _antenna_frame_known(self):
        if not self._antenna_tf_ok:
            self._antenna_tf_ok = self._tf_buffer.can_transform(
                self._base_frame, self._gnss_frame_id, Time())
            if not self._antenna_tf_ok:
                self.get_logger().warn(
                    f"No TF {self._base_frame} -> {self._gnss_frame_id} (is the URDF "
                    f"up to date?): holding back GNSS for navsat_transform_node.",
                    throttle_duration_sec=10.0,
                )
        return self._antenna_tf_ok

    # ---- pair collection and fit ----

    def _process_pending_gnss(self):
        while self._pending_gnss and self._result is None:
            t, msg, sigma_h = self._pending_gnss[0]
            if not self._uwb or self._uwb[-1][0] < t:
                return  # wait for a UWB sample past this fix
            self._pending_gnss.popleft()
            self._add_pair(msg, sigma_h)

    @staticmethod
    def _horizontal_sigma(msg: NavSatFix):
        if msg.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN:
            return None
        var = max(msg.position_covariance[0], msg.position_covariance[4])
        return math.sqrt(var) if var > 0.0 else None

    def _uwb_at(self, t):
        """UWB (x, y, sigma) linearly interpolated at time t, or None."""
        before = after = None
        for sample in self._uwb:
            if sample[0] <= t:
                before = sample
            elif after is None:
                after = sample
                break
        if before is None or after is None:
            return None
        if after[0] - before[0] > 2.0 * self._max_pair_dt or t - before[0] > self._max_pair_dt:
            return None
        if max(before[3], after[3]) > self._uwb_max_sigma_xy:
            return None
        a = (t - before[0]) / (after[0] - before[0])
        x = before[1] + a * (after[1] - before[1])
        y = before[2] + a * (after[2] - before[2])
        return x, y, max(before[3], after[3])

    def _add_pair(self, msg: NavSatFix, sigma_h):
        uwb = self._uwb_at(_stamp_s(msg))
        if uwb is None:
            self._last_reject_reason = "no fresh, accurate UWB position at the GNSS time"
            return

        if self._reference is None:
            self._reference = (msg.latitude, msg.longitude, msg.altitude)
        e, n, _ = geodetic_to_enu(msg.latitude, msg.longitude, msg.altitude, *self._reference)
        enu = (float(e), float(n))
        if (self._last_pair_enu is not None
                and math.dist(enu, self._last_pair_enu) < self._min_pair_spacing):
            return  # rover (almost) still: nothing new to learn from this point
        self._last_pair_enu = enu

        self._pairs.append(
            (msg.latitude, msg.longitude, msg.altitude,
             uwb[0], uwb[1], math.hypot(sigma_h, uwb[2]))
        )
        self._try_fit()

    def _try_fit(self):
        pairs = np.array(self._pairs)
        lat0, lon0, alt0 = self._reference
        e, n, _ = geodetic_to_enu(pairs[:, 0], pairs[:, 1], pairs[:, 2], lat0, lon0, alt0)
        enu_xy = np.column_stack([e, n])
        if len(pairs) < 3 or path_length(enu_xy) < self._min_path_length:
            self._last_reject_reason = "path still too short"
            return

        result = fit_rigid_2d(enu_xy, pairs[:, 3:5], sigmas=pairs[:, 5])
        sigma_theta_deg = math.degrees(result.sigma_theta)
        if result.normalized_residual > self._max_normalized_residual:
            self._last_reject_reason = (
                f"fit rejected: residuals {result.normalized_residual:.2f}x the stated "
                f"accuracy > {self._max_normalized_residual:.1f}x"
            )
            return
        if result.rms_residual > self._max_rms_residual:
            self._last_reject_reason = (
                f"fit rejected: RMS residual {result.rms_residual:.2f} m per axis "
                f"> {self._max_rms_residual:.2f} m"
            )
            return
        if sigma_theta_deg > self._max_sigma_theta_deg:
            self._last_reject_reason = (
                f"fit rejected: sigma_theta {sigma_theta_deg:.2f} deg "
                f"> {self._max_sigma_theta_deg:.1f} deg"
            )
            return

        self._result = result
        half = 0.5 * result.theta
        self._yaw_quat = (0.0, 0.0, math.sin(half), math.cos(half))
        self.get_logger().info(
            f"Alignment accepted: theta={math.degrees(result.theta):.2f} deg "
            f"(+-{sigma_theta_deg:.2f}), t=({result.tx:.2f}, {result.ty:.2f}) m, "
            f"RMS={result.rms_residual:.3f} m/axis "
            f"({result.normalized_residual:.2f}x stated), max={result.max_residual:.3f} m, "
            f"{result.n_points} pairs over {result.path_length:.1f} m."
        )
        self._datum = map_origin_datum(result, lat0, lon0, alt0)
        self._ensure_datum()

    # ---- datum ----

    def _ensure_datum(self):
        """Register the datum once accepted; retried every second until it succeeds."""
        if self._datum is None or self._datum_registered or self._datum_call is not None:
            return
        if not self._datum_client.service_is_ready():
            self.get_logger().warn(
                "Alignment ready but /datum is not available yet "
                "(is navsat_transform_node running?) - retrying.",
                throttle_duration_sec=10.0,
            )
            return

        lat, lon, alt, heading = self._datum
        geo_pose = GeoPose()
        geo_pose.position = GeoPoint(latitude=lat, longitude=lon, altitude=alt)
        geo_pose.orientation.z = math.sin(0.5 * heading)
        geo_pose.orientation.w = math.cos(0.5 * heading)

        request = SetDatum.Request()
        request.geo_pose = geo_pose

        self.get_logger().info(
            f"Registering datum at the map origin: lat={lat:.8f}, lon={lon:.8f}, "
            f"alt={alt:.2f}, map X axis {math.degrees(heading):.2f} deg CCW from East."
        )
        self._datum_call = self._datum_client.call_async(request)
        self._datum_call.add_done_callback(self._on_set_datum_response)

    def _on_set_datum_response(self, future):
        self._datum_call = None
        try:
            future.result()
            self._datum_registered = True
            self.get_logger().info("Datum registered successfully.")
        except Exception as exc:  # noqa: BLE001 - logged, retried by _ensure_datum
            self.get_logger().error(f"/datum call failed, will retry: {exc}")

    def _log_status(self):
        if self._result is not None:
            return
        length = 0.0
        if len(self._pairs) >= 2 and self._reference is not None:
            pairs = np.array(self._pairs)
            e, n, _ = geodetic_to_enu(pairs[:, 0], pairs[:, 1], pairs[:, 2], *self._reference)
            length = path_length(np.column_stack([e, n]))
        self.get_logger().info(
            f"Still aligning: {len(self._pairs)} pairs over {length:.1f} m "
            f"(need {self._min_path_length:.1f} m) - last: {self._last_reject_reason}."
        )


def main(args=None):
    rclpy.init(args=args)
    node = UwbGnssAlignmentNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:  # launch sends a second SIGINT while we are closing
            pass


if __name__ == "__main__":
    main()
