/**
 * @file uwb_pose_adapter_node.hpp
 * @brief ROS 2 node that adapts UWB tag position + quality into PoseWithCovarianceStamped.
 *
 * Subscribes:
 *  - geometry_msgs::msg::PointStamped: UWB tag position in global frame
 *  - dwm1001_msg::msg::Float64Stamped: UWB quality (0..100 or 0..1)
 *
 * Publishes:
 *  - geometry_msgs::msg::PoseWithCovarianceStamped: pose + covariance for fusion.
 *
 * Optional (off by default):
 *  - tag_frame: the tag is not at base_frame (uwb_link sits ~0.12 m ahead of
 *    base_link). With tag_frame set, the base_frame -> tag_frame offset (TF, static)
 *    is rotated by the current heading (TF global_frame -> base_frame) and
 *    subtracted, so the published position is base_frame's, as the EKF expects.
 *  - min_quality: fixes below this quality (same scale as the input) are dropped.
 *
 * Determinism/performance:
 *  - Preallocated covariance buffer (std::array<36>) reused each callback.
 *  - Reused output message updated in-place.
 */

#ifndef LOCALIZATION_ADAPTER__UWB_POSE_ADAPTER_NODE_HPP_
#define LOCALIZATION_ADAPTER__UWB_POSE_ADAPTER_NODE_HPP_

#include <array>
#include <memory>
#include <string>
#include <exception>

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"

#include "message_filters/subscriber.h"
#include "message_filters/synchronizer.h"
#include "message_filters/sync_policies/approximate_time.h"

#include "dwm1001_msg/msg/float64_stamped.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace localization_adapter
{

class UwbPoseAdapterNode final : public rclcpp::Node
{
public:
  explicit UwbPoseAdapterNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~UwbPoseAdapterNode() override = default;

  UwbPoseAdapterNode(const UwbPoseAdapterNode &) = delete;
  UwbPoseAdapterNode & operator=(const UwbPoseAdapterNode &) = delete;
  UwbPoseAdapterNode(UwbPoseAdapterNode &&) = delete;
  UwbPoseAdapterNode & operator=(UwbPoseAdapterNode &&) = delete;

private:
  /* -------------------- Small utilities -------------------- */

  /**
   * @brief Clamp a double value into [lo, hi].
   */
  static double clamp_double(const double x, const double lo, const double hi) noexcept
  {
    double y;

    if (x < lo){
      y = lo;
    } else if (x > hi){
      y = hi;
    } else {
      y = x;
    }

    return y;
  }

  /* -------------------- ROS parameter handling -------------------- */

  /**
   * @brief Declare all ROS parameters with defaults.
   *
   * This is a project-specific helper that groups calls to rclcpp::Node::declare_parameter().
   */
  void declare_ros_parameters();

  /**
   * @brief Read ROS parameters into cached members.
   */
  void read_ros_parameters();

  /* -------------------- Interfaces setup -------------------- */

  void setup_publisher();
  void setup_subscriptions_and_sync();

  /* -------------------- Core logic -------------------- */

  double quality_to_sigma_xy(const double q_raw) const noexcept;

  void synced_callback(
    const geometry_msgs::msg::PointStamped::ConstSharedPtr & point_msg,
    const dwm1001_msg::msg::Float64Stamped::ConstSharedPtr & quality_msg);

  void init_output_message_constants();
  void init_covariance_template();

  /**
   * @brief Move the tag position onto base_frame (lever arm), in place.
   * @return false if the transforms are not available yet (position left as is).
   */
  bool apply_lever_arm(
    const builtin_interfaces::msg::Time & stamp,
    double & x, double & y, double & z);

public:
  /**
   * @brief Base position from the tag position, heading and the tag offset in base_frame.
   *
   * p_base = p_tag - R(yaw) * offset (planar rotation; z offset subtracted as is).
   */
  static void tag_to_base(
    const double tag_x, const double tag_y, const double tag_z,
    const double yaw, const double off_x, const double off_y, const double off_z,
    double & base_x, double & base_y, double & base_z) noexcept;

private:

private:
  /* -------------------- Covariance indices (6x6 row-major) -------------------- */
  static constexpr std::size_t COV_XX = 0U;
  static constexpr std::size_t COV_YY = 7U;
  static constexpr std::size_t COV_ZZ = 14U;
  static constexpr std::size_t COV_RR = 21U;
  static constexpr std::size_t COV_PP = 28U;
  static constexpr std::size_t COV_YYAW = 35U;

  /* -------------------- Cached parameters -------------------- */
  std::string input_point_topic_;
  std::string input_quality_topic_;
  std::string global_frame_;
  std::string base_frame_;

  bool quality_is_percentage_;
  double sigma_xy_min_;
  double sigma_xy_max_;
  double sigma_z_scale_;
  std::string quality_mapping_;   /* expected: "log" or "linear" */

  std::string pose_topic_;
  std::string tag_frame_;         /* empty: no lever arm correction */
  double min_quality_;            /* < 0: no quality gate */

  /* -------------------- Lever arm (tag_frame) -------------------- */
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  bool have_offset_;
  double offset_x_;
  double offset_y_;
  double offset_z_;

  /* -------------------- Publisher -------------------- */
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;

  /* -------------------- Subscribers + synchronizer -------------------- */
  message_filters::Subscriber<geometry_msgs::msg::PointStamped> point_sub_;
  message_filters::Subscriber<dwm1001_msg::msg::Float64Stamped> quality_sub_;

  typedef message_filters::sync_policies::ApproximateTime<
    geometry_msgs::msg::PointStamped,
    dwm1001_msg::msg::Float64Stamped> SyncPolicy;

  typedef message_filters::Synchronizer<SyncPolicy> Synchronizer;

  std::shared_ptr<Synchronizer> sync_;

  /* -------------------- Reused buffers -------------------- */
  geometry_msgs::msg::PoseWithCovarianceStamped out_msg_;
};

}  // namespace localization_adapter

#endif  // LOCALIZATION_ADAPTER__UWB_POSE_ADAPTER_NODE_HPP_