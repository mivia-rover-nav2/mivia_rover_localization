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