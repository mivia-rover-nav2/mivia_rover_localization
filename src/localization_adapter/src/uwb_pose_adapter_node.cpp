#include "localization_adapter/uwb_pose_adapter_node.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>

namespace localization_adapter
{

/* ---- Local constants (translation unit scope) ---- */
static constexpr double QUALITY_MIN_NORM = 0.0;
static constexpr double QUALITY_MAX_NORM = 1.0;

static constexpr double EPS_SIGMA_DEN = 1.0e-9;     /* avoid division by zero */
static constexpr double ORI_COV_PLACEHOLDER = 1.0e-5; /* placeholder for roll/pitch/yaw */

/* message_filters policy parameters (keep aligned with Python) */
static constexpr std::uint32_t SYNC_QUEUE_SIZE = 30U;
static constexpr double SYNC_SLOP_SEC = 0.05; /* seconds */

UwbPoseAdapterNode::UwbPoseAdapterNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("uwb_pose_adapter_node", options),
  input_point_topic_(),
  input_quality_topic_(),
  global_frame_(),
  base_frame_(),
  quality_is_percentage_(true),
  sigma_xy_min_(0.05),
  sigma_xy_max_(0.50),
  sigma_z_scale_(2.0),
  quality_mapping_(),
  pose_topic_(),
  tag_frame_(),
  min_quality_(-1.0),
  tf_buffer_(),
  tf_listener_(),
  have_offset_(false),
  offset_x_(0.0),
  offset_y_(0.0),
  offset_z_(0.0),
  pose_pub_(),
  point_sub_(),
  quality_sub_(),
  sync_(),
  out_msg_()
{
  this->declare_ros_parameters();
  this->read_ros_parameters();

  this->setup_publisher();
  this->setup_subscriptions_and_sync();

  this->init_output_message_constants();
  this->init_covariance_template();

  if (!tag_frame_.empty())
  {
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }

  RCLCPP_INFO(this->get_logger(), "UwbPoseAdapterNode: subscribed topics:");
  RCLCPP_INFO(this->get_logger(), "  in point:   %s", input_point_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "  in quality: %s", input_quality_topic_.c_str());

  RCLCPP_INFO(this->get_logger(), "UwbPoseAdapterNode: parameters:");
  RCLCPP_INFO(this->get_logger(), "  out pose:     %s", pose_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "  global frame: %s", global_frame_.c_str());
  RCLCPP_INFO(this->get_logger(), "  base frame:   %s", base_frame_.c_str());
  RCLCPP_INFO(this->get_logger(), "  mapping:      %s", quality_mapping_.c_str());
  RCLCPP_INFO(this->get_logger(), "  sigma_xy_min: %.6f", sigma_xy_min_);
  RCLCPP_INFO(this->get_logger(), "  sigma_xy_max: %.6f", sigma_xy_max_);
  RCLCPP_INFO(this->get_logger(), "  sigma_z_scale: %.6f", sigma_z_scale_);
  RCLCPP_INFO(this->get_logger(), "  quality_is_percentage: %s", (quality_is_percentage_ ? "true" : "false"));
  RCLCPP_INFO(this->get_logger(), "  tag_frame:    %s",
    (tag_frame_.empty() ? "(none: position used as base_frame's)" : tag_frame_.c_str()));
  if (min_quality_ >= 0.0)
  {
    RCLCPP_INFO(this->get_logger(), "  min_quality:  %.3f", min_quality_);
  }
}

void UwbPoseAdapterNode::declare_ros_parameters()
{
  (void)this->declare_parameter<std::string>("input_point_topic", "/dwm1001_les_mode/tag/position");
  (void)this->declare_parameter<std::string>("input_quality_topic", "/dwm1001_les_mode/tag/quality");

  (void)this->declare_parameter<std::string>("global_frame", "map");
  (void)this->declare_parameter<std::string>("base_frame", "base_link");

  (void)this->declare_parameter<bool>("quality_is_percentage", true);
  (void)this->declare_parameter<double>("sigma_xy_min", 0.05);
  (void)this->declare_parameter<double>("sigma_xy_max", 0.50);
  (void)this->declare_parameter<double>("sigma_z_scale", 2.0);
  (void)this->declare_parameter<std::string>("quality_mapping", "log");
  (void)this->declare_parameter<std::string>("pose_topic", "/uwb/pose");
  (void)this->declare_parameter<std::string>("tag_frame", "");
  (void)this->declare_parameter<double>("min_quality", -1.0);
}

void UwbPoseAdapterNode::read_ros_parameters()
{
  input_point_topic_ = this->get_parameter("input_point_topic").as_string();
  input_quality_topic_ = this->get_parameter("input_quality_topic").as_string();

  global_frame_ = this->get_parameter("global_frame").as_string();
  base_frame_ = this->get_parameter("base_frame").as_string();

  quality_is_percentage_ = this->get_parameter("quality_is_percentage").as_bool();
  sigma_xy_min_ = this->get_parameter("sigma_xy_min").as_double();
  sigma_xy_max_ = this->get_parameter("sigma_xy_max").as_double();
  sigma_z_scale_ = this->get_parameter("sigma_z_scale").as_double();
  quality_mapping_ = this->get_parameter("quality_mapping").as_string();

  pose_topic_ = this->get_parameter("pose_topic").as_string();
  tag_frame_ = this->get_parameter("tag_frame").as_string();
  min_quality_ = this->get_parameter("min_quality").as_double();

  /* ---- Parameter validation / normalization ---- */

  /* normalize mapping to lowercase */
  {
    std::string tmp = quality_mapping_;
    std::string::iterator it = tmp.begin();
    while (it != tmp.end())
    {
      const unsigned char c = static_cast<unsigned char>(*it);
      *it = static_cast<char>(std::tolower(c));
      ++it;
    }
    quality_mapping_ = tmp;
  }

  if ((quality_mapping_ != "log") && (quality_mapping_ != "linear"))
  {
    RCLCPP_WARN(
      this->get_logger(),
      "quality_mapping='%s' not supported. Falling back to 'log'.",
      quality_mapping_.c_str());
    quality_mapping_ = "log";
  }

  if (!(sigma_xy_min_ > 0.0))
  {
    RCLCPP_WARN(this->get_logger(), "sigma_xy_min <= 0. Forcing to 0.05.");
    sigma_xy_min_ = 0.05;
  }

  if (!(sigma_xy_max_ > 0.0))
  {
    RCLCPP_WARN(this->get_logger(), "sigma_xy_max <= 0. Forcing to 0.50.");
    sigma_xy_max_ = 0.50;
  }

  if (sigma_xy_max_ < sigma_xy_min_)
  {
    RCLCPP_WARN(
      this->get_logger(),
      "sigma_xy_max < sigma_xy_min (%.6f < %.6f). Swapping values.",
      sigma_xy_max_, sigma_xy_min_);

    {
      const double tmp = sigma_xy_min_;
      sigma_xy_min_ = sigma_xy_max_;
      sigma_xy_max_ = tmp;
    }
  }

  if (!(sigma_z_scale_ > 0.0))
  {
    RCLCPP_WARN(this->get_logger(), "sigma_z_scale <= 0. Forcing to 2.0.");
    sigma_z_scale_ = 2.0;
  }

  if (global_frame_.empty())
  {
    RCLCPP_WARN(this->get_logger(), "global_frame is empty. Forcing to 'map'.");
    global_frame_ = "map";
  }

  if (base_frame_.empty())
  {
    RCLCPP_WARN(this->get_logger(), "base_frame is empty. Forcing to 'base_link'.");
    base_frame_ = "base_link";
  }

  if (pose_topic_.empty())
  {
    RCLCPP_WARN(this->get_logger(), "pose_topic is empty. Forcing to '/uwb/pose'.");
    pose_topic_ = "/uwb/pose";
  }

  if (input_point_topic_.empty())
  {
    RCLCPP_WARN(this->get_logger(), "input_point_topic is empty. Forcing to default.");
    input_point_topic_ = "/dwm1001_les_mode/tag/position";
  }

  if (input_quality_topic_.empty())
  {
    RCLCPP_WARN(this->get_logger(), "input_quality_topic is empty. Forcing to default.");
    input_quality_topic_ = "/dwm1001_les_mode/tag/quality";
  }
}

void UwbPoseAdapterNode::setup_publisher()
{
  pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(pose_topic_, 10);
}

void UwbPoseAdapterNode::setup_subscriptions_and_sync()
{
  point_sub_.subscribe(this, input_point_topic_);
  quality_sub_.subscribe(this, input_quality_topic_);

  /* Create synchronizer with ApproximateTime policy */
  {
    const SyncPolicy policy(SYNC_QUEUE_SIZE);
    sync_ = std::make_shared<Synchronizer>(policy, point_sub_, quality_sub_);
  }

  /* Set slop (max interval duration) */
  sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(SYNC_SLOP_SEC));

  sync_->registerCallback(
    std::bind(
      &UwbPoseAdapterNode::synced_callback,
      this,
      std::placeholders::_1,
      std::placeholders::_2));
}

void UwbPoseAdapterNode::init_output_message_constants()
{
  /* Fields that are constant across publications */
  out_msg_.header.frame_id = global_frame_;

  out_msg_.pose.pose.orientation.x = 0.0;
  out_msg_.pose.pose.orientation.y = 0.0;
  out_msg_.pose.pose.orientation.z = 0.0;
  out_msg_.pose.pose.orientation.w = 1.0; /* No orientation info from UWB */
}

void UwbPoseAdapterNode::init_covariance_template()
{
  /* Initialize the covariance once; dynamic fields will be overwritten each callback. */
  std::array<double, 36U> & cov = out_msg_.pose.covariance; /* PoseWithCovarianceStamped::pose is PoseWithCovariance */
  cov.fill(0.0);

  cov[COV_RR] = ORI_COV_PLACEHOLDER;
  cov[COV_PP] = ORI_COV_PLACEHOLDER;
  cov[COV_YYAW] = ORI_COV_PLACEHOLDER;
}

double UwbPoseAdapterNode::quality_to_sigma_xy(const double q_raw) const noexcept
{
  double q;

  if (quality_is_percentage_)
  {
    q = clamp_double(q_raw / 100.0, QUALITY_MIN_NORM, QUALITY_MAX_NORM);
  }
  else
  {
    q = clamp_double(q_raw, QUALITY_MIN_NORM, QUALITY_MAX_NORM);
  }

  double sigma;

  if (quality_mapping_ == "linear")
  {
    /* sigma = sigma_max - q * (sigma_max - sigma_min) */
    sigma = sigma_xy_max_ - (q * (sigma_xy_max_ - sigma_xy_min_));
  }
  else
  {
    /* default: "log" */
    const double denom = (sigma_xy_max_ > EPS_SIGMA_DEN) ? sigma_xy_max_ : EPS_SIGMA_DEN;
    const double ratio = sigma_xy_min_ / denom;
    sigma = sigma_xy_max_ * std::pow(ratio, q);
  }

  return clamp_double(sigma, sigma_xy_min_, sigma_xy_max_);
}

void UwbPoseAdapterNode::synced_callback(
  const geometry_msgs::msg::PointStamped::ConstSharedPtr & point_msg,
  const dwm1001_msg::msg::Float64Stamped::ConstSharedPtr & quality_msg)
{
  if ((point_msg == nullptr) || (quality_msg == nullptr))
  {
    RCLCPP_WARN(this->get_logger(), "Received null synchronized messages. Skipping publish.");
    return;
  }

  if ((min_quality_ >= 0.0) && (static_cast<double>(quality_msg->value) < min_quality_))
  {
    return;
  }

  /* Stamp */
  out_msg_.header.stamp = point_msg->header.stamp;
  /* frame_id is constant (already set) */

  /* Position (already in global frame) */
  double x = static_cast<double>(point_msg->point.x);
  double y = static_cast<double>(point_msg->point.y);
  double z = static_cast<double>(point_msg->point.z);
  if (!tag_frame_.empty())
  {
    if (!this->apply_lever_arm(point_msg->header.stamp, x, y, z))
    {
      /* No heading yet (EKF not started): publishing the tag position as base_frame's
       * would be off by the lever arm in an unknown direction; wait for TF. */
      return;
    }
  }
  out_msg_.pose.pose.position.x = x;
  out_msg_.pose.pose.position.y = y;
  out_msg_.pose.pose.position.z = z;

  /* Covariance (update dynamic terms) */
  {
    const double sigma_xy = this->quality_to_sigma_xy(static_cast<double>(quality_msg->value));
    const double sigma_z = sigma_xy * sigma_z_scale_;

    std::array<double, 36U> & cov = out_msg_.pose.covariance;

    /* keep placeholders for orientation (set in init_covariance_template) */
    cov[COV_XX] = sigma_xy * sigma_xy;
    cov[COV_YY] = sigma_xy * sigma_xy;
    cov[COV_ZZ] = sigma_z * sigma_z;

    /* If you want to explicitly keep non-diagonal terms at 0, do nothing:
     * they remain 0.0 after the initial fill().
     */
  }

  pose_pub_->publish(out_msg_);
}

void UwbPoseAdapterNode::tag_to_base(
  const double tag_x, const double tag_y, const double tag_z,
  const double yaw, const double off_x, const double off_y, const double off_z,
  double & base_x, double & base_y, double & base_z) noexcept
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  base_x = tag_x - ((c * off_x) - (s * off_y));
  base_y = tag_y - ((s * off_x) + (c * off_y));
  base_z = tag_z - off_z;
}

bool UwbPoseAdapterNode::apply_lever_arm(
  const builtin_interfaces::msg::Time & stamp,
  double & x, double & y, double & z)
{
  if (!have_offset_)
  {
    try
    {
      const geometry_msgs::msg::TransformStamped off =
        tf_buffer_->lookupTransform(base_frame_, tag_frame_, tf2::TimePointZero);
      offset_x_ = off.transform.translation.x;
      offset_y_ = off.transform.translation.y;
      offset_z_ = off.transform.translation.z;
      have_offset_ = true;
      RCLCPP_INFO(
        this->get_logger(), "Tag offset %s -> %s: %.4f %.4f %.4f m",
        base_frame_.c_str(), tag_frame_.c_str(), offset_x_, offset_y_, offset_z_);
    }
    catch (const tf2::TransformException & e)
    {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "No %s -> %s transform yet: %s", base_frame_.c_str(), tag_frame_.c_str(), e.what());
      return false;
    }
  }

  geometry_msgs::msg::TransformStamped heading;
  try
  {
    /* Heading at the fix time if the buffer has it, else the latest one. */
    if (tf_buffer_->canTransform(global_frame_, base_frame_, rclcpp::Time(stamp)))
    {
      heading = tf_buffer_->lookupTransform(global_frame_, base_frame_, rclcpp::Time(stamp));
    }
    else
    {
      heading = tf_buffer_->lookupTransform(global_frame_, base_frame_, tf2::TimePointZero);
    }
  }
  catch (const tf2::TransformException & e)
  {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "No heading (%s -> %s) yet, UWB fix dropped: %s",
      global_frame_.c_str(), base_frame_.c_str(), e.what());
    return false;
  }
  const geometry_msgs::msg::Quaternion & q = heading.transform.rotation;
  const double yaw = std::atan2(
    2.0 * ((q.w * q.z) + (q.x * q.y)),
    1.0 - (2.0 * ((q.y * q.y) + (q.z * q.z))));

  const double tag_x = x;
  const double tag_y = y;
  const double tag_z = z;
  tag_to_base(tag_x, tag_y, tag_z, yaw, offset_x_, offset_y_, offset_z_, x, y, z);
  return true;
}

}  // namespace localization_adapter

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  try
  {
    rclcpp::NodeOptions options;
    rclcpp::spin(std::make_shared<localization_adapter::UwbPoseAdapterNode>(options));
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("uwb_pose_adapter_node_main"),
                 "Unhandled exception: %s", e.what());
  }
  catch (...)
  {
    RCLCPP_ERROR(rclcpp::get_logger("uwb_pose_adapter_node_main"),
                 "Unhandled non-standard exception.");
  }

  rclcpp::shutdown();
  return 0;
}