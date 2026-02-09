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

  /* Stamp */
  out_msg_.header.stamp = point_msg->header.stamp;
  /* frame_id is constant (already set) */

  /* Position (already in global frame) */
  out_msg_.pose.pose.position.x = static_cast<double>(point_msg->point.x);
  out_msg_.pose.pose.position.y = static_cast<double>(point_msg->point.y);
  out_msg_.pose.pose.position.z = static_cast<double>(point_msg->point.z);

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