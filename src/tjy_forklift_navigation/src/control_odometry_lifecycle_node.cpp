#include "tjy_forklift_navigation/control_odometry_lifecycle_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace tjy_forklift_navigation
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

using OdometryStatus = tjy_forklift_interfaces::msg::NavigationOdometryStatus;
static_assert(
  issue_mask(ControlOdometryIssue::kNoFreshFeedback) ==
  OdometryStatus::REASON_NO_FRESH_FEEDBACK);
static_assert(
  issue_mask(ControlOdometryIssue::kInvalidChannel) ==
  OdometryStatus::REASON_INVALID_CHANNEL);
static_assert(
  issue_mask(ControlOdometryIssue::kHardwareHealth) ==
  OdometryStatus::REASON_HARDWARE_HEALTH);
static_assert(
  issue_mask(ControlOdometryIssue::kLinkUnavailable) ==
  OdometryStatus::REASON_LINK_UNAVAILABLE);
static_assert(
  issue_mask(ControlOdometryIssue::kSteeringEnvelope) ==
  OdometryStatus::REASON_STEERING_ENVELOPE);
static_assert(
  issue_mask(ControlOdometryIssue::kSpeedEnvelope) ==
  OdometryStatus::REASON_SPEED_ENVELOPE);
static_assert(
  issue_mask(ControlOdometryIssue::kMalformedFeedback) ==
  OdometryStatus::REASON_MALFORMED_FEEDBACK);

std::chrono::nanoseconds positive_seconds(double seconds, const char * label)
{
  if (!std::isfinite(seconds) || seconds <= 0.0) {
    throw std::invalid_argument(std::string(label) + " must be positive finite seconds");
  }
  const auto result = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(seconds));
  if (result <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument(std::string(label) + " is below clock resolution");
  }
  return result;
}

void require_topic(
  std::unordered_set<std::string> & topics, const std::string & topic,
  const char * label)
{
  if (topic.empty() || topic.front() != '/' || !topics.insert(topic).second) {
    throw std::invalid_argument(std::string(label) + " must be a distinct absolute topic");
  }
}

bool finite_transform(const geometry_msgs::msg::TransformStamped & transform) noexcept
{
  const auto & translation = transform.transform.translation;
  const auto & rotation = transform.transform.rotation;
  if (!std::isfinite(translation.x) || !std::isfinite(translation.y) ||
    !std::isfinite(translation.z) || !std::isfinite(rotation.x) ||
    !std::isfinite(rotation.y) || !std::isfinite(rotation.z) ||
    !std::isfinite(rotation.w))
  {
    return false;
  }
  const double norm_squared = rotation.x * rotation.x + rotation.y * rotation.y +
    rotation.z * rotation.z + rotation.w * rotation.w;
  return std::isfinite(norm_squared) && std::abs(norm_squared - 1.0) <= 1.0e-3;
}

bool same_status(
  const tjy_forklift_interfaces::msg::NavigationOdometryStatus & left,
  const tjy_forklift_interfaces::msg::NavigationOdometryStatus & right) noexcept
{
  return left.valid == right.valid && left.reason_mask == right.reason_mask &&
         left.source_feedback_revision == right.source_feedback_revision &&
         left.source_health_revision == right.source_health_revision;
}

bool same_stamp(
  const builtin_interfaces::msg::Time & left,
  const builtin_interfaces::msg::Time & right) noexcept
{
  return left.sec == right.sec && left.nanosec == right.nanosec;
}

}  // namespace

ControlOdometryPublicationGate::ControlOdometryPublicationGate(
  std::chrono::nanoseconds timeout)
: timeout_(timeout)
{
  if (timeout_ <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument("control odometry publication timeout must be positive");
  }
}

void ControlOdometryPublicationGate::activate(
  std::uint64_t feedback_revision_floor) noexcept
{
  active_ = true;
  activation_floor_ = feedback_revision_floor;
  received_after_activation_ = false;
  pending_.reset();
  last_publication_at_.reset();
}

void ControlOdometryPublicationGate::deactivate() noexcept
{
  active_ = false;
  received_after_activation_ = false;
  pending_.reset();
  last_publication_at_.reset();
}

void ControlOdometryPublicationGate::clear_pending() noexcept
{
  pending_.reset();
}

bool ControlOdometryPublicationGate::offer(
  const tjy_forklift_interfaces::msg::HardwareFeedback & feedback,
  const ControlOdometryDecision & decision, TimePoint received_at) noexcept
{
  if (last_time_.has_value() && received_at < *last_time_) {
    fault_latched_ = true;
    return false;
  }
  last_time_ = received_at;
  if (!active_ || fault_latched_) {
    return false;
  }
  if (!decision.publish || decision.fault_latched || feedback.feedback_revision == 0U ||
    decision.source_feedback_revision != feedback.feedback_revision ||
    decision.source_health_revision != feedback.health_revision)
  {
    fault_latched_ = true;
    pending_.reset();
    return false;
  }
  if (feedback.feedback_revision <= activation_floor_ ||
    feedback.feedback_revision <= last_published_revision_)
  {
    return false;
  }
  received_after_activation_ = true;
  if (pending_.has_value()) {
    // Keep the oldest unpublished sample so a bounded TF delay can resolve it;
    // a later owner sample cannot create an unbounded queue or duplicate send.
    if (feedback.feedback_revision < pending_->feedback.feedback_revision) {
      fault_latched_ = true;
    }
    return false;
  }
  pending_ = PendingSample{feedback, decision, received_at};
  return true;
}

const ControlOdometryPublicationGate::PendingSample *
ControlOdometryPublicationGate::pending(TimePoint now) noexcept
{
  if (last_time_.has_value() && now < *last_time_) {
    fault_latched_ = true;
    pending_.reset();
    return nullptr;
  }
  last_time_ = now;
  if (!active_ || fault_latched_ || !pending_.has_value()) {
    return nullptr;
  }
  if (now < pending_->received_at || now - pending_->received_at >= timeout_) {
    pending_.reset();
    return nullptr;
  }
  return &*pending_;
}

bool ControlOdometryPublicationGate::mark_published(
  std::uint64_t feedback_revision, TimePoint published_at) noexcept
{
  if (last_time_.has_value() && published_at < *last_time_) {
    fault_latched_ = true;
    pending_.reset();
    return false;
  }
  last_time_ = published_at;
  if (!active_ || fault_latched_ || !pending_.has_value() ||
    feedback_revision != pending_->feedback.feedback_revision ||
    feedback_revision <= activation_floor_ ||
    feedback_revision <= last_published_revision_)
  {
    fault_latched_ = true;
    pending_.reset();
    return false;
  }
  last_published_revision_ = feedback_revision;
  last_publication_at_ = published_at;
  pending_.reset();
  return true;
}

bool ControlOdometryPublicationGate::received_after_activation() const noexcept
{
  return received_after_activation_;
}

bool ControlOdometryPublicationGate::publication_fresh(TimePoint now) const noexcept
{
  return active_ && !fault_latched_ && last_publication_at_.has_value() &&
         now >= *last_publication_at_ && now - *last_publication_at_ < timeout_;
}

bool ControlOdometryPublicationGate::fault_latched() const noexcept
{
  return fault_latched_;
}

std::uint64_t
ControlOdometryPublicationGate::last_published_feedback_revision() const noexcept
{
  return last_published_revision_;
}

ControlOdometryNodeConfig make_control_odometry_node_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission)
{
  ControlOdometryNodeConfig output;
  output.hardware_feedback_topic = vehicle.can.owner_ros.hardware_feedback_topic;
  output.odometry_topic = mission.navigation.runtime.odometry_topic;
  output.status_topic = mission.navigation.runtime.odometry_status_topic;
  output.odom_frame = mission.localization.odom_frame;
  output.base_frame = vehicle.base_frame;
  const double feedback_timeout_s = std::min(
    vehicle.can.feedback_timeout_s[0], vehicle.can.feedback_timeout_s[1]);
  const auto feedback_timeout = positive_seconds(
    feedback_timeout_s, "traction/steering feedback timeout");
  output.status_publish_period = feedback_timeout / 2;
  output.transform_maximum_age = positive_seconds(
    mission.localization.tracked_pose_timeout_s,
    "Cartographer transform maximum age");
  output.adapter = {
    output.base_frame,
    vehicle.motion.effective_wheelbase_m,
    // Nav2命令仍限制在normal_steering_limit_deg；里程计只额外接受YAML中
    // 已核验的编码器机械回差，避免45°端点的千分之一度抖动锁死启动链。
    (vehicle.motion.normal_steering_limit_deg +
    vehicle.steering.valid_margin_deg) * kPi / 180.0,
    vehicle.motion.maximum_steered_wheel_speed_mps,
    feedback_timeout};

  if (output.odom_frame.empty() || output.base_frame.empty() ||
    output.odom_frame == output.base_frame ||
    !mission.localization.cartographer.provide_odom_frame ||
    mission.localization.cartographer.use_odometry)
  {
    throw std::invalid_argument(
            "control odometry requires Cartographer-owned odom-to-base TF");
  }
  std::unordered_set<std::string> topics;
  require_topic(topics, output.hardware_feedback_topic, "hardware feedback topic");
  require_topic(topics, output.odometry_topic, "control odometry topic");
  require_topic(topics, output.status_topic, "control odometry status topic");
  require_topic(
    topics, mission.navigation.runtime.cmd_vel_topic, "navigation cmd_vel topic");
  require_topic(
    topics, vehicle.can.owner_ros.control_authority_topic, "owner authority topic");
  require_topic(
    topics, vehicle.can.owner_ros.vehicle_intent_topic, "owner intent topic");
  require_topic(
    topics, vehicle.can.owner_ros.mission_load_state_topic, "mission load topic");
  require_topic(
    topics, vehicle.can.owner_ros.safety_gate_topic, "safety gate topic");
  require_topic(
    topics, vehicle.can.owner_ros.safety_context_topic, "safety context topic");
  static_cast<void>(ControlOdometryAdapter(output.adapter));
  return output;
}

nav_msgs::msg::Odometry encode_control_odometry(
  const ControlOdometryDecision & decision,
  const geometry_msgs::msg::TransformStamped & odom_to_base,
  const builtin_interfaces::msg::Time & odometry_stamp,
  const ControlOdometryNodeConfig & config)
{
  if (!decision.publish || decision.fault_latched ||
    odom_to_base.header.frame_id != config.odom_frame ||
    odom_to_base.child_frame_id != config.base_frame ||
    !same_stamp(odom_to_base.header.stamp, odometry_stamp) ||
    !finite_transform(odom_to_base))
  {
    throw std::invalid_argument("cannot encode invalid Nav2 control odometry");
  }
  nav_msgs::msg::Odometry output;
  output.header.stamp = odometry_stamp;
  output.header.frame_id = config.odom_frame;
  output.child_frame_id = config.base_frame;
  output.pose.pose.position.x = odom_to_base.transform.translation.x;
  output.pose.pose.position.y = odom_to_base.transform.translation.y;
  output.pose.pose.position.z = odom_to_base.transform.translation.z;
  output.pose.pose.orientation = odom_to_base.transform.rotation;
  output.twist.twist.linear.x = decision.linear_x_mps;
  output.twist.twist.angular.z = decision.angular_z_rad_s;
  return output;
}

ControlOdometryLifecycleNode::ControlOdometryLifecycleNode(
  tjy_forklift_config::VehicleConfiguration vehicle,
  tjy_forklift_config::MissionConfiguration mission,
  const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("forklift_navigation_control_odometry", options),
  config_(make_control_odometry_node_config(vehicle, mission)),
  adapter_(config_.adapter),
  publication_gate_(config_.adapter.feedback_timeout),
  tf_buffer_(get_clock())
{
}

ControlOdometryLifecycleNode::CallbackReturn
ControlOdometryLifecycleNode::on_configure(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (configured_) {
    return CallbackReturn::FAILURE;
  }
  try {
    odometry_publisher_ = create_publisher<nav_msgs::msg::Odometry>(
      config_.odometry_topic,
      rclcpp::QoS(rclcpp::KeepLast(5)).reliable().durability_volatile());
    status_publisher_ = rclcpp::create_publisher<
      tjy_forklift_interfaces::msg::NavigationOdometryStatus>(
      *this, config_.status_topic,
      rclcpp::QoS(rclcpp::KeepLast(5)).reliable().durability_volatile());
    feedback_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::HardwareFeedback>(
      config_.hardware_feedback_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile(),
      [this](const tjy_forklift_interfaces::msg::HardwareFeedback::ConstSharedPtr message) {
        feedback_callback(*message);
      });
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(
      tf_buffer_, this, false);
    status_timer_ = create_wall_timer(
      config_.status_publish_period, [this]() {status_heartbeat();});
    configured_ = true;
    lifecycle_active_ = false;
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "control odometry configure failed: %s", error.what());
    reset_ros_resources_locked();
    return CallbackReturn::ERROR;
  } catch (...) {
    RCLCPP_ERROR(get_logger(), "control odometry configure failed: unknown error");
    reset_ros_resources_locked();
    return CallbackReturn::ERROR;
  }
}

ControlOdometryLifecycleNode::CallbackReturn
ControlOdometryLifecycleNode::on_activate(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || lifecycle_active_ || runtime_fault_latched_ ||
    !odometry_publisher_ || !status_publisher_)
  {
    return CallbackReturn::FAILURE;
  }
  odometry_publisher_->on_activate();
  lifecycle_active_ = true;
  publication_gate_.activate(last_feedback_callback_revision_);
  publish_status_locked(
    adapter_.evaluate(std::chrono::steady_clock::now()),
    tjy_forklift_interfaces::msg::NavigationOdometryStatus::REASON_NO_FRESH_FEEDBACK);
  return CallbackReturn::SUCCESS;
}

ControlOdometryLifecycleNode::CallbackReturn
ControlOdometryLifecycleNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  publication_gate_.deactivate();
  publish_status_locked(
    adapter_.evaluate(std::chrono::steady_clock::now()),
    tjy_forklift_interfaces::msg::NavigationOdometryStatus::REASON_LIFECYCLE_INACTIVE);
  if (odometry_publisher_) {
    odometry_publisher_->on_deactivate();
  }
  return CallbackReturn::SUCCESS;
}

ControlOdometryLifecycleNode::CallbackReturn
ControlOdometryLifecycleNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  publish_status_locked(
    adapter_.evaluate(std::chrono::steady_clock::now()),
    tjy_forklift_interfaces::msg::NavigationOdometryStatus::REASON_LIFECYCLE_INACTIVE);
  reset_ros_resources_locked();
  return CallbackReturn::SUCCESS;
}

ControlOdometryLifecycleNode::CallbackReturn
ControlOdometryLifecycleNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  publish_status_locked(
    adapter_.evaluate(std::chrono::steady_clock::now()),
    tjy_forklift_interfaces::msg::NavigationOdometryStatus::REASON_LIFECYCLE_INACTIVE);
  return CallbackReturn::SUCCESS;
}

ControlOdometryLifecycleNode::CallbackReturn
ControlOdometryLifecycleNode::on_error(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  runtime_fault_latched_ = true;
  publish_status_locked(
    adapter_.evaluate(std::chrono::steady_clock::now()),
    tjy_forklift_interfaces::msg::NavigationOdometryStatus::REASON_RUNTIME_FAULT);
  return CallbackReturn::SUCCESS;
}

void ControlOdometryLifecycleNode::feedback_callback(
  const tjy_forklift_interfaces::msg::HardwareFeedback & message) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  try {
    const auto steady_now = std::chrono::steady_clock::now();
    const auto decision = adapter_.observe(message, steady_now);
    if (message.feedback_revision > last_feedback_callback_revision_) {
      last_feedback_callback_revision_ = message.feedback_revision;
    }
    if (!lifecycle_active_ || runtime_fault_latched_ || !decision.publish) {
      publication_gate_.clear_pending();
    } else {
      static_cast<void>(try_publish_pending_locked(steady_now));
    }
    if (lifecycle_active_ && !runtime_fault_latched_ && decision.publish) {
      static_cast<void>(publication_gate_.offer(message, decision, steady_now));
      static_cast<void>(try_publish_pending_locked(steady_now));
    }
    if (publication_gate_.fault_latched()) {
      runtime_fault_latched_ = true;
      publication_gate_.clear_pending();
    }
    std::uint32_t additional = 0U;
    if (!lifecycle_active_) {
      additional |= tjy_forklift_interfaces::msg::NavigationOdometryStatus::
        REASON_LIFECYCLE_INACTIVE;
    } else if (!publication_gate_.received_after_activation()) {
      additional |= tjy_forklift_interfaces::msg::NavigationOdometryStatus::
        REASON_NO_FRESH_FEEDBACK;
    } else if (decision.publish && !odometry_fresh_locked(steady_now)) {
      additional |= tjy_forklift_interfaces::msg::NavigationOdometryStatus::REASON_TF_UNAVAILABLE;
    }
    publish_status_locked(decision, additional);
  } catch (...) {
    runtime_fault_latched_ = true;
    publication_gate_.clear_pending();
    const auto decision = adapter_.evaluate(std::chrono::steady_clock::now());
    publish_status_locked(
      decision,
      tjy_forklift_interfaces::msg::NavigationOdometryStatus::REASON_RUNTIME_FAULT);
  }
}

void ControlOdometryLifecycleNode::status_heartbeat() noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  try {
    const auto steady_now = std::chrono::steady_clock::now();
    const auto decision = adapter_.evaluate(steady_now);
    if (!decision.publish || !lifecycle_active_ || runtime_fault_latched_) {
      publication_gate_.clear_pending();
    } else {
      static_cast<void>(try_publish_pending_locked(steady_now));
    }
    std::uint32_t additional = 0U;
    if (!lifecycle_active_) {
      additional |= tjy_forklift_interfaces::msg::NavigationOdometryStatus::
        REASON_LIFECYCLE_INACTIVE;
    } else if (!publication_gate_.received_after_activation()) {
      additional |= tjy_forklift_interfaces::msg::NavigationOdometryStatus::
        REASON_NO_FRESH_FEEDBACK;
    } else if (decision.publish && !odometry_fresh_locked(steady_now)) {
      additional |= tjy_forklift_interfaces::msg::NavigationOdometryStatus::
        REASON_TF_UNAVAILABLE;
    }
    if (runtime_fault_latched_) {
      additional |= tjy_forklift_interfaces::msg::NavigationOdometryStatus::
        REASON_RUNTIME_FAULT;
    }
    publish_status_locked(decision, additional);
  } catch (...) {
    runtime_fault_latched_ = true;
  }
}

bool ControlOdometryLifecycleNode::try_publish_pending_locked(
  std::chrono::steady_clock::time_point steady_now) noexcept
{
  if (!lifecycle_active_ || runtime_fault_latched_ || !odometry_publisher_ ||
    !odometry_publisher_->is_activated())
  {
    return false;
  }
  const auto * pending = publication_gate_.pending(steady_now);
  if (pending == nullptr) {
    return false;
  }
  try {
    // Cartographer TF现场固定比CAN反馈盖章时刻滞后约0.5～0.6 s，因此按
    // CAN时间戳精确查询永远不会命中。这里读取最新TF并保留它自己的时间戳；
    // CAN轮速仍由独立的新鲜度门禁约束，位姿则必须处于定位证据时限内。
    // 单线程执行器直接调用BufferCore无等待接口，避免Humble错误日志风暴。
    const auto transform = static_cast<const tf2::BufferCore &>(tf_buffer_).lookupTransform(
      config_.odom_frame, config_.base_frame,
      tf2::TimePointZero);
    const auto transform_stamp = rclcpp::Time(transform.header.stamp);
    const auto ros_now = now();
    if (transform_stamp.nanoseconds() <= 0 || ros_now < transform_stamp ||
      ros_now - transform_stamp >= rclcpp::Duration(config_.transform_maximum_age))
    {
      return false;
    }
    odometry_publisher_->publish(encode_control_odometry(
        pending->decision, transform, transform.header.stamp, config_));
    return publication_gate_.mark_published(
      pending->feedback.feedback_revision, steady_now);
  } catch (const tf2::TransformException &) {
    // 最新位姿尚未可用，保留这一份有界轮速样本待重试；不能伪造位姿或用当前时刻续租。
    return false;
  } catch (...) {
    runtime_fault_latched_ = true;
    publication_gate_.clear_pending();
    return false;
  }
}

bool ControlOdometryLifecycleNode::odometry_fresh_locked(
  std::chrono::steady_clock::time_point steady_now) const noexcept
{
  return publication_gate_.publication_fresh(steady_now);
}

void ControlOdometryLifecycleNode::publish_status_locked(
  const ControlOdometryDecision & decision, std::uint32_t additional_reasons)
{
  if (!status_publisher_) {
    return;
  }
  using Status = tjy_forklift_interfaces::msg::NavigationOdometryStatus;
  Status status;
  status.header.stamp = now();
  status.header.frame_id = config_.base_frame;
  status.reason_mask = issue_mask(decision.issue) | additional_reasons;
  if (runtime_fault_latched_) {
    status.reason_mask |= Status::REASON_RUNTIME_FAULT;
  }
  status.valid = decision.publish && status.reason_mask == Status::REASON_NONE;
  status.source_feedback_revision = decision.source_feedback_revision;
  status.source_health_revision = decision.source_health_revision;
  if (!last_status_.has_value() || !same_status(status, *last_status_)) {
    if (status_revision_ == std::numeric_limits<std::uint64_t>::max()) {
      runtime_fault_latched_ = true;
      status.reason_mask |= Status::REASON_RUNTIME_FAULT;
      status.valid = false;
    } else {
      ++status_revision_;
    }
  }
  status.status_revision = status_revision_;
  status_publisher_->publish(status);
  last_status_ = status;
}

void ControlOdometryLifecycleNode::reset_ros_resources_locked() noexcept
{
  if (status_timer_) {
    status_timer_->cancel();
  }
  status_timer_.reset();
  feedback_subscription_.reset();
  tf_listener_.reset();
  odometry_publisher_.reset();
  status_publisher_.reset();
  configured_ = false;
  lifecycle_active_ = false;
  publication_gate_.deactivate();
  last_status_.reset();
}

}  // namespace tjy_forklift_navigation
