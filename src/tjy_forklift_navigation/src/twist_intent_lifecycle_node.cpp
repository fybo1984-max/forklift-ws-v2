#include "tjy_forklift_navigation/twist_intent_lifecycle_node.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace tjy_forklift_navigation
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr std::int64_t kNanosecondsPerSecond = 1000000000LL;

std::int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp) noexcept
{
  if (stamp.sec < 0 || stamp.nanosec >= static_cast<std::uint32_t>(kNanosecondsPerSecond)) {
    return -1;
  }
  return static_cast<std::int64_t>(stamp.sec) * kNanosecondsPerSecond +
         static_cast<std::int64_t>(stamp.nanosec);
}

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

bool same_odometry_status(
  const tjy_forklift_interfaces::msg::NavigationOdometryStatus & left,
  const tjy_forklift_interfaces::msg::NavigationOdometryStatus & right) noexcept
{
  return left.valid == right.valid && left.reason_mask == right.reason_mask &&
         left.source_feedback_revision == right.source_feedback_revision &&
         left.source_health_revision == right.source_health_revision &&
         left.status_revision == right.status_revision;
}

void require_distinct_topic(
  std::unordered_set<std::string> & topics, const std::string & topic,
  const char * label)
{
  if (topic.empty() || topic.front() != '/' || !topics.insert(topic).second) {
    throw std::invalid_argument(std::string(label) + " must be a distinct absolute topic");
  }
}

}  // namespace

TwistIntentNodeConfig make_twist_intent_node_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_sensors::SensorConfiguration & sensors)
{
  TwistIntentNodeConfig output;
  output.cmd_vel_topic = mission.navigation.runtime.cmd_vel_topic;
  output.vehicle_intent_topic = vehicle.can.owner_ros.vehicle_intent_topic;
  output.hardware_feedback_topic = vehicle.can.owner_ros.hardware_feedback_topic;
  output.odometry_status_topic = mission.navigation.runtime.odometry_status_topic;
  output.c32_scan_topic = sensors.c32.scan_topic;
  output.c32_scan_frame = sensors.c32.scan_frame_id;
  output.base_frame = vehicle.base_frame;
  output.mission_load_state_topic = vehicle.can.owner_ros.mission_load_state_topic;
  output.load_state_timeout = positive_seconds(vehicle.can.intent_timeout_s, "mission load timeout");
  if (sensors.olei_near_field.resume_distance_m <= sensors.olei_near_field.stop_distance_m ||
    sensors.olei_near_field.lateral_resume_distance_m <=
    sensors.olei_near_field.lateral_stop_distance_m)
  {
    throw std::invalid_argument("navigation requires the Safety hold/resume hysteresis");
  }
  output.empty_planning_footprint = navigation_planning_footprint(
    vehicle.geometry.empty_footprint, sensors.olei_near_field.resume_distance_m,
    sensors.olei_near_field.lateral_resume_distance_m);
  output.loaded_planning_footprint = navigation_planning_footprint(
    vehicle.geometry.loaded_standard_pallet_footprint,
    sensors.olei_near_field.resume_distance_m, sensors.olei_near_field.lateral_resume_distance_m);
  output.keepout_required = mission.navigation.keepout.enabled;
  output.keepout_status_topic = mission.navigation.keepout.status_topic;
  output.keepout_frame = mission.frame_id;
  output.publish_period = positive_seconds(
    mission.navigation.runtime.intent_publish_period_s,
    "navigation intent publish period");
  output.odometry_status_timeout = std::min(
    positive_seconds(vehicle.can.feedback_timeout_s[0], "traction feedback timeout"),
    positive_seconds(vehicle.can.feedback_timeout_s[1], "steering feedback timeout"));
  output.c32_scan_timeout = positive_seconds(
    mission.navigation.c32_assessment_timeout_s, "C32 scan timeout");
  output.keepout_status_timeout = positive_seconds(
    mission.navigation.keepout.state_timeout_s, "navigation keepout status timeout");
  output.policy = {
    vehicle.motion.cruise_speed_mps,
    vehicle.motion.effective_wheelbase_m,
    vehicle.motion.normal_steering_limit_deg * kPi / 180.0,
    // Nav2起步斜坡只抬到vehicle.yaml声明的最小有效牵引量；最大牵引量
    // 仅用于最终限幅，不能当作最低速度，否则低速跟踪会在运动与PARK间跳变。
    static_cast<double>(vehicle.motion.minimum_nonzero_traction_demand) *
    vehicle.motion.traction_feedback_speed_per_rpm_mps,
    std::min(vehicle.motion.maximum_steered_wheel_speed_mps,
      static_cast<double>(vehicle.motion.maximum_traction_demand) *
      vehicle.motion.traction_feedback_speed_per_rpm_mps),
    positive_seconds(
      mission.navigation.runtime.cmd_vel_timeout_s,
      "navigation cmd_vel timeout")};

  if (output.publish_period >= output.policy.command_timeout ||
    output.policy.command_timeout >= positive_seconds(
      vehicle.can.intent_timeout_s, "owner intent timeout"))
  {
    throw std::invalid_argument(
            "navigation publish period must be shorter than cmd_vel and owner intent leases");
  }
  std::unordered_set<std::string> topics;
  require_distinct_topic(topics, output.cmd_vel_topic, "cmd_vel topic");
  require_distinct_topic(
    topics, vehicle.can.owner_ros.control_authority_topic,
    "control authority topic");
  require_distinct_topic(topics, output.vehicle_intent_topic, "vehicle intent topic");
  require_distinct_topic(topics, output.hardware_feedback_topic, "hardware feedback topic");
  require_distinct_topic(topics, output.odometry_status_topic, "odometry status topic");
  require_distinct_topic(topics, output.c32_scan_topic, "C32 scan topic");
  require_distinct_topic(topics, output.keepout_status_topic, "keepout status topic");
  require_distinct_topic(topics, output.mission_load_state_topic, "mission load state topic");
  require_distinct_topic(
    topics, mission.navigation.runtime.odometry_topic, "odometry topic");
  if (mission.navigation.costmap_observation_topic != output.c32_scan_topic ||
    output.c32_scan_frame.empty())
  {
    throw std::invalid_argument(
            "navigation costmap input must be the configured C32 scan and frame");
  }
  static_cast<void>(TwistIntentAdapter(output.policy));
  return output;
}

std::vector<tjy_forklift_config::FootprintPoint> navigation_planning_footprint(
  const std::vector<tjy_forklift_config::FootprintPoint> & physical,
  double longitudinal_clearance_m, double lateral_clearance_m)
{
  if (physical.size() < 3U || !std::isfinite(longitudinal_clearance_m) ||
    !std::isfinite(lateral_clearance_m) || longitudinal_clearance_m <= 0.0 ||
    lateral_clearance_m <= 0.0)
  {
    throw std::invalid_argument("invalid navigation Safety-clearance geometry");
  }
  double x_min = physical.front().x_m, x_max = x_min;
  double y_min = physical.front().y_m, y_max = y_min;
  for (const auto & point : physical) {
    if (!std::isfinite(point.x_m) || !std::isfinite(point.y_m)) {
      throw std::invalid_argument("nonfinite navigation physical footprint");
    }
    x_min = std::min(x_min, point.x_m); x_max = std::max(x_max, point.x_m);
    y_min = std::min(y_min, point.y_m); y_max = std::max(y_max, point.y_m);
  }
  if (x_min >= 0.0 || x_max <= 0.0 || y_min >= 0.0 || y_max <= 0.0) {
    throw std::invalid_argument("navigation footprint must contain the body origin");
  }
  // The approved outlines are rectangles. A bounding rectangle remains
  // conservative if a later approved physical outline has more vertices.
  return {{x_min - longitudinal_clearance_m, y_min - lateral_clearance_m},
    {x_min - longitudinal_clearance_m, y_max + lateral_clearance_m},
    {x_max + longitudinal_clearance_m, y_max + lateral_clearance_m},
    {x_max + longitudinal_clearance_m, y_min - lateral_clearance_m}};
}

bool navigation_uses_empty_footprint(tjy_forklift_sensors::C32LoadProfileDecision load) noexcept
{
  // The reused inbox's UNKNOWN result is conservative-empty for sensor return
  // filtering. Planning has the opposite conservative direction: use loaded.
  return load.profile == tjy_forklift_sensors::C32LoadProfile::kAuthoritativeEmpty;
}

C32ScanInbox::C32ScanInbox(
  std::string expected_frame, std::chrono::nanoseconds timeout)
: expected_frame_(std::move(expected_frame)), timeout_(timeout)
{
  if (expected_frame_.empty() || timeout_ <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument("invalid C32 scan inbox configuration");
  }
}

bool C32ScanInbox::observe(
  const sensor_msgs::msg::LaserScan & message,
  const builtin_interfaces::msg::Time & ros_now,
  TimePoint received_at) noexcept
{
  const auto source_ns = stamp_ns(message.header.stamp);
  const auto now_ns = stamp_ns(ros_now);
  const bool source_regressed = last_source_ns_.has_value() &&
    source_ns <= *last_source_ns_;
  if (message.header.frame_id != expected_frame_ || source_ns <= 0 || now_ns <= 0 ||
    source_ns > now_ns || source_regressed)
  {
    source_at_.reset();
    received_at_.reset();
    return false;
  }
  const auto age = std::chrono::nanoseconds(now_ns - source_ns);
  if (age > received_at.time_since_epoch()) {
    source_at_.reset();
    received_at_.reset();
    return false;
  }
  last_source_ns_ = source_ns;
  source_at_ = received_at - age;
  received_at_ = received_at;
  return age < timeout_;
}

bool C32ScanInbox::permits_motion(TimePoint now) const noexcept
{
  return source_at_.has_value() && received_at_.has_value() &&
         now >= *source_at_ && now >= *received_at_ &&
         now - *source_at_ < timeout_ && now - *received_at_ < timeout_;
}

NavigationKeepoutStatusInbox::NavigationKeepoutStatusInbox(
  bool required, std::string expected_frame, std::chrono::nanoseconds timeout)
: required_(required), expected_frame_(std::move(expected_frame)), timeout_(timeout)
{
  if (expected_frame_.empty() || timeout_ <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument("invalid navigation keepout status inbox configuration");
  }
}

bool NavigationKeepoutStatusInbox::observe(
  const tjy_forklift_interfaces::msg::NavigationKeepoutStatus & message,
  TimePoint received_at) noexcept
{
  if (!required_) {
    return false;
  }
  const bool time_regressed = last_time_.has_value() && received_at < *last_time_;
  const bool ready_contradiction = message.ready != (message.issue_mask == 0U);
  const bool ready_identity_invalid = message.ready &&
    (message.task_epoch == 0U || message.mask_revision == 0U);
  bool identity_regressed = false;
  if (latest_.has_value() && message.task_epoch != 0U && latest_->task_epoch != 0U) {
    identity_regressed = message.task_epoch < latest_->task_epoch ||
      (message.task_epoch == latest_->task_epoch &&
      message.mission_revision < latest_->mission_revision);
  }
  if (message.header.frame_id != expected_frame_ || time_regressed ||
    ready_contradiction || ready_identity_invalid || identity_regressed)
  {
    fault_latched_ = true;
    last_time_ = received_at;
    return false;
  }
  latest_ = message;
  received_at_ = received_at;
  last_time_ = received_at;
  return !fault_latched_;
}

bool NavigationKeepoutStatusInbox::permits_motion(TimePoint now) noexcept
{
  if (!required_) {
    return true;
  }
  if (last_time_.has_value() && now < *last_time_) {
    fault_latched_ = true;
  }
  last_time_ = now;
  return !fault_latched_ && latest_.has_value() && received_at_.has_value() &&
         now >= *received_at_ && now - *received_at_ < timeout_ &&
         latest_->ready && latest_->issue_mask == 0U;
}

bool NavigationKeepoutStatusInbox::fault_latched() const noexcept
{
  return fault_latched_;
}

NavigationOdometryStatusInbox::NavigationOdometryStatusInbox(
  std::string expected_frame, std::chrono::nanoseconds timeout)
: expected_frame_(std::move(expected_frame)), timeout_(timeout)
{
  if (expected_frame_.empty() || timeout_ <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument("invalid navigation odometry status inbox configuration");
  }
}

bool NavigationOdometryStatusInbox::observe(
  const tjy_forklift_interfaces::msg::NavigationOdometryStatus & message,
  TimePoint received_at) noexcept
{
  const bool time_regressed = last_time_.has_value() && received_at < *last_time_;
  const bool revision_regressed = latest_.has_value() &&
    message.status_revision < latest_->status_revision;
  const bool conflicting_duplicate = latest_.has_value() &&
    message.status_revision == latest_->status_revision &&
    !same_odometry_status(message, *latest_);
  const bool source_regressed = latest_.has_value() &&
    (message.source_feedback_revision < latest_->source_feedback_revision ||
    message.source_health_revision < latest_->source_health_revision);
  const bool contradictory_validity =
    message.valid != (message.reason_mask == 0U) ||
    (message.valid && (message.source_feedback_revision == 0U ||
    message.source_health_revision == 0U));
  if (message.header.frame_id != expected_frame_ || message.status_revision == 0U ||
    time_regressed || revision_regressed || conflicting_duplicate ||
    source_regressed || contradictory_validity)
  {
    fault_latched_ = true;
    last_time_ = received_at;
    return false;
  }
  latest_ = message;
  received_at_ = received_at;
  last_time_ = received_at;
  return !fault_latched_;
}

bool NavigationOdometryStatusInbox::permits_motion(TimePoint now) noexcept
{
  if (last_time_.has_value() && now < *last_time_) {
    fault_latched_ = true;
  }
  last_time_ = now;
  return !fault_latched_ && latest_.has_value() && received_at_.has_value() &&
         now >= *received_at_ && now - *received_at_ < timeout_ && latest_->valid;
}

bool NavigationOdometryStatusInbox::fault_latched() const noexcept
{
  return fault_latched_;
}

std::uint64_t NavigationOdometryStatusInbox::revision() const noexcept
{
  return latest_.has_value() ? latest_->status_revision : 0U;
}

std::optional<IntentAuthority> decode_owner_authority_ack(
  const tjy_forklift_interfaces::msg::HardwareFeedback & message) noexcept
{
  using Feedback = tjy_forklift_interfaces::msg::HardwareFeedback;
  if (!message.authority_ack_valid || message.accepted_authority_epoch == 0U) {
    return std::nullopt;
  }
  switch (message.accepted_authority) {
    case Feedback::AUTHORITY_NONE:
      return IntentAuthority::kNone;
    case Feedback::AUTHORITY_NAVIGATION:
      return IntentAuthority::kNavigation;
    case Feedback::AUTHORITY_DOCKING:
    case Feedback::AUTHORITY_FORK_HEIGHT:
      return IntentAuthority::kOther;
    default:
      return std::nullopt;
  }
}

tjy_forklift_interfaces::msg::VehicleIntent encode_navigation_intent(
  const NavigationIntent & intent)
{
  if (!intent.publish || intent.authority_epoch == 0U || intent.sequence == 0U ||
    !std::isfinite(intent.linear_x_mps) || !std::isfinite(intent.angular_z_rad_s))
  {
    throw std::invalid_argument("cannot encode an unpublished or malformed navigation intent");
  }
  using Message = tjy_forklift_interfaces::msg::VehicleIntent;
  Message output;
  output.source = Message::SOURCE_NAVIGATION;
  output.authority_epoch = intent.authority_epoch;
  output.sequence = intent.sequence;
  output.kind = intent.park ? Message::KIND_PARK : Message::KIND_BASE_MOTION;
  if (!intent.park) {
    output.linear_x_mps = intent.linear_x_mps;
    output.angular_z_rad_s = intent.angular_z_rad_s;
  }
  return output;
}

TwistIntentLifecycleNode::TwistIntentLifecycleNode(
  tjy_forklift_config::VehicleConfiguration vehicle,
  tjy_forklift_config::MissionConfiguration mission,
  tjy_forklift_sensors::SensorConfiguration sensors,
  const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("forklift_navigation_intent", options),
  config_(make_twist_intent_node_config(vehicle, mission, sensors)),
  adapter_(config_.policy),
  odometry_status_inbox_(vehicle.base_frame, config_.odometry_status_timeout),
  c32_scan_inbox_(config_.c32_scan_frame, config_.c32_scan_timeout),
  keepout_status_inbox_(
    config_.keepout_required, config_.keepout_frame, config_.keepout_status_timeout),
  footprint_load_inbox_(config_.base_frame, config_.load_state_timeout)
{
}

TwistIntentLifecycleNode::CallbackReturn TwistIntentLifecycleNode::on_configure(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (configured_) {
    return CallbackReturn::FAILURE;
  }
  try {
    // A normal publisher is deliberate: lifecycle-inactive navigation must
    // continue issuing SI PARK intents while the owner provides CAN heartbeat.
    publisher_ = rclcpp::create_publisher<
      tjy_forklift_interfaces::msg::VehicleIntent>(
      *this, config_.vehicle_intent_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile());
    footprint_publishers_[0] = create_publisher<geometry_msgs::msg::Polygon>(
      "/local_costmap/footprint", rclcpp::QoS(1).reliable().transient_local());
    footprint_publishers_[1] = create_publisher<geometry_msgs::msg::Polygon>(
      "/global_costmap/footprint", rclcpp::QoS(1).reliable().transient_local());
    load_subscription_ = create_subscription<tjy_forklift_interfaces::msg::MissionLoadState>(
      config_.mission_load_state_topic, rclcpp::QoS(1).reliable().durability_volatile(),
      [this](const tjy_forklift_interfaces::msg::MissionLoadState::ConstSharedPtr message) {
        mission_load_callback(*message);
      });
    twist_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      config_.cmd_vel_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
      [this](const geometry_msgs::msg::Twist::ConstSharedPtr message) {
        twist_callback(*message);
      });
    feedback_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::HardwareFeedback>(
      config_.hardware_feedback_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile(),
      [this](
        const tjy_forklift_interfaces::msg::HardwareFeedback::ConstSharedPtr message) {
        feedback_callback(*message);
      });
    odometry_status_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::NavigationOdometryStatus>(
      config_.odometry_status_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile(),
      [this](
        const tjy_forklift_interfaces::msg::NavigationOdometryStatus::ConstSharedPtr message) {
        odometry_status_callback(*message);
      });
    c32_scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      config_.c32_scan_topic, rclcpp::SensorDataQoS().keep_last(1),
      [this](const sensor_msgs::msg::LaserScan::ConstSharedPtr message) {
        c32_scan_callback(*message);
      });
    if (config_.keepout_required) {
      keepout_status_subscription_ = create_subscription<
        tjy_forklift_interfaces::msg::NavigationKeepoutStatus>(
        config_.keepout_status_topic,
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
        [this](
          const tjy_forklift_interfaces::msg::NavigationKeepoutStatus::ConstSharedPtr message) {
          keepout_status_callback(*message);
        });
    }
    timer_ = create_wall_timer(config_.publish_period, [this]() {heartbeat_callback();});
    configured_ = true;
    lifecycle_active_ = false;
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "navigation intent configure failed closed: %s", error.what());
    reset_ros_resources_locked();
    return CallbackReturn::ERROR;
  } catch (...) {
    RCLCPP_ERROR(get_logger(), "navigation intent configure failed closed: unknown error");
    reset_ros_resources_locked();
    return CallbackReturn::ERROR;
  }
}

TwistIntentLifecycleNode::CallbackReturn TwistIntentLifecycleNode::on_activate(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || lifecycle_active_ || runtime_fault_latched_) {
    return CallbackReturn::FAILURE;
  }
  lifecycle_active_ = true;
  last_footprint_empty_.reset();
  publish_planning_footprint_locked(std::chrono::steady_clock::now());
  keepout_status_seen_after_activation_ = !config_.keepout_required;
  publish_locked(adapter_.heartbeat(std::chrono::steady_clock::now(), true));
  return CallbackReturn::SUCCESS;
}

TwistIntentLifecycleNode::CallbackReturn TwistIntentLifecycleNode::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  keepout_status_seen_after_activation_ = false;
  publish_locked(adapter_.heartbeat(std::chrono::steady_clock::now(), false));
  return CallbackReturn::SUCCESS;
}

TwistIntentLifecycleNode::CallbackReturn TwistIntentLifecycleNode::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  keepout_status_seen_after_activation_ = false;
  publish_locked(adapter_.heartbeat(std::chrono::steady_clock::now(), false));
  reset_ros_resources_locked();
  return CallbackReturn::SUCCESS;
}

TwistIntentLifecycleNode::CallbackReturn TwistIntentLifecycleNode::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  keepout_status_seen_after_activation_ = false;
  publish_locked(adapter_.heartbeat(std::chrono::steady_clock::now(), false));
  return CallbackReturn::SUCCESS;
}

TwistIntentLifecycleNode::CallbackReturn TwistIntentLifecycleNode::on_error(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  latch_runtime_fault_locked("lifecycle error");
  publish_locked(adapter_.force_park(
      std::chrono::steady_clock::now(), TwistIntentIssue::kRuntimeFault));
  return CallbackReturn::SUCCESS;
}

void TwistIntentLifecycleNode::twist_callback(
  const geometry_msgs::msg::Twist & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto steady_now = std::chrono::steady_clock::now();
    const auto hold_reason = motion_hold_reason_locked(steady_now);
    if (hold_reason.has_value()) {
      publish_locked(adapter_.force_park(
          steady_now, *hold_reason));
      return;
    }
    publish_locked(adapter_.observe_twist(
        message, steady_now, lifecycle_active_ && !runtime_fault_latched_));
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_runtime_fault_locked("cmd_vel callback exception");
  }
}

void TwistIntentLifecycleNode::odometry_status_callback(
  const tjy_forklift_interfaces::msg::NavigationOdometryStatus & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto steady_now = std::chrono::steady_clock::now();
    if (!odometry_status_inbox_.observe(message, steady_now)) {
      latch_runtime_fault_locked("malformed or regressed control odometry status");
      publish_locked(adapter_.force_park(
          steady_now, TwistIntentIssue::kRuntimeFault));
      return;
    }
    const auto hold_reason = motion_hold_reason_locked(steady_now);
    if (hold_reason.has_value()) {
      publish_locked(adapter_.force_park(
          steady_now, *hold_reason));
    }
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_runtime_fault_locked("control odometry status callback exception");
  }
}

void TwistIntentLifecycleNode::c32_scan_callback(
  const sensor_msgs::msg::LaserScan & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto steady_now = std::chrono::steady_clock::now();
    if (!c32_scan_inbox_.observe(message, this->now(), steady_now)) {
      publish_locked(adapter_.force_park(
          steady_now, TwistIntentIssue::kC32Unavailable));
      return;
    }
    const auto hold_reason = motion_hold_reason_locked(steady_now);
    if (hold_reason.has_value()) {
      publish_locked(adapter_.force_park(steady_now, *hold_reason));
    }
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    // A failed clock/publisher can also fail an immediate retry. Preserve the
    // existing PARK latch and let the normal heartbeat attempt publication.
    latch_runtime_fault_locked("C32 scan callback exception");
  }
}

void TwistIntentLifecycleNode::keepout_status_callback(
  const tjy_forklift_interfaces::msg::NavigationKeepoutStatus & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto steady_now = std::chrono::steady_clock::now();
    if (!keepout_status_inbox_.observe(message, steady_now)) {
      if (keepout_status_inbox_.fault_latched()) {
        latch_runtime_fault_locked("malformed or regressed navigation keepout status");
      }
      publish_locked(adapter_.force_park(
          steady_now, TwistIntentIssue::kKeepoutUnavailable));
      return;
    }
    // mask_revision不是跨Navigation进程的持久序号；只要求本次激活后实际收到
    // 一条新鲜ready状态，避免生命周期重启后被旧计数永久卡住。
    if (lifecycle_active_ && message.ready) {
      keepout_status_seen_after_activation_ = true;
    }
    const auto hold_reason = motion_hold_reason_locked(steady_now);
    if (hold_reason.has_value()) {
      publish_locked(adapter_.force_park(steady_now, *hold_reason));
    }
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_runtime_fault_locked("navigation keepout status callback exception");
  }
}

void TwistIntentLifecycleNode::feedback_callback(
  const tjy_forklift_interfaces::msg::HardwareFeedback & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!message.authority_ack_valid) {
      return;
    }
    const auto authority = decode_owner_authority_ack(message);
    if (!authority.has_value()) {
      latch_runtime_fault_locked("malformed owner authority acknowledgement");
      return;
    }
    const bool changed = message.accepted_authority_epoch != adapter_.authority_epoch() ||
      *authority != adapter_.authority();
    const auto now = std::chrono::steady_clock::now();
    if (!adapter_.observe_authority_ack(
        *authority, message.accepted_authority_epoch, now))
    {
      latch_runtime_fault_locked("regressed owner authority acknowledgement");
      return;
    }
    if (changed) {
      publish_locked(adapter_.heartbeat(now, lifecycle_active_));
    }
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_runtime_fault_locked("hardware feedback callback exception");
  }
}

void TwistIntentLifecycleNode::heartbeat_callback() noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto steady_now = std::chrono::steady_clock::now();
    publish_planning_footprint_locked(steady_now);
    const auto hold_reason = motion_hold_reason_locked(steady_now);
    if (hold_reason.has_value()) {
      publish_locked(adapter_.force_park(
          steady_now, *hold_reason));
      return;
    }
    publish_locked(adapter_.heartbeat(
        steady_now, lifecycle_active_ && !runtime_fault_latched_));
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_runtime_fault_locked("navigation intent heartbeat exception");
  }
}

void TwistIntentLifecycleNode::mission_load_callback(
  const tjy_forklift_interfaces::msg::MissionLoadState & message) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_) {return;}
  try {
    const auto now = std::chrono::steady_clock::now();
    static_cast<void>(footprint_load_inbox_.observe(message, now));
    publish_planning_footprint_locked(now);
  } catch (...) {
    latch_runtime_fault_locked("navigation footprint projection failed");
  }
}

void TwistIntentLifecycleNode::publish_planning_footprint_locked(
  std::chrono::steady_clock::time_point now)
{
  if (!configured_ || !lifecycle_active_) {return;}
  const bool empty = navigation_uses_empty_footprint(footprint_load_inbox_.evaluate(now));
  if (last_footprint_empty_.has_value() && *last_footprint_empty_ == empty) {return;}
  const auto & shape = empty ? config_.empty_planning_footprint : config_.loaded_planning_footprint;
  geometry_msgs::msg::Polygon message;
  for (const auto & point : shape) {
    geometry_msgs::msg::Point32 output;
    output.x = static_cast<float>(point.x_m);
    output.y = static_cast<float>(point.y_m);
    message.points.push_back(output);
  }
  for (const auto & publisher : footprint_publishers_) {
    if (publisher) {publisher->publish(message);}
  }
  last_footprint_empty_ = empty;
}

std::optional<TwistIntentIssue> TwistIntentLifecycleNode::motion_hold_reason_locked(
  std::chrono::steady_clock::time_point steady_now) noexcept
{
  if (!lifecycle_active_ || runtime_fault_latched_) {
    return TwistIntentIssue::kLifecycleInactive;
  }
  // 控制里程计继续提供给Nav2做速度反馈，但不在导航出口重复阻断车辆。
  // CAN反馈新鲜度、链路状态和控制器故障由唯一Owner直接约束；这里再次
  // 门禁同一证据会让静止启动时的有效Nav2指令永久退化为PARK。
  if (!c32_scan_inbox_.permits_motion(steady_now)) {
    return TwistIntentIssue::kC32Unavailable;
  }
  if (config_.keepout_required &&
    (!keepout_status_seen_after_activation_ ||
    !keepout_status_inbox_.permits_motion(steady_now)))
  {
    return TwistIntentIssue::kKeepoutUnavailable;
  }
  return std::nullopt;
}

void TwistIntentLifecycleNode::publish_locked(const NavigationIntent & intent)
{
  if (!intent.publish || !publisher_) {
    return;
  }
  if (!last_logged_park_.has_value() || !last_logged_issue_mask_.has_value() ||
    *last_logged_park_ != intent.park ||
    *last_logged_issue_mask_ != intent.issue_mask)
  {
    if (intent.park) {
      RCLCPP_WARN(
        get_logger(),
        "导航出口=PARK，原因=0x%08x，权限代=%lu，序号=%lu",
        static_cast<unsigned>(intent.issue_mask),
        static_cast<unsigned long>(intent.authority_epoch),
        static_cast<unsigned long>(intent.sequence));
    } else {
      RCLCPP_INFO(
        get_logger(),
        "导航出口=前进，线速度=%.4f m/s，角速度=%.4f rad/s，原因=0x%08x，序号=%lu",
        intent.linear_x_mps, intent.angular_z_rad_s,
        static_cast<unsigned>(intent.issue_mask),
        static_cast<unsigned long>(intent.sequence));
    }
    last_logged_park_ = intent.park;
    last_logged_issue_mask_ = intent.issue_mask;
  }
  auto message = encode_navigation_intent(intent);
  message.header.stamp = this->now();
  publisher_->publish(message);
}

void TwistIntentLifecycleNode::latch_runtime_fault_locked(const char * reason) noexcept
{
  runtime_fault_latched_ = true;
  lifecycle_active_ = false;
  static_cast<void>(adapter_.force_park(
      std::chrono::steady_clock::now(), TwistIntentIssue::kRuntimeFault));
  if (!fault_logged_) {
    fault_logged_ = true;
    RCLCPP_ERROR(get_logger(), "navigation intent latched parking hold: %s", reason);
  }
}

void TwistIntentLifecycleNode::reset_ros_resources_locked() noexcept
{
  if (timer_) {
    timer_->cancel();
  }
  timer_.reset();
  load_subscription_.reset();
  for (auto & publisher : footprint_publishers_) {publisher.reset();}
  footprint_load_inbox_ = tjy_forklift_sensors::C32MissionLoadInbox(
    config_.base_frame, config_.load_state_timeout);
  last_footprint_empty_.reset();
  feedback_subscription_.reset();
  keepout_status_subscription_.reset();
  c32_scan_subscription_.reset();
  odometry_status_subscription_.reset();
  twist_subscription_.reset();
  publisher_.reset();
  configured_ = false;
  keepout_status_seen_after_activation_ = false;
  last_logged_park_.reset();
  last_logged_issue_mask_.reset();
}

}  // namespace tjy_forklift_navigation
