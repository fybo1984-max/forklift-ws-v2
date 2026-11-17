#include "tjy_forklift_localization/localization_runtime_lifecycle_node.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "cartographer_ros_msgs/msg/status_code.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "tf2/time.h"
#include "tf2/transform_datatypes.h"
#include "tf2_ros/transform_listener.h"

namespace tjy_forklift_localization
{
namespace
{

using Readiness = tjy_forklift_interfaces::msg::BringupReadiness;

static_assert(
  static_cast<std::uint8_t>(LocalizationReadinessGateLevel::kFieldAccepted) ==
  Readiness::GATE_FIELD_ACCEPTED);
static_assert(
  static_cast<std::uint8_t>(LocalizationReadinessRuntimeState::kFault) ==
  Readiness::STATE_FAULT);

constexpr char kTrackedPoseTopic[] = "tracked_pose_topic";
constexpr char kQualityTopic[] = "quality_topic";
constexpr char kDiagnosticsTopic[] = "diagnostics_topic";
constexpr char kMapFrame[] = "map_frame";
constexpr char kOdomFrame[] = "odom_frame";
constexpr char kBaseFrame[] = "base_frame";
constexpr char kCartographerNodeFqn[] = "cartographer_node_fqn";
constexpr char kQualityNodeFqn[] = "quality_node_fqn";
constexpr char kMaximumAgeSeconds[] = "maximum_age_s";
constexpr char kTrajectoryConfigurationDirectory[] = "trajectory_configuration_directory";
constexpr char kTrajectoryConfigurationBasename[] = "trajectory_configuration_basename";
constexpr char kTrajectoryStartService[] = "trajectory_start_service";
constexpr char kTrajectoryInitialX[] = "trajectory_initial_x_m";
constexpr char kTrajectoryInitialY[] = "trajectory_initial_y_m";
constexpr char kTrajectoryInitialZ[] = "trajectory_initial_z_m";
constexpr char kTrajectoryInitialYaw[] = "trajectory_initial_yaw_rad";
constexpr char kTrajectoryRelativeToId[] = "trajectory_relative_to_id";

bool valid_absolute_name(const std::string & value)
{
  return value.size() > 1U && value.front() == '/' && value.back() != '/' &&
         value.find("//") == std::string::npos &&
         value.find_first_of(" \t\r\n") == std::string::npos;
}

bool valid_frame(const std::string & value)
{
  return !value.empty() && value.front() != '/' && value.back() != '/' &&
         value.find("//") == std::string::npos &&
         value.find_first_of(" \t\r\n") == std::string::npos;
}

std::string required_string(
  const rclcpp_lifecycle::LifecycleNode & node, const char * name)
{
  std::string output;
  if (!node.get_parameter(name, output) || output.empty()) {
    throw std::invalid_argument(std::string("required parameter is unset: ") + name);
  }
  return output;
}

std::chrono::nanoseconds required_positive_duration(
  const rclcpp_lifecycle::LifecycleNode & node, const char * name)
{
  double seconds{};
  if (!node.get_parameter(name, seconds) || !std::isfinite(seconds) || seconds <= 0.0) {
    throw std::invalid_argument(std::string(name) + " must be positive finite seconds");
  }
  const auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(seconds));
  if (duration <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument(std::string(name) + " is below clock resolution");
  }
  return duration;
}

double required_finite_double(
  const rclcpp_lifecycle::LifecycleNode & node, const char * name)
{
  double output{};
  if (!node.get_parameter(name, output) || !std::isfinite(output)) {
    throw std::invalid_argument(std::string(name) + " must be finite");
  }
  return output;
}

bool finite_transform(const geometry_msgs::msg::TransformStamped & transform)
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
  const double norm = rotation.x * rotation.x + rotation.y * rotation.y +
    rotation.z * rotation.z + rotation.w * rotation.w;
  return norm > 1.0e-12 && std::abs(norm - 1.0) <= 1.0e-3;
}

diagnostic_msgs::msg::KeyValue key_value(
  const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue output;
  output.key = key;
  output.value = value;
  return output;
}

}  // namespace

void validate_cartographer_trajectory_start_config(
  const CartographerTrajectoryStartConfig & config)
{
  const std::filesystem::path directory(config.configuration_directory);
  const std::filesystem::path basename(config.configuration_basename);
  if (!valid_absolute_name(config.service_name) || !directory.is_absolute() ||
    config.configuration_directory.empty() || config.configuration_basename.empty() ||
    basename.has_parent_path() || basename.extension() != ".lua" ||
    !std::isfinite(config.tracking_x_m) || !std::isfinite(config.tracking_y_m) ||
    !std::isfinite(config.tracking_z_m) || !std::isfinite(config.tracking_yaw_rad) ||
    config.relative_to_trajectory_id < 0)
  {
    throw std::invalid_argument("Cartographer trajectory start contract is invalid");
  }
}

cartographer_ros_msgs::srv::StartTrajectory::Request
make_cartographer_start_trajectory_request(
  const CartographerTrajectoryStartConfig & config)
{
  validate_cartographer_trajectory_start_config(config);
  cartographer_ros_msgs::srv::StartTrajectory::Request output;
  output.configuration_directory = config.configuration_directory;
  output.configuration_basename = config.configuration_basename;
  output.use_initial_pose = true;
  output.initial_pose.position.x = config.tracking_x_m;
  output.initial_pose.position.y = config.tracking_y_m;
  output.initial_pose.position.z = config.tracking_z_m;
  output.initial_pose.orientation.z = std::sin(config.tracking_yaw_rad / 2.0);
  output.initial_pose.orientation.w = std::cos(config.tracking_yaw_rad / 2.0);
  output.relative_to_trajectory_id = config.relative_to_trajectory_id;
  return output;
}

void validate_localization_runtime_node_config(
  const LocalizationRuntimeNodeConfig & config)
{
  if (!valid_absolute_name(config.tracked_pose_topic) ||
    !valid_absolute_name(config.quality_topic) ||
    !valid_absolute_name(config.diagnostics_topic) ||
    !valid_absolute_name(config.cartographer_node_fqn) ||
    !valid_absolute_name(config.quality_node_fqn))
  {
    throw std::invalid_argument("localization runtime topics and node identities must be absolute");
  }
  if (!valid_frame(config.map_frame) || !valid_frame(config.odom_frame) ||
    !valid_frame(config.base_frame))
  {
    throw std::invalid_argument("localization runtime frames must be relative ROS frame names");
  }
  const std::set<std::string> topics{
    config.tracked_pose_topic, config.quality_topic, config.diagnostics_topic};
  const std::set<std::string> frames{
    config.map_frame, config.odom_frame, config.base_frame};
  if (topics.size() != 3U || frames.size() != 3U ||
    config.cartographer_node_fqn == config.quality_node_fqn ||
    config.maximum_age <= std::chrono::nanoseconds::zero() ||
    config.heartbeat_period <= std::chrono::nanoseconds::zero() ||
    config.heartbeat_period > config.maximum_age)
  {
    throw std::invalid_argument("localization runtime topology or leases are contradictory");
  }
  validate_cartographer_trajectory_start_config(config.trajectory_start);
}

void validate_localization_readiness_node_config(
  const LocalizationReadinessNodeConfig & config)
{
  if (!valid_absolute_name(config.topic) ||
    config.heartbeat_period <= std::chrono::nanoseconds::zero() ||
    config.gate_level == LocalizationReadinessGateLevel::kMissing)
  {
    throw std::invalid_argument("localization readiness topic, period or gate is invalid");
  }
}

LocalizationReadinessRuntimeState localization_runtime_state_from_lifecycle(
  std::uint8_t lifecycle_state_id) noexcept
{
  switch (lifecycle_state_id) {
    case lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED:
      return LocalizationReadinessRuntimeState::kUnconfigured;
    case lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE:
      return LocalizationReadinessRuntimeState::kInactive;
    case lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE:
      return LocalizationReadinessRuntimeState::kActive;
    case lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED:
      return LocalizationReadinessRuntimeState::kFault;
    default:
      return LocalizationReadinessRuntimeState::kUnknown;
  }
}

Readiness make_localization_readiness_message(
  const LocalizationReadinessReport & report,
  const builtin_interfaces::msg::Time & stamp) noexcept
{
  Readiness output;
  output.header.stamp = stamp;
  output.module = output.MODULE_LOCALIZATION;
  output.gate_level = static_cast<std::uint8_t>(report.gate_level);
  output.runtime_state = static_cast<std::uint8_t>(report.runtime_state);
  output.healthy = report.healthy;
  output.hold_heartbeat_confirmed = false;
  output.feedback_fresh = false;
  output.evidence_revision = report.evidence_revision;
  return output;
}

LocalizationRuntimeLifecycleNode::LocalizationRuntimeLifecycleNode(
  LocalizationReadinessNodeConfig readiness_config,
  const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("forklift_localization_runtime", options),
  readiness_config_(std::move(readiness_config))
{
  validate_localization_readiness_node_config(readiness_config_);
  declare_parameter(kTrackedPoseTopic, rclcpp::ParameterType::PARAMETER_STRING);
  declare_parameter(kQualityTopic, rclcpp::ParameterType::PARAMETER_STRING);
  declare_parameter(kDiagnosticsTopic, rclcpp::ParameterType::PARAMETER_STRING);
  declare_parameter(kMapFrame, rclcpp::ParameterType::PARAMETER_STRING);
  declare_parameter(kOdomFrame, rclcpp::ParameterType::PARAMETER_STRING);
  declare_parameter(kBaseFrame, rclcpp::ParameterType::PARAMETER_STRING);
  declare_parameter(kCartographerNodeFqn, rclcpp::ParameterType::PARAMETER_STRING);
  declare_parameter(kQualityNodeFqn, rclcpp::ParameterType::PARAMETER_STRING);
  declare_parameter(kMaximumAgeSeconds, rclcpp::ParameterType::PARAMETER_DOUBLE);
  declare_parameter(kTrajectoryConfigurationDirectory, rclcpp::ParameterType::PARAMETER_STRING);
  declare_parameter(kTrajectoryConfigurationBasename, rclcpp::ParameterType::PARAMETER_STRING);
  declare_parameter(kTrajectoryStartService, rclcpp::ParameterType::PARAMETER_STRING);
  declare_parameter(kTrajectoryInitialX, rclcpp::ParameterType::PARAMETER_DOUBLE);
  declare_parameter(kTrajectoryInitialY, rclcpp::ParameterType::PARAMETER_DOUBLE);
  declare_parameter(kTrajectoryInitialZ, rclcpp::ParameterType::PARAMETER_DOUBLE);
  declare_parameter(kTrajectoryInitialYaw, rclcpp::ParameterType::PARAMETER_DOUBLE);
  declare_parameter(kTrajectoryRelativeToId, rclcpp::ParameterType::PARAMETER_INTEGER);
  readiness_publisher_ = create_publisher<Readiness>(
    readiness_config_.topic,
    rclcpp::QoS(rclcpp::KeepLast(32)).reliable().durability_volatile());
  heartbeat_timer_ = create_wall_timer(
    readiness_config_.heartbeat_period, [this]() {heartbeat_callback();});
  publish_locked(LocalizationRuntimeEvidence::Clock::now());
}

LocalizationRuntimeNodeConfig LocalizationRuntimeLifecycleNode::read_required_config() const
{
  LocalizationRuntimeNodeConfig output;
  output.tracked_pose_topic = required_string(*this, kTrackedPoseTopic);
  output.quality_topic = required_string(*this, kQualityTopic);
  output.diagnostics_topic = required_string(*this, kDiagnosticsTopic);
  output.map_frame = required_string(*this, kMapFrame);
  output.odom_frame = required_string(*this, kOdomFrame);
  output.base_frame = required_string(*this, kBaseFrame);
  output.cartographer_node_fqn = required_string(*this, kCartographerNodeFqn);
  output.quality_node_fqn = required_string(*this, kQualityNodeFqn);
  output.maximum_age = required_positive_duration(*this, kMaximumAgeSeconds);
  output.heartbeat_period = output.maximum_age / 2;
  output.trajectory_start.configuration_directory =
    required_string(*this, kTrajectoryConfigurationDirectory);
  output.trajectory_start.configuration_basename =
    required_string(*this, kTrajectoryConfigurationBasename);
  output.trajectory_start.service_name = required_string(*this, kTrajectoryStartService);
  output.trajectory_start.tracking_x_m = required_finite_double(*this, kTrajectoryInitialX);
  output.trajectory_start.tracking_y_m = required_finite_double(*this, kTrajectoryInitialY);
  output.trajectory_start.tracking_z_m = required_finite_double(*this, kTrajectoryInitialZ);
  output.trajectory_start.tracking_yaw_rad =
    required_finite_double(*this, kTrajectoryInitialYaw);
  std::int64_t relative_to_id{};
  if (!get_parameter(kTrajectoryRelativeToId, relative_to_id) || relative_to_id < 0 ||
    relative_to_id > std::numeric_limits<std::int32_t>::max())
  {
    throw std::invalid_argument("trajectory_relative_to_id must be a nonnegative int32");
  }
  output.trajectory_start.relative_to_trajectory_id =
    static_cast<std::int32_t>(relative_to_id);
  validate_localization_runtime_node_config(output);
  return output;
}

LocalizationRuntimeLifecycleNode::CallbackReturn
LocalizationRuntimeLifecycleNode::on_configure(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (configured_) {
    return CallbackReturn::FAILURE;
  }
  try {
    config_ = read_required_config();
    evidence_ = std::make_unique<LocalizationRuntimeEvidence>(
      LocalizationRuntimeEvidenceConfig{config_.maximum_age});
    LocalizationRosAdapterPolicy pose_policy;
    pose_policy.quality.expected_map_frame = config_.map_frame;
    pose_policy.quality.maximum_age = config_.maximum_age;
    pose_policy.quality.maximum_future_skew = std::chrono::nanoseconds::zero();
    raw_pose_adapter_ = std::make_unique<LocalizationRosAdapter>(pose_policy);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(
      *tf_buffer_, this, false);
    diagnostic_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      config_.diagnostics_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile());
    tracked_pose_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      config_.tracked_pose_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
      [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
        tracked_pose_callback(*message);
      });
    quality_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::LocalizationQuality>(
      config_.quality_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
      [this](const tjy_forklift_interfaces::msg::LocalizationQuality::ConstSharedPtr message) {
        quality_callback(*message);
      });
    trajectory_start_client_ = create_client<cartographer_ros_msgs::srv::StartTrajectory>(
      config_.trajectory_start.service_name);
    trajectory_start_requested_ = false;
    trajectory_started_ = false;
    trajectory_start_detail_ = "waiting for Cartographer start service";
    configured_ = true;
    lifecycle_active_ = false;
    const auto now = LocalizationRuntimeEvidence::Clock::now();
    refresh_graph_and_tf_locked(now);
    publish_locked(now);
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "localization runtime configure failed: %s", error.what());
    reset_ros_resources_locked();
    return CallbackReturn::FAILURE;
  } catch (...) {
    RCLCPP_ERROR(get_logger(), "localization runtime configure failed: unknown error");
    reset_ros_resources_locked();
    return CallbackReturn::FAILURE;
  }
}

LocalizationRuntimeLifecycleNode::CallbackReturn
LocalizationRuntimeLifecycleNode::on_activate(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || lifecycle_active_ || !evidence_) {
    return CallbackReturn::FAILURE;
  }
  const auto now = LocalizationRuntimeEvidence::Clock::now();
  refresh_graph_and_tf_locked(now);
  // ACTIVE是启动本模块子链的触发点，不代表定位已经可用。Cartographer、
  // quality、tracked pose和TF未全部新鲜前，readiness始终保持不健康。
  lifecycle_active_ = true;
  maybe_start_cartographer_locked();
  publish_locked(now);
  return CallbackReturn::SUCCESS;
}

LocalizationRuntimeLifecycleNode::CallbackReturn
LocalizationRuntimeLifecycleNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  publish_locked(LocalizationRuntimeEvidence::Clock::now());
  return CallbackReturn::SUCCESS;
}

LocalizationRuntimeLifecycleNode::CallbackReturn
LocalizationRuntimeLifecycleNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  publish_locked(LocalizationRuntimeEvidence::Clock::now());
  reset_ros_resources_locked();
  return CallbackReturn::SUCCESS;
}

LocalizationRuntimeLifecycleNode::CallbackReturn
LocalizationRuntimeLifecycleNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  publish_locked(LocalizationRuntimeEvidence::Clock::now());
  return CallbackReturn::SUCCESS;
}

LocalizationRuntimeLifecycleNode::CallbackReturn
LocalizationRuntimeLifecycleNode::on_error(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  if (evidence_) {
    evidence_->latch_fault();
  }
  publish_locked(LocalizationRuntimeEvidence::Clock::now());
  return CallbackReturn::SUCCESS;
}

void LocalizationRuntimeLifecycleNode::tracked_pose_callback(
  const geometry_msgs::msg::PoseStamped & message) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || !raw_pose_adapter_ || !evidence_) {
    return;
  }
  const auto now = LocalizationRuntimeEvidence::Clock::now();
  try {
    const auto raw = raw_pose_adapter_->observe_pose(message, this->now(), now);
    static_cast<void>(evidence_->observe_tracked_pose(raw.motion_permitted, now));
  } catch (...) {
    evidence_->latch_fault();
  }
  publish_locked(now);
}

void LocalizationRuntimeLifecycleNode::quality_callback(
  const tjy_forklift_interfaces::msg::LocalizationQuality & message) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || !evidence_) {
    return;
  }
  const auto now = LocalizationRuntimeEvidence::Clock::now();
  if (message.header.frame_id != config_.map_frame ||
    message.motion_permitted != (message.issue_mask == 0U))
  {
    evidence_->latch_fault();
  } else {
    static_cast<void>(evidence_->observe_quality(
        message.motion_permitted, message.issue_mask, message.revision, now));
  }
  publish_locked(now);
}

void LocalizationRuntimeLifecycleNode::heartbeat_callback() noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  const auto now = LocalizationRuntimeEvidence::Clock::now();
  if (configured_ && evidence_) {
    refresh_graph_and_tf_locked(now);
    maybe_start_cartographer_locked();
  }
  publish_locked(now);
}

void LocalizationRuntimeLifecycleNode::maybe_start_cartographer_locked() noexcept
{
  if (!configured_ || !lifecycle_active_ || trajectory_start_requested_ ||
    trajectory_started_ || !trajectory_start_client_ || !evidence_ ||
    !trajectory_start_client_->service_is_ready())
  {
    return;
  }
  try {
    auto request = std::make_shared<cartographer_ros_msgs::srv::StartTrajectory::Request>(
      make_cartographer_start_trajectory_request(config_.trajectory_start));
    trajectory_start_requested_ = true;
    trajectory_start_detail_ = "request sent";
    static_cast<void>(trajectory_start_client_->async_send_request(
        request,
        [this](
          rclcpp::Client<cartographer_ros_msgs::srv::StartTrajectory>::SharedFuture future)
        {
          trajectory_start_response(std::move(future));
        }));
  } catch (const std::exception & error) {
    trajectory_start_requested_ = true;
    trajectory_start_detail_ = std::string("request failed: ") + error.what();
    evidence_->latch_fault();
  } catch (...) {
    trajectory_start_requested_ = true;
    trajectory_start_detail_ = "request failed: unknown error";
    evidence_->latch_fault();
  }
}

void LocalizationRuntimeLifecycleNode::trajectory_start_response(
  rclcpp::Client<cartographer_ros_msgs::srv::StartTrajectory>::SharedFuture future) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || !evidence_) {
    return;
  }
  try {
    const auto response = future.get();
    if (!response || response->status.code !=
      cartographer_ros_msgs::msg::StatusCode::OK)
    {
      trajectory_start_detail_ = response ?
        "rejected: " + response->status.message : "rejected: empty response";
      evidence_->latch_fault();
    } else {
      trajectory_started_ = true;
      trajectory_start_detail_ = "started trajectory " +
        std::to_string(response->trajectory_id);
      RCLCPP_INFO(
        get_logger(),
        "Cartographer seeded trajectory %d from tracking pose (%.3f, %.3f, %.3f, yaw %.3f)",
        response->trajectory_id, config_.trajectory_start.tracking_x_m,
        config_.trajectory_start.tracking_y_m, config_.trajectory_start.tracking_z_m,
        config_.trajectory_start.tracking_yaw_rad);
    }
  } catch (const std::exception & error) {
    trajectory_start_detail_ = std::string("response failed: ") + error.what();
    evidence_->latch_fault();
  } catch (...) {
    trajectory_start_detail_ = "response failed: unknown error";
    evidence_->latch_fault();
  }
  publish_locked(LocalizationRuntimeEvidence::Clock::now());
}

void LocalizationRuntimeLifecycleNode::refresh_graph_and_tf_locked(
  std::chrono::steady_clock::time_point steady_now) noexcept
{
  if (!evidence_) {
    return;
  }
  try {
    const auto names = get_node_names();
    const auto cartographer_count = static_cast<std::size_t>(std::count(
        names.begin(), names.end(), config_.cartographer_node_fqn));
    const auto quality_count = static_cast<std::size_t>(std::count(
        names.begin(), names.end(), config_.quality_node_fqn));
    static_cast<void>(evidence_->observe_graph(
        cartographer_count == 1U, quality_count == 1U, steady_now));
  } catch (...) {
    static_cast<void>(evidence_->observe_graph(false, false, steady_now));
  }

  bool valid = false;
  bool source_fresh = false;
  try {
    if (!tf_buffer_) {
      throw std::runtime_error("TF buffer is unavailable");
    }
    const auto map_to_odom = tf_buffer_->lookupTransform(
      config_.map_frame, config_.odom_frame, tf2::TimePointZero);
    const auto odom_to_base = tf_buffer_->lookupTransform(
      config_.odom_frame, config_.base_frame, tf2::TimePointZero);
    valid = map_to_odom.header.frame_id == config_.map_frame &&
      map_to_odom.child_frame_id == config_.odom_frame &&
      odom_to_base.header.frame_id == config_.odom_frame &&
      odom_to_base.child_frame_id == config_.base_frame &&
      finite_transform(map_to_odom) && finite_transform(odom_to_base);
    const auto ros_now = now();
    const auto map_stamp = rclcpp::Time(map_to_odom.header.stamp);
    const auto base_stamp = rclcpp::Time(odom_to_base.header.stamp);
    const auto max_age = rclcpp::Duration(config_.maximum_age);
    source_fresh = map_stamp.nanoseconds() > 0 && base_stamp.nanoseconds() > 0 &&
      ros_now >= map_stamp && ros_now >= base_stamp &&
      ros_now - map_stamp < max_age && ros_now - base_stamp < max_age;
  } catch (...) {
    valid = false;
    source_fresh = false;
  }
  static_cast<void>(evidence_->observe_tf(valid, source_fresh, steady_now));
}

void LocalizationRuntimeLifecycleNode::publish_locked(
  std::chrono::steady_clock::time_point steady_now) noexcept
{
  try {
    LocalizationRuntimeEvidenceSnapshot snapshot;
    if (evidence_) {
      snapshot = evidence_->evaluate(steady_now, lifecycle_active_);
    }
    publish_readiness_locked(snapshot);
    if (!configured_ || !evidence_ || !diagnostic_publisher_) {
      return;
    }
    diagnostic_msgs::msg::DiagnosticArray output;
    output.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "forklift.localization.runtime";
    status.hardware_id = "cartographer_ros_2d_frozen_map";
    status.level = snapshot.ready ?
      diagnostic_msgs::msg::DiagnosticStatus::OK :
      diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    status.message = snapshot.ready ?
      "complete localization runtime evidence ready" :
      "localization runtime evidence is incomplete";
    status.values.push_back(key_value("ready", snapshot.ready ? "true" : "false"));
    status.values.push_back(key_value("issue_mask", std::to_string(snapshot.issue_mask)));
    status.values.push_back(key_value("revision", std::to_string(snapshot.revision)));
    status.values.push_back(key_value(
        "cartographer_present", snapshot.cartographer_present ? "true" : "false"));
    status.values.push_back(key_value(
        "quality_node_present", snapshot.quality_node_present ? "true" : "false"));
    status.values.push_back(key_value(
        "tracked_pose_fresh", snapshot.tracked_pose_fresh ? "true" : "false"));
    status.values.push_back(key_value(
        "quality_fresh", snapshot.quality_fresh ? "true" : "false"));
    status.values.push_back(key_value("tf_fresh", snapshot.tf_fresh ? "true" : "false"));
    status.values.push_back(key_value(
        "trajectory_started", trajectory_started_ ? "true" : "false"));
    status.values.push_back(key_value("trajectory_start_detail", trajectory_start_detail_));
    output.status.push_back(std::move(status));
    diagnostic_publisher_->publish(output);
  } catch (...) {
    if (evidence_) {
      evidence_->latch_fault();
    }
  }
}

void LocalizationRuntimeLifecycleNode::publish_readiness_locked(
  const LocalizationRuntimeEvidenceSnapshot & snapshot) noexcept
{
  if (!readiness_publisher_) {
    return;
  }
  LocalizationReadinessRuntimeState runtime_state =
    LocalizationReadinessRuntimeState::kUnknown;
  try {
    runtime_state = localization_runtime_state_from_lifecycle(
      get_current_state().id());
  } catch (...) {
    runtime_state = LocalizationReadinessRuntimeState::kUnknown;
  }
  const auto report = readiness_gate_.compose(
    readiness_config_.gate_level, runtime_state, snapshot);
  readiness_publisher_->publish(
    make_localization_readiness_message(report, now()));
}

void LocalizationRuntimeLifecycleNode::reset_ros_resources_locked() noexcept
{
  quality_subscription_.reset();
  tracked_pose_subscription_.reset();
  trajectory_start_client_.reset();
  diagnostic_publisher_.reset();
  tf_listener_.reset();
  tf_buffer_.reset();
  raw_pose_adapter_.reset();
  evidence_.reset();
  configured_ = false;
  lifecycle_active_ = false;
  trajectory_start_requested_ = false;
  trajectory_started_ = false;
  trajectory_start_detail_ = "not requested";
}

}  // namespace tjy_forklift_localization
