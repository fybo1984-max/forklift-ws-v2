#include "tjy_forklift_localization/localization_quality_lifecycle_node.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

#include "rclcpp/create_publisher.hpp"
#include "cartographer_ros_msgs/msg/status_code.hpp"

namespace tjy_forklift_localization
{
namespace
{

constexpr char kTrackedPoseTopicParameter[] = "tracked_pose_topic";
constexpr char kDiagnosticsTopicParameter[] = "diagnostics_topic";
constexpr char kQualityTopicParameter[] = "quality_topic";
constexpr char kExpectedMapFrameParameter[] = "expected_map_frame";
constexpr char kMaximumTrackedPoseAgeParameter[] = "maximum_tracked_pose_age_s";

bool valid_absolute_topic(const std::string & topic)
{
  if (topic.size() < 2U || topic.front() != '/' || topic.back() == '/' ||
    topic.find("//") != std::string::npos)
  {
    return false;
  }
  return std::all_of(topic.begin() + 1, topic.end(), [](unsigned char character) {
    return std::isalnum(character) != 0 || character == '_' || character == '/';
  });
}

std::chrono::nanoseconds positive_seconds(double seconds, const char * name)
{
  if (!std::isfinite(seconds) || seconds <= 0.0) {
    throw std::invalid_argument(std::string(name) + " must be positive finite seconds");
  }
  const auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(seconds));
  if (duration <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument(std::string(name) + " is below clock resolution");
  }
  return duration;
}

double required_double(const rclcpp_lifecycle::LifecycleNode & node, const char * name)
{
  double output{};
  if (!node.get_parameter(name, output)) {
    throw std::invalid_argument(std::string("required parameter is unset: ") + name);
  }
  return output;
}

std::string required_string(const rclcpp_lifecycle::LifecycleNode & node, const char * name)
{
  std::string output;
  if (!node.get_parameter(name, output) || output.empty()) {
    throw std::invalid_argument(std::string("required parameter is unset: ") + name);
  }
  return output;
}

}  // namespace

void validate_localization_quality_node_config(
  const LocalizationQualityNodeConfig & config)
{
  if (!valid_absolute_topic(config.tracked_pose_topic) ||
    !valid_absolute_topic(config.diagnostics_topic) ||
    !valid_absolute_topic(config.quality_topic))
  {
    throw std::invalid_argument("localization topics must be non-root absolute ROS names");
  }
  const std::set<std::string> topics{
    config.tracked_pose_topic, config.diagnostics_topic, config.quality_topic};
  if (topics.size() != 3U) {
    throw std::invalid_argument("tracked pose, diagnostics and quality topics must differ");
  }
  if (config.heartbeat_period <= std::chrono::nanoseconds::zero())
  {
    throw std::invalid_argument("localization heartbeat must be positive");
  }
  if (config.heartbeat_period > config.quality_policy.maximum_age)
  {
    throw std::invalid_argument("localization heartbeat must not exceed tracked-pose lease");
  }
  // Constructing the pure gate validates the frame and freshness contract
  // without creating ROS resources.
  static_cast<void>(LocalizationQualityGate(config.quality_policy));
}

bool cartographer_frozen_map_confirmed(
  const cartographer_ros_msgs::srv::ReadMetrics::Response & response) noexcept
{
  if (response.status.code != cartographer_ros_msgs::msg::StatusCode::OK) {return false;}
  for (const auto & family : response.metric_families) {
    if (family.name != "mapping_2d_pose_graph_constraints") {continue;}
    for (const auto & metric : family.metrics) {
      if (metric.type != cartographer_ros_msgs::msg::Metric::TYPE_GAUGE ||
        !std::isfinite(metric.value) || metric.value < 1.0 ||
        std::floor(metric.value) != metric.value)
      {
        continue;
      }
      bool cross_trajectory = false;
      bool inter_submap = false;
      for (const auto & label : metric.labels) {
        if (label.key == "trajectory" && label.value == "different") {
          cross_trajectory = true;
        }
        if (label.key == "tag" && label.value == "inter_submap") {inter_submap = true;}
      }
      if (cross_trajectory && inter_submap) {return true;}
    }
  }
  return false;
}

LocalizationQualityOutput LocalizationQualityPublicationGate::compose(
  const LocalizationQualityOutput & adapter_output,
  bool lifecycle_active,
  bool runtime_fault) noexcept
{
  bool source_changed = !initialized_;
  if (initialized_) {
    if (adapter_output.revision < last_source_revision_ ||
      (adapter_output.revision == last_source_revision_ &&
      adapter_output.issue_mask != (last_mask_ &
      ~(runtime_issue_bit(LocalizationRuntimeIssue::kLifecycleInactive) |
      runtime_issue_bit(LocalizationRuntimeIssue::kRuntimeFault)))))
    {
      fault_latched_ = true;
    }
    source_changed = adapter_output.revision != last_source_revision_;
  }
  if (adapter_output.motion_permitted != (adapter_output.issue_mask == 0U)) {
    fault_latched_ = true;
  }
  fault_latched_ = fault_latched_ || runtime_fault;

  std::uint32_t mask = adapter_output.issue_mask;
  if (!lifecycle_active) {
    mask |= runtime_issue_bit(LocalizationRuntimeIssue::kLifecycleInactive);
  }
  if (fault_latched_) {
    mask |= runtime_issue_bit(LocalizationRuntimeIssue::kRuntimeFault);
  }
  if (!initialized_ || source_changed || mask != last_mask_) {
    ++publication_revision_;
  }
  initialized_ = true;
  last_source_revision_ = adapter_output.revision;
  last_mask_ = mask;
  return {mask == 0U && adapter_output.motion_permitted, mask, publication_revision_};
}

LocalizationQualityLifecycleNode::LocalizationQualityLifecycleNode(
  const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("forklift_localization_quality", options)
{
  // No defaults are intentional: deployment must inject values sourced from
  // the three authoritative YAML files before configure can succeed.
  declare_parameter(kTrackedPoseTopicParameter, rclcpp::ParameterType::PARAMETER_STRING);
  declare_parameter(kDiagnosticsTopicParameter, rclcpp::ParameterType::PARAMETER_STRING);
  declare_parameter(kQualityTopicParameter, rclcpp::ParameterType::PARAMETER_STRING);
  declare_parameter(kExpectedMapFrameParameter, rclcpp::ParameterType::PARAMETER_STRING);
  declare_parameter(
    kMaximumTrackedPoseAgeParameter, rclcpp::ParameterType::PARAMETER_DOUBLE);
}

LocalizationQualityNodeConfig LocalizationQualityLifecycleNode::read_required_config() const
{
  LocalizationQualityNodeConfig output;
  output.tracked_pose_topic = required_string(*this, kTrackedPoseTopicParameter);
  output.diagnostics_topic = required_string(*this, kDiagnosticsTopicParameter);
  output.quality_topic = required_string(*this, kQualityTopicParameter);
  output.quality_policy.expected_map_frame =
    required_string(*this, kExpectedMapFrameParameter);
  output.quality_policy.maximum_age = positive_seconds(
    required_double(*this, kMaximumTrackedPoseAgeParameter),
    kMaximumTrackedPoseAgeParameter);
  // Receipt timestamps are created in the callback's steady-clock domain, so
  // a future receipt is impossible unless the local monotonic clock regresses.
  output.quality_policy.maximum_future_skew = std::chrono::nanoseconds::zero();
  output.heartbeat_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
    output.quality_policy.maximum_age) / 2;
  validate_localization_quality_node_config(output);
  return output;
}

LocalizationQualityLifecycleNode::CallbackReturn
LocalizationQualityLifecycleNode::on_configure(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (configured_) {
    return CallbackReturn::FAILURE;
  }
  try {
    config_ = read_required_config();
    LocalizationRosAdapterPolicy adapter_policy;
    adapter_policy.quality = config_.quality_policy;
    adapter_policy.require_frozen_map_match = true;
    adapter_ = std::make_unique<LocalizationRosAdapter>(std::move(adapter_policy));
    publication_gate_ = std::make_unique<LocalizationQualityPublicationGate>();
    metrics_client_ = create_client<cartographer_ros_msgs::srv::ReadMetrics>("/read_metrics");

    // Quality is safety telemetry, not a command. A configured inactive node
    // continuously publishes an explicit hold instead of going silent.
    quality_publisher_ =
      rclcpp::create_publisher<tjy_forklift_interfaces::msg::LocalizationQuality>(
      *this, config_.quality_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile());
    diagnostic_publisher_ =
      rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      *this, config_.diagnostics_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile());
    pose_subscription_ = create_subscription<
      geometry_msgs::msg::PoseStamped>(
      config_.tracked_pose_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
      [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr message)
      {
        pose_callback(*message);
      });
    heartbeat_timer_ = create_wall_timer(
      config_.heartbeat_period, [this]() {heartbeat_callback();});
    configured_ = true;
    lifecycle_active_ = false;
    runtime_fault_latched_ = false;
    fault_logged_ = false;
    publish_locked(adapter_->evaluate(std::chrono::steady_clock::now()));
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(
      get_logger(), "localization quality configure failed closed: %s", error.what());
    reset_ros_resources_locked();
    return CallbackReturn::FAILURE;
  } catch (...) {
    RCLCPP_ERROR(
      get_logger(), "localization quality configure failed closed: unknown error");
    reset_ros_resources_locked();
    return CallbackReturn::FAILURE;
  }
}

LocalizationQualityLifecycleNode::CallbackReturn
LocalizationQualityLifecycleNode::on_activate(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || lifecycle_active_ || runtime_fault_latched_) {
    return CallbackReturn::FAILURE;
  }
  lifecycle_active_ = true;
  try {
    publish_locked(adapter_->evaluate(std::chrono::steady_clock::now()));
    return CallbackReturn::SUCCESS;
  } catch (...) {
    lifecycle_active_ = false;
    latch_runtime_fault_locked("activation publication failed");
    return CallbackReturn::ERROR;
  }
}

LocalizationQualityLifecycleNode::CallbackReturn
LocalizationQualityLifecycleNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  try {
    publish_locked(adapter_->evaluate(std::chrono::steady_clock::now()));
  } catch (...) {
    latch_runtime_fault_locked("deactivation hold publication failed");
  }
  return CallbackReturn::SUCCESS;
}

LocalizationQualityLifecycleNode::CallbackReturn
LocalizationQualityLifecycleNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  try {
    if (adapter_) {
      publish_locked(adapter_->evaluate(std::chrono::steady_clock::now()));
    }
  } catch (...) {
    latch_runtime_fault_locked("cleanup hold publication failed");
  }
  reset_ros_resources_locked();
  return CallbackReturn::SUCCESS;
}

LocalizationQualityLifecycleNode::CallbackReturn
LocalizationQualityLifecycleNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  try {
    if (adapter_) {
      publish_locked(adapter_->evaluate(std::chrono::steady_clock::now()));
    }
  } catch (...) {
    latch_runtime_fault_locked("shutdown hold publication failed");
  }
  return CallbackReturn::SUCCESS;
}

LocalizationQualityLifecycleNode::CallbackReturn
LocalizationQualityLifecycleNode::on_error(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  latch_runtime_fault_locked("lifecycle entered error state");
  return CallbackReturn::SUCCESS;
}

void LocalizationQualityLifecycleNode::pose_callback(
  const geometry_msgs::msg::PoseStamped & message) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || !adapter_) {return;}
  try {
    publish_locked(adapter_->observe_pose(message, this->now(), std::chrono::steady_clock::now()));
  } catch (...) {
    latch_runtime_fault_locked("pose callback exception");
  }
}

void LocalizationQualityLifecycleNode::heartbeat_callback() noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  try {
    if (configured_ && adapter_) {
      publish_locked(adapter_->evaluate(std::chrono::steady_clock::now()));
      request_map_match_locked(std::chrono::steady_clock::now());
    }
  } catch (...) {
    latch_runtime_fault_locked("quality heartbeat exception");
  }
}

void LocalizationQualityLifecycleNode::request_map_match_locked(
  std::chrono::steady_clock::time_point now)
{
  if (!metrics_client_ || adapter_->frozen_map_match_confirmed()) {return;}
  if (metrics_requested_at_.has_value()) {
    if (now - *metrics_requested_at_ < config_.quality_policy.maximum_age) {return;}
    if (metrics_request_id_.has_value()) {
      metrics_client_->remove_pending_request(*metrics_request_id_);
    }
    metrics_requested_at_.reset();
    metrics_request_id_.reset();
  }
  if (!metrics_client_->service_is_ready()) {return;}
  metrics_requested_at_ = now;
  const auto request = std::make_shared<cartographer_ros_msgs::srv::ReadMetrics::Request>();
  const auto pending = metrics_client_->async_send_request(
    request, [this, requested_at = now](
      rclcpp::Client<cartographer_ros_msgs::srv::ReadMetrics>::SharedFuture future)
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      if (!configured_ || !adapter_ || !metrics_requested_at_.has_value() ||
        *metrics_requested_at_ != requested_at)
      {
        return;
      }
      metrics_requested_at_.reset();
      metrics_request_id_.reset();
      const auto receipt = std::chrono::steady_clock::now();
      bool confirmed = false;
      try {
        const auto response = future.get();
        const auto stamp = rclcpp::Time(response->timestamp).nanoseconds();
        const auto age = this->now().nanoseconds() - stamp;
        const auto max_age = std::chrono::duration_cast<std::chrono::nanoseconds>(
          config_.quality_policy.maximum_age).count();
        confirmed = receipt >= requested_at &&
          receipt - requested_at < config_.quality_policy.maximum_age &&
          stamp > 0 && age >= 0 && age < max_age &&
          cartographer_frozen_map_confirmed(*response);
      } catch (...) {
        // A dropped metrics reply is an operational hold, never a permanent
        // fault. At most one bounded request exists; the next heartbeat retries.
      }
      try {
        publish_locked(adapter_->observe_frozen_map_match(confirmed, receipt));
      } catch (...) {
        latch_runtime_fault_locked("map-match evidence publication failed");
      }
    });
  metrics_request_id_ = pending.request_id;
}

void LocalizationQualityLifecycleNode::publish_locked(
  const LocalizationQualityOutput & adapter_output)
{
  if (!configured_ || !adapter_ || !publication_gate_ || !quality_publisher_) {
    return;
  }
  const auto output = publication_gate_->compose(
    adapter_output, lifecycle_active_, runtime_fault_latched_);

  tjy_forklift_interfaces::msg::LocalizationQuality quality;
  quality.header.stamp = now();
  quality.header.frame_id = config_.quality_policy.expected_map_frame;
  quality.motion_permitted = output.motion_permitted;
  quality.issue_mask = output.issue_mask;
  quality.revision = output.revision;
  quality_publisher_->publish(quality);

  if (diagnostic_publisher_) {
    diagnostic_msgs::msg::DiagnosticArray diagnostics;
    diagnostics.header = quality.header;
    auto status = adapter_->make_diagnostic_status(output);
    if ((output.issue_mask & runtime_issue_bit(
        LocalizationRuntimeIssue::kLifecycleInactive)) != 0U)
    {
      status.message += status.message.empty() ?
        "lifecycle_inactive" : ",lifecycle_inactive";
    }
    if ((output.issue_mask & runtime_issue_bit(
        LocalizationRuntimeIssue::kRuntimeFault)) != 0U)
    {
      status.message += status.message.empty() ?
        "runtime_fault" : ",runtime_fault";
    }
    diagnostics.status.push_back(std::move(status));
    diagnostic_publisher_->publish(diagnostics);
  }
}

void LocalizationQualityLifecycleNode::latch_runtime_fault_locked(
  const char * reason) noexcept
{
  runtime_fault_latched_ = true;
  lifecycle_active_ = false;
  if (!fault_logged_) {
    fault_logged_ = true;
    RCLCPP_ERROR(get_logger(), "localization quality latched runtime hold: %s", reason);
  }
  try {
    if (configured_ && adapter_) {
      publish_locked(adapter_->evaluate(std::chrono::steady_clock::now()));
    }
  } catch (...) {
    // If DDS publication itself failed, downstream freshness supervision still
    // enters hold when the last quality lease expires.
  }
}

void LocalizationQualityLifecycleNode::reset_ros_resources_locked() noexcept
{
  if (metrics_client_ && metrics_request_id_.has_value()) {
    metrics_client_->remove_pending_request(*metrics_request_id_);
  }
  metrics_request_id_.reset();
  metrics_requested_at_.reset();
  metrics_client_.reset();
  if (heartbeat_timer_) {
    heartbeat_timer_->cancel();
  }
  heartbeat_timer_.reset();
  pose_subscription_.reset();
  diagnostic_publisher_.reset();
  quality_publisher_.reset();
  publication_gate_.reset();
  adapter_.reset();
  configured_ = false;
  lifecycle_active_ = false;
}

}  // namespace tjy_forklift_localization
