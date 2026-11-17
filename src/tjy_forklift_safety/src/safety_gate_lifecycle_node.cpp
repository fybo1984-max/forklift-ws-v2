#include "tjy_forklift_safety/safety_gate_lifecycle_node.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <stdexcept>
#include <unordered_set>
#include <utility>

#include "lifecycle_msgs/msg/state.hpp"

namespace tjy_forklift_safety
{
namespace
{

using Readiness = tjy_forklift_interfaces::msg::BringupReadiness;

static_assert(
  static_cast<std::uint8_t>(SafetyReadinessGateLevel::kFieldAccepted) ==
  Readiness::GATE_FIELD_ACCEPTED);
static_assert(
  static_cast<std::uint8_t>(SafetyReadinessRuntimeState::kFault) ==
  Readiness::STATE_FAULT);

constexpr std::uint32_t kNearFieldHoldMask =
  kFrontLeftStaleHold | kFrontRightStaleHold | kForkStaleHold |
  kFrontObstacleHold | kRearObstacleHold | kLeftObstacleHold |
  kRightObstacleHold;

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

void require_distinct_topic(
  std::unordered_set<std::string> & topics, const std::string & topic,
  const char * name)
{
  if (topic.empty() || !topics.insert(topic).second) {
    throw std::invalid_argument(std::string(name) + " must be nonempty and unique");
  }
}

std::size_t sensor_index_from_name(const std::string & name)
{
  if (name == "front_left") {
    return static_cast<std::size_t>(SensorIndex::kFrontLeft);
  }
  if (name == "front_right") {
    return static_cast<std::size_t>(SensorIndex::kFrontRight);
  }
  if (name == "fork") {
    return static_cast<std::size_t>(SensorIndex::kFork);
  }
  throw std::invalid_argument("OLEI health topic has an unknown sensor role");
}

bool valid_absolute_name(const std::string & value) noexcept
{
  return value.size() > 1U && value.front() == '/' && value.back() != '/' &&
         value.find("//") == std::string::npos &&
         std::none_of(value.begin(), value.end(), [](unsigned char character) {
           return std::isspace(character) != 0;
         });
}

}  // namespace

SafetyGateNodeConfig make_safety_gate_node_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_sensors::SensorConfiguration & sensors,
  const tjy_forklift_config::MissionConfiguration &)
{
  if (vehicle.base_frame.empty()) {
    throw std::invalid_argument("safety gate requires the vehicle base frame");
  }
  if (sensors.olei_near_field.sensors.size() != kOleiSensorCount) {
    throw std::invalid_argument("safety gate requires exactly three OLEI sensors");
  }

  SafetyGateNodeConfig output;
  output.base_frame = vehicle.base_frame;
  output.safety_gate_topic = vehicle.can.owner_ros.safety_gate_topic;
  output.safety_context_topic = vehicle.can.owner_ros.safety_context_topic;
  output.hardware_feedback_topic = vehicle.can.owner_ros.hardware_feedback_topic;
  output.mission_load_state_topic = vehicle.can.owner_ros.mission_load_state_topic;
  output.target_pallet_observation_topic =
    sensors.d435i.precision_observation.input_topic;
  output.olei_collision_enabled = sensors.olei_near_field.collision_enabled;
  output.context_timeout = positive_seconds(
    vehicle.can.safety_gate_timeout_s, "safety context timeout");
  // Index zero is the typed traction feedback lease declared by CanConfig.
  output.hardware_feedback_timeout = positive_seconds(
    vehicle.can.feedback_timeout_s[0], "traction feedback timeout");
  output.stationary_confirmation_duration = positive_seconds(
    vehicle.motion.stationary_confirmation_s, "stationary confirmation duration");
  output.heartbeat_period = output.context_timeout / 2;
  if (output.heartbeat_period <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument("safety gate heartbeat period is below clock resolution");
  }

  std::unordered_set<std::string> topics;
  require_distinct_topic(topics, output.safety_gate_topic, "safety gate topic");
  require_distinct_topic(topics, output.safety_context_topic, "safety context topic");
  require_distinct_topic(
    topics, output.hardware_feedback_topic, "hardware feedback topic");
  require_distinct_topic(
    topics, output.mission_load_state_topic, "mission load state topic");
  require_distinct_topic(
    topics, output.target_pallet_observation_topic,
    "D435i target pallet observation topic");
  for (const auto & sensor : sensors.olei_near_field.sensors) {
    require_distinct_topic(topics, sensor.topic, "OLEI scan topic");
    require_distinct_topic(topics, sensor.health_topic, "OLEI health topic");
    output.olei_health_topics[sensor_index_from_name(sensor.name)] =
      sensor.health_topic;
  }
  return output;
}

SafetyReadinessNodeConfig make_safety_readiness_node_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_sensors::SensorConfiguration & sensors,
  const tjy_forklift_config::MissionConfiguration & mission)
{
  SafetyReadinessNodeConfig output;
  output.topic = mission.bringup_runtime.readiness_topic;
  output.heartbeat_period = positive_seconds(
    mission.bringup_runtime.tick_period_s, "safety readiness heartbeat period");
  output.gate_publication_timeout = positive_seconds(
    vehicle.can.safety_gate_timeout_s, "safety gate publication timeout");
  output.gate_level = derive_safety_gate_level({
      vehicle.can.owner_runtime.field_acceptance_accepted,
      sensors.olei_near_field.field_acceptance_accepted,
      mission.bringup_runtime.safety_field_acceptance_accepted});
  validate_safety_readiness_node_config(output);
  return output;
}

void validate_safety_readiness_node_config(
  const SafetyReadinessNodeConfig & config)
{
  if (!valid_absolute_name(config.topic) ||
    config.heartbeat_period <= std::chrono::nanoseconds::zero() ||
    config.gate_publication_timeout <= std::chrono::nanoseconds::zero() ||
    config.heartbeat_period >= config.gate_publication_timeout ||
    config.gate_level == SafetyReadinessGateLevel::kMissing)
  {
    throw std::invalid_argument("safety readiness topic, lease, period or gate is invalid");
  }
}

SafetyReadinessRuntimeState safety_runtime_state_from_lifecycle(
  std::uint8_t lifecycle_state_id) noexcept
{
  switch (lifecycle_state_id) {
    case lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED:
      return SafetyReadinessRuntimeState::kUnconfigured;
    case lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE:
      return SafetyReadinessRuntimeState::kInactive;
    case lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE:
      return SafetyReadinessRuntimeState::kActive;
    case lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED:
      return SafetyReadinessRuntimeState::kFault;
    default:
      return SafetyReadinessRuntimeState::kUnknown;
  }
}

Readiness make_safety_readiness_message(
  const SafetyReadinessReport & report,
  const builtin_interfaces::msg::Time & stamp) noexcept
{
  Readiness output;
  output.header.stamp = stamp;
  output.module = output.MODULE_SAFETY;
  output.gate_level = static_cast<std::uint8_t>(report.gate_level);
  output.runtime_state = static_cast<std::uint8_t>(report.runtime_state);
  output.healthy = report.healthy;
  output.hold_heartbeat_confirmed = report.hold_heartbeat_confirmed;
  // Only the sole hardware owner may assert the coordinator's authoritative
  // hardware-feedback field. Safety consumes feedback but never owns it.
  output.feedback_fresh = false;
  output.evidence_revision = report.evidence_revision;
  return output;
}

SafetyGateLifecycleNode::SafetyGateLifecycleNode(
  tjy_forklift_config::VehicleConfiguration vehicle,
  tjy_forklift_sensors::SensorConfiguration sensors,
  tjy_forklift_config::MissionConfiguration mission,
  const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("forklift_near_field_safety", options),
  config_(make_safety_gate_node_config(vehicle, sensors, mission)),
  scan_adapter_(sensors, vehicle),
  target_pallet_filter_(make_target_pallet_filter_config(vehicle, sensors, mission)),
  health_inbox_(sensors, positive_seconds(
      sensors.olei_near_field.source_timeout_s, "OLEI health timeout")),
  context_inbox_(config_.base_frame, config_.context_timeout),
  stationary_inbox_(config_.base_frame, config_.hardware_feedback_timeout,
    config_.stationary_confirmation_duration),
  composer_(config_.base_frame)
{
}

SafetyGateLifecycleNode::SafetyGateLifecycleNode(
  tjy_forklift_config::VehicleConfiguration vehicle,
  tjy_forklift_sensors::SensorConfiguration sensors,
  tjy_forklift_config::MissionConfiguration mission,
  SafetyReadinessNodeConfig readiness,
  const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("forklift_near_field_safety", options),
  config_(make_safety_gate_node_config(vehicle, sensors, mission)),
  readiness_config_(std::move(readiness)),
  scan_adapter_(sensors, vehicle),
  target_pallet_filter_(make_target_pallet_filter_config(vehicle, sensors, mission)),
  health_inbox_(sensors, positive_seconds(
      sensors.olei_near_field.source_timeout_s, "OLEI health timeout")),
  context_inbox_(config_.base_frame, config_.context_timeout),
  stationary_inbox_(config_.base_frame, config_.hardware_feedback_timeout,
    config_.stationary_confirmation_duration),
  composer_(config_.base_frame)
{
  validate_safety_readiness_node_config(*readiness_config_);
  readiness_publisher_ = create_publisher<Readiness>(
    readiness_config_->topic,
    rclcpp::QoS(rclcpp::KeepLast(32)).reliable().durability_volatile());
  readiness_timer_ = create_wall_timer(
    readiness_config_->heartbeat_period,
    [this]() {readiness_heartbeat_callback();});
  publish_readiness_locked(NearFieldGuard::Clock::now());
}

SafetyGateLifecycleNode::CallbackReturn SafetyGateLifecycleNode::on_configure(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (configured_) {
    return CallbackReturn::FAILURE;
  }
  try {
    // This telemetry publisher is intentionally not lifecycle-managed: an
    // inactive safety node must still renew an explicit hold rather than
    // becoming silent until the owner's lease expires.
    gate_publisher_ =
      rclcpp::create_publisher<tjy_forklift_interfaces::msg::SafetyGate>(
      *this, config_.safety_gate_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile());

    if (config_.olei_collision_enabled) {
      const auto & subscriptions = scan_adapter_.subscriptions();
      for (std::size_t index = 0U; index < subscriptions.size(); ++index) {
        const auto sensor = subscriptions[index].sensor;
        scan_subscriptions_[index] = create_subscription<sensor_msgs::msg::LaserScan>(
          subscriptions[index].topic, rclcpp::SensorDataQoS().keep_last(1),
          [this, sensor](const sensor_msgs::msg::LaserScan::ConstSharedPtr message) {
            scan_callback(sensor, *message);
          });
        health_subscriptions_[index] = create_subscription<
          tjy_forklift_interfaces::msg::OleiSensorHealth>(
          config_.olei_health_topics[index],
          rclcpp::QoS(rclcpp::KeepLast(8)).reliable().transient_local(),
          [this, sensor](
            const tjy_forklift_interfaces::msg::OleiSensorHealth::ConstSharedPtr message) {
            health_callback(sensor, *message);
          });
      }
    } else {
      // 旧完整循环的基线只运行OLEI接收驱动用于监视，不把任何OLEI话题
      // 接入停车门。这样监视链异常也不会伪装成核心循环故障。
      RCLCPP_WARN(get_logger(), "OLEI处于监视模式：接收驱动保留，近场停车未启用");
    }
    context_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::SafetyContext>(
      config_.safety_context_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
      [this](
        const tjy_forklift_interfaces::msg::SafetyContext::ConstSharedPtr message) {
        context_callback(*message);
      });
    hardware_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::HardwareFeedback>(
      config_.hardware_feedback_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile(),
      [this](
        const tjy_forklift_interfaces::msg::HardwareFeedback::ConstSharedPtr message) {
        hardware_callback(*message);
      });
    mission_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::MissionLoadState>(
      config_.mission_load_state_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
      [this](const tjy_forklift_interfaces::msg::MissionLoadState::ConstSharedPtr message) {
        mission_callback(*message);
      });
    target_observation_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::PalletFaceObservation>(
      config_.target_pallet_observation_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
      [this](
        const tjy_forklift_interfaces::msg::PalletFaceObservation::ConstSharedPtr message) {
        target_observation_callback(*message);
      });
    target_tracking_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::PalletTargetEvidence>(
      config_.mission_load_state_topic + "/pallet_target", rclcpp::QoS(1).reliable(),
      [this](const tjy_forklift_interfaces::msg::PalletTargetEvidence::ConstSharedPtr message) {
        const std::lock_guard<std::mutex> lock(mutex_);
        static_cast<void>(target_pallet_filter_.observe_tracking(
          *message, this->now(), NearFieldGuard::Clock::now()));
      });
    heartbeat_timer_ = create_wall_timer(
      config_.heartbeat_period, [this]() {heartbeat_callback();});
    configured_ = true;
    lifecycle_active_ = false;
    // A configured-but-inactive node publishes an explicit hold immediately;
    // the timer then keeps that hold fresh at the owner boundary.
    publish_gate_locked(NearFieldGuard::Clock::now());
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "safety gate configure failed closed: %s", error.what());
    reset_ros_resources_locked();
    return CallbackReturn::ERROR;
  } catch (...) {
    RCLCPP_ERROR(get_logger(), "safety gate configure failed closed: unknown error");
    reset_ros_resources_locked();
    return CallbackReturn::ERROR;
  }
}

SafetyGateLifecycleNode::CallbackReturn SafetyGateLifecycleNode::on_activate(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || lifecycle_active_) {
    return CallbackReturn::FAILURE;
  }
  lifecycle_active_ = true;
  try {
    publish_gate_locked(NearFieldGuard::Clock::now());
    return CallbackReturn::SUCCESS;
  } catch (...) {
    lifecycle_active_ = false;
    latch_runtime_fault_locked("activation publish failed");
    return CallbackReturn::ERROR;
  }
}

SafetyGateLifecycleNode::CallbackReturn SafetyGateLifecycleNode::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  try {
    publish_gate_locked(NearFieldGuard::Clock::now());
  } catch (...) {
    latch_runtime_fault_locked("deactivation hold publish failed");
  }
  // Do not cancel the timer: inactive safety must continuously renew a hold.
  return CallbackReturn::SUCCESS;
}

SafetyGateLifecycleNode::CallbackReturn SafetyGateLifecycleNode::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  try {
    publish_gate_locked(NearFieldGuard::Clock::now());
  } catch (...) {
    latch_runtime_fault_locked("cleanup hold publish failed");
  }
  reset_ros_resources_locked();
  return CallbackReturn::SUCCESS;
}

SafetyGateLifecycleNode::CallbackReturn SafetyGateLifecycleNode::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  try {
    publish_gate_locked(NearFieldGuard::Clock::now());
  } catch (...) {
    latch_runtime_fault_locked("shutdown hold publish failed");
  }
  return CallbackReturn::SUCCESS;
}

SafetyGateLifecycleNode::CallbackReturn SafetyGateLifecycleNode::on_error(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  composer_.latch_runtime_fault();
  try {
    publish_gate_locked(NearFieldGuard::Clock::now());
  } catch (...) {
    latch_runtime_fault_locked("error-state hold publish failed");
  }
  return CallbackReturn::SUCCESS;
}

void SafetyGateLifecycleNode::scan_callback(
  SensorIndex sensor, const sensor_msgs::msg::LaserScan & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto steady_now = NearFieldGuard::Clock::now();
    const builtin_interfaces::msg::Time ros_now = this->now();
    static_cast<void>(scan_adapter_.update(
        sensor, message, ros_now, steady_now,
        target_pallet_filter_.exclusion(steady_now)));
    publish_gate_locked(steady_now);
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_runtime_fault_locked("OLEI callback exception");
  }
}

void SafetyGateLifecycleNode::context_callback(
  const tjy_forklift_interfaces::msg::SafetyContext & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto steady_now = NearFieldGuard::Clock::now();
    static_cast<void>(context_inbox_.observe(message, steady_now));
    publish_gate_locked(steady_now);
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_runtime_fault_locked("safety context callback exception");
  }
}

void SafetyGateLifecycleNode::hardware_callback(
  const tjy_forklift_interfaces::msg::HardwareFeedback & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto steady_now = NearFieldGuard::Clock::now();
    static_cast<void>(stationary_inbox_.observe(message, steady_now));
    publish_gate_locked(steady_now);
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_runtime_fault_locked("hardware feedback callback exception");
  }
}

void SafetyGateLifecycleNode::mission_callback(
  const tjy_forklift_interfaces::msg::MissionLoadState & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto steady_now = NearFieldGuard::Clock::now();
    static_cast<void>(target_pallet_filter_.observe_mission(
        message, this->now(), steady_now));
  } catch (...) {
    // 无法核验目标身份时只撤销目标过滤；普通OLEI停车判断继续工作。
  }
}

void SafetyGateLifecycleNode::target_observation_callback(
  const tjy_forklift_interfaces::msg::PalletFaceObservation & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto steady_now = NearFieldGuard::Clock::now();
    static_cast<void>(target_pallet_filter_.observe_observation(
        message, this->now(), steady_now));
  } catch (...) {
    // D435i托盘观测不可用时不排除任何目标点，避免错误几何扩大盲区。
  }
}

void SafetyGateLifecycleNode::health_callback(
  SensorIndex sensor,
  const tjy_forklift_interfaces::msg::OleiSensorHealth & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto steady_now = NearFieldGuard::Clock::now();
    static_cast<void>(health_inbox_.observe(sensor, message, now(), steady_now));
    // A health transition is part of the owner-facing SafetyGate, not merely
    // diagnostics. Recompose immediately so a bad receive channel cannot leave
    // an earlier permit alive until the periodic heartbeat.
    publish_gate_locked(steady_now);
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_runtime_fault_locked("OLEI health callback exception");
  }
}

void SafetyGateLifecycleNode::heartbeat_callback() noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (configured_) {
      publish_gate_locked(NearFieldGuard::Clock::now());
    }
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_runtime_fault_locked("safety gate heartbeat exception");
  }
}

void SafetyGateLifecycleNode::readiness_heartbeat_callback() noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  publish_readiness_locked(NearFieldGuard::Clock::now());
}

void SafetyGateLifecycleNode::publish_gate_locked(
  NearFieldGuard::TimePoint steady_now)
{
  if (!configured_ || !gate_publisher_) {
    return;
  }
  latest_context_ = context_inbox_.evaluate(steady_now);
  latest_stationary_ = stationary_inbox_.evaluate(steady_now);
  latest_health_ = health_inbox_.evaluate(steady_now);
  latest_near_field_ = scan_adapter_.evaluate(
    steady_now, latest_context_.direction, latest_context_.load_state);
  swept_envelope_valid_ = latest_near_field_.gate_revision != 0U &&
    (latest_near_field_.hard_hold_mask & ~kNearFieldHoldMask) == 0U &&
    latest_near_field_.motion_permitted ==
    (latest_near_field_.hard_hold_mask == 0U);
  auto gate = composer_.compose(
    latest_near_field_, latest_context_, latest_stationary_,
    latest_health_.all_ready, lifecycle_active_, config_.olei_collision_enabled);
  gate.header.stamp = this->now();
  gate_publisher_->publish(gate);
  last_gate_publication_ = steady_now;
  publish_readiness_locked(steady_now);
}

void SafetyGateLifecycleNode::publish_readiness_locked(
  NearFieldGuard::TimePoint steady_now) noexcept
{
  if (!readiness_config_.has_value() || !readiness_publisher_) {
    return;
  }
  try {
    SafetyReadinessEvidence evidence;
    evidence.transformed_scan_fresh = latest_near_field_.sensor_fresh;
    evidence.receive_health_ready = latest_health_.ready;
    if (!config_.olei_collision_enabled) {
      evidence.transformed_scan_fresh.fill(true);
      evidence.receive_health_ready.fill(true);
    }
    evidence.swept_envelope_valid = !config_.olei_collision_enabled || swept_envelope_valid_;
    evidence.safety_context_fresh = latest_context_.fresh;
    evidence.safety_context_fault_free = !latest_context_.fault_latched;
    evidence.stationary_feedback_fresh = latest_stationary_.fresh;
    evidence.stationary_feedback_fault_free = !latest_stationary_.fault_latched;
    evidence.gate_runtime_fault_free = !composer_.fault_latched() &&
      (!config_.olei_collision_enabled || !latest_health_.fault_latched);
    evidence.safety_gate_revision = latest_near_field_.gate_revision;
    evidence.last_gate_publication = last_gate_publication_;

    auto runtime_state = SafetyReadinessRuntimeState::kUnknown;
    try {
      runtime_state = safety_runtime_state_from_lifecycle(get_current_state().id());
    } catch (...) {
      runtime_state = SafetyReadinessRuntimeState::kUnknown;
    }
    const auto report = readiness_gate_.compose(
      readiness_config_->gate_level, runtime_state, evidence, steady_now,
      readiness_config_->gate_publication_timeout);
    readiness_publisher_->publish(make_safety_readiness_message(report, now()));
  } catch (...) {
    readiness_gate_.latch_fault();
  }
}

void SafetyGateLifecycleNode::latch_runtime_fault_locked(
  const char * reason) noexcept
{
  composer_.latch_runtime_fault();
  lifecycle_active_ = false;
  if (!fault_logged_) {
    fault_logged_ = true;
    RCLCPP_ERROR(get_logger(), "safety gate latched runtime hold: %s", reason);
  }
  try {
    publish_gate_locked(NearFieldGuard::Clock::now());
  } catch (...) {
    // If DDS publication itself is unavailable, the sole owner independently
    // enters hold when its existing safety-gate lease expires.
  }
}

void SafetyGateLifecycleNode::reset_ros_resources_locked() noexcept
{
  if (heartbeat_timer_) {
    heartbeat_timer_->cancel();
  }
  heartbeat_timer_.reset();
  hardware_subscription_.reset();
  mission_subscription_.reset();
  target_observation_subscription_.reset();
  target_tracking_subscription_.reset();
  context_subscription_.reset();
  for (auto & subscription : health_subscriptions_) {
    subscription.reset();
  }
  for (auto & subscription : scan_subscriptions_) {
    subscription.reset();
  }
  gate_publisher_.reset();
  configured_ = false;
  lifecycle_active_ = false;
}

}  // namespace tjy_forklift_safety
