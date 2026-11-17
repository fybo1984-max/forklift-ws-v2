#include "tjy_forklift_navigation/navigation_runtime_lifecycle_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "lifecycle_msgs/msg/state.hpp"

namespace tjy_forklift_navigation
{
namespace
{

using Readiness = tjy_forklift_interfaces::msg::BringupReadiness;

static_assert(
  static_cast<std::uint8_t>(NavigationReadinessGateLevel::kFieldAccepted) ==
  Readiness::GATE_FIELD_ACCEPTED);
static_assert(
  static_cast<std::uint8_t>(NavigationReadinessRuntimeState::kFault) ==
  Readiness::STATE_FAULT);

std::chrono::nanoseconds positive_seconds(double seconds, const char * label)
{
  if (!std::isfinite(seconds) || seconds <= 0.0) {
    throw std::invalid_argument(std::string(label) + " must be positive finite seconds");
  }
  const auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(seconds));
  if (duration <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument(std::string(label) + " is below clock resolution");
  }
  return duration;
}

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

diagnostic_msgs::msg::KeyValue key_value(
  const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue output;
  output.key = key;
  output.value = value;
  return output;
}

}  // namespace

NavigationRuntimeNodeConfig make_navigation_runtime_node_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission)
{
  NavigationRuntimeNodeConfig output;
  output.odometry_status_topic = mission.navigation.runtime.odometry_status_topic;
  output.keepout_status_topic = mission.navigation.keepout.status_topic;
  output.diagnostics_topic = mission.localization.diagnostics_topic;
  output.readiness_topic = mission.bringup_runtime.readiness_topic;
  output.expected_base_frame = vehicle.base_frame;
  output.expected_map_frame = mission.frame_id;
  output.keepout_status_required = mission.navigation.keepout.enabled;
  // These identities are architecture, not field tuning. Their fixed order is
  // the production activation dependency order, with intent deliberately last.
  output.child_node_fqns = {
    "/forklift_navigation_control_odometry",
    "/map_server",
    "/planner_server",
    "/controller_server",
    "/behavior_server",
    "/bt_navigator",
    "/velocity_smoother",
    "/forklift_navigation_intent",
    "/forklift_keepout_mask",
    "/costmap_filter_info_server"};
  output.required_child_mask = kNavigationRuntimeRequiredMask;
  if (mission.navigation.keepout.enabled) {
    output.required_child_mask |= kNavigationRuntimeKeepoutMask;
  }
  output.maximum_age = positive_seconds(
    mission.navigation.nav2_status_timeout_s, "navigation runtime evidence timeout");
  output.poll_period = output.maximum_age / 3;
  output.gate_level = derive_navigation_gate_level(NavigationFieldGateInputs{
      mission.navigation.field_acceptance_accepted,
      mission.bringup_runtime.authoritative_topology_accepted});

  if (!valid_absolute_name(output.odometry_status_topic) ||
    !valid_absolute_name(output.diagnostics_topic) ||
    !valid_absolute_name(output.readiness_topic) ||
    !valid_absolute_name(output.keepout_status_topic) ||
    !valid_frame(output.expected_base_frame) ||
    !valid_frame(output.expected_map_frame) ||
    output.poll_period <= std::chrono::nanoseconds::zero() ||
    output.gate_level == NavigationReadinessGateLevel::kMissing)
  {
    throw std::invalid_argument("invalid navigation aggregate topic, frame or lease");
  }
  std::set<std::string> identities;
  for (std::size_t index = 0U; index < output.child_node_fqns.size(); ++index) {
    if ((output.required_child_mask & (1U << index)) == 0U) {
      continue;
    }
    const auto & identity = output.child_node_fqns[index];
    if (!valid_absolute_name(identity) || !identities.insert(identity).second) {
      throw std::invalid_argument("navigation child identities must be absolute and unique");
    }
  }
  const std::set<std::string> output_topics{
    output.odometry_status_topic, output.keepout_status_topic,
    output.diagnostics_topic, output.readiness_topic};
  if (output_topics.size() != 4U ||
    output.odometry_status_topic != mission.navigation.runtime.odometry_status_topic ||
    output.child_node_fqns[static_cast<std::size_t>(
      NavigationRuntimeChild::kNavigationIntent)] != "/forklift_navigation_intent")
  {
    throw std::invalid_argument("navigation aggregate topology is contradictory");
  }
  return output;
}

NavigationReadinessRuntimeState navigation_runtime_state_from_lifecycle(
  std::uint8_t lifecycle_state_id) noexcept
{
  switch (lifecycle_state_id) {
    case lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED:
      return NavigationReadinessRuntimeState::kUnconfigured;
    case lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE:
      return NavigationReadinessRuntimeState::kInactive;
    case lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE:
      return NavigationReadinessRuntimeState::kActive;
    case lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED:
      return NavigationReadinessRuntimeState::kFault;
    default:
      return NavigationReadinessRuntimeState::kUnknown;
  }
}

Readiness make_navigation_readiness_message(
  const NavigationReadinessReport & report,
  const builtin_interfaces::msg::Time & stamp) noexcept
{
  Readiness output;
  output.header.stamp = stamp;
  output.module = output.MODULE_NAVIGATION;
  output.gate_level = static_cast<std::uint8_t>(report.gate_level);
  output.runtime_state = static_cast<std::uint8_t>(report.runtime_state);
  output.healthy = report.healthy;
  // Navigation cannot prove either owner-specific condition even if a caller
  // constructs a contradictory report.
  output.hold_heartbeat_confirmed = false;
  output.feedback_fresh = false;
  output.evidence_revision = report.evidence_revision;
  return output;
}

NavigationRuntimeLifecycleNode::NavigationRuntimeLifecycleNode(
  tjy_forklift_config::VehicleConfiguration vehicle,
  tjy_forklift_config::MissionConfiguration mission,
  const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("forklift_navigation_runtime", options),
  config_(make_navigation_runtime_node_config(vehicle, mission))
{
  readiness_publisher_ = create_publisher<Readiness>(
    config_.readiness_topic,
    rclcpp::QoS(rclcpp::KeepLast(32)).reliable().durability_volatile());
  heartbeat_timer_ = create_wall_timer(
    config_.poll_period, [this]() {heartbeat_callback();});
  publish_locked(NavigationRuntimeEvidence::Clock::now());
}

NavigationRuntimeLifecycleNode::CallbackReturn
NavigationRuntimeLifecycleNode::on_configure(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (configured_) {
    return CallbackReturn::FAILURE;
  }
  try {
    evidence_ = std::make_unique<NavigationRuntimeEvidence>(
      NavigationRuntimeEvidenceConfig{
        config_.maximum_age, config_.required_child_mask,
        config_.keepout_status_required});
    diagnostic_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      config_.diagnostics_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile());
    odometry_status_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::NavigationOdometryStatus>(
      config_.odometry_status_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile(),
      [this](
        const tjy_forklift_interfaces::msg::NavigationOdometryStatus::ConstSharedPtr message) {
        odometry_status_callback(*message);
      });
    if (config_.keepout_status_required) {
      keepout_status_subscription_ = create_subscription<
        tjy_forklift_interfaces::msg::NavigationKeepoutStatus>(
        config_.keepout_status_topic,
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile(),
        [this](
          const tjy_forklift_interfaces::msg::NavigationKeepoutStatus::ConstSharedPtr message) {
          keepout_status_callback(*message);
        });
    }
    for (std::size_t index = 0U; index < state_clients_.size(); ++index) {
      if ((config_.required_child_mask & (1U << index)) == 0U) {
        continue;
      }
      state_clients_[index] = create_client<GetState>(
        config_.child_node_fqns[index] + "/get_state");
    }
    configured_ = true;
    lifecycle_active_ = false;
    const auto steady_now = NavigationRuntimeEvidence::Clock::now();
    refresh_graph_locked(steady_now);
    poll_child_states_locked(steady_now);
    publish_locked(steady_now);
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "navigation runtime configure failed: %s", error.what());
    reset_ros_resources_locked();
    return CallbackReturn::FAILURE;
  } catch (...) {
    RCLCPP_ERROR(get_logger(), "navigation runtime configure failed: unknown error");
    reset_ros_resources_locked();
    return CallbackReturn::FAILURE;
  }
}

NavigationRuntimeLifecycleNode::CallbackReturn
NavigationRuntimeLifecycleNode::on_activate(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || lifecycle_active_ || !evidence_) {
    return CallbackReturn::FAILURE;
  }
  const auto steady_now = NavigationRuntimeEvidence::Clock::now();
  refresh_graph_locked(steady_now);
  // 正式launch以聚合节点ACTIVE作为Nav2子链启动信号。八个子节点未全部
  // ACTIVE且里程计未新鲜前，本节点只报告healthy=false，不会放行Mission。
  lifecycle_active_ = true;
  publish_locked(steady_now);
  return CallbackReturn::SUCCESS;
}

NavigationRuntimeLifecycleNode::CallbackReturn
NavigationRuntimeLifecycleNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  publish_locked(NavigationRuntimeEvidence::Clock::now());
  return CallbackReturn::SUCCESS;
}

NavigationRuntimeLifecycleNode::CallbackReturn
NavigationRuntimeLifecycleNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  publish_locked(NavigationRuntimeEvidence::Clock::now());
  reset_ros_resources_locked();
  return CallbackReturn::SUCCESS;
}

NavigationRuntimeLifecycleNode::CallbackReturn
NavigationRuntimeLifecycleNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  publish_locked(NavigationRuntimeEvidence::Clock::now());
  return CallbackReturn::SUCCESS;
}

NavigationRuntimeLifecycleNode::CallbackReturn
NavigationRuntimeLifecycleNode::on_error(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  lifecycle_active_ = false;
  if (evidence_) {
    evidence_->latch_fault();
  }
  publish_locked(NavigationRuntimeEvidence::Clock::now());
  return CallbackReturn::SUCCESS;
}

void NavigationRuntimeLifecycleNode::odometry_status_callback(
  const tjy_forklift_interfaces::msg::NavigationOdometryStatus & message) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || !evidence_) {
    return;
  }
  const auto steady_now = NavigationRuntimeEvidence::Clock::now();
  if (message.header.frame_id != config_.expected_base_frame) {
    evidence_->latch_fault();
  } else {
    static_cast<void>(evidence_->observe_odometry_status(
        message.valid, message.reason_mask, message.status_revision,
        message.source_feedback_revision, message.source_health_revision,
        steady_now));
  }
  publish_locked(steady_now);
}

void NavigationRuntimeLifecycleNode::keepout_status_callback(
  const tjy_forklift_interfaces::msg::NavigationKeepoutStatus & message) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || !evidence_ || !config_.keepout_status_required) {
    return;
  }
  const auto steady_now = NavigationRuntimeEvidence::Clock::now();
  if (message.header.frame_id != config_.expected_map_frame) {
    evidence_->latch_fault();
  } else {
    static_cast<void>(evidence_->observe_keepout_status(
        message.ready, message.issue_mask, message.task_epoch,
        message.mission_revision, message.mask_revision, steady_now));
  }
  publish_locked(steady_now);
}

void NavigationRuntimeLifecycleNode::heartbeat_callback() noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || !evidence_) {
    publish_locked(NavigationRuntimeEvidence::Clock::now());
    return;
  }
  const auto steady_now = NavigationRuntimeEvidence::Clock::now();
  refresh_graph_locked(steady_now);
  poll_child_states_locked(steady_now);
  publish_locked(steady_now);
}

void NavigationRuntimeLifecycleNode::refresh_graph_locked(
  NavigationRuntimeEvidence::TimePoint steady_now) noexcept
{
  if (!evidence_) {
    return;
  }
  try {
    const auto names = get_node_names();
    std::uint32_t exact_mask = 0U;
    for (std::size_t index = 0U; index < config_.child_node_fqns.size(); ++index) {
      if ((config_.required_child_mask & (1U << index)) == 0U) {
        continue;
      }
      const auto count = static_cast<std::size_t>(std::count(
          names.begin(), names.end(), config_.child_node_fqns[index]));
      if (count == 1U) {
        exact_mask |= 1U << index;
      }
    }
    static_cast<void>(evidence_->observe_graph(exact_mask, steady_now));
  } catch (...) {
    static_cast<void>(evidence_->observe_graph(0U, steady_now));
  }
}

void NavigationRuntimeLifecycleNode::poll_child_states_locked(
  NavigationRuntimeEvidence::TimePoint steady_now) noexcept
{
  if (!evidence_) {
    return;
  }
  if (active_round_revision_ != 0U) {
    if (steady_now >= round_started_at_ &&
      steady_now - round_started_at_ >= config_.maximum_age)
    {
      // A lifecycle service that never replies must not leak one pending
      // request every poll period while the aggregate remains fail closed.
      for (const auto & client : state_clients_) {
        if (client) {
          static_cast<void>(client->prune_pending_requests());
        }
      }
      active_round_revision_ = 0U;
      round_remaining_ = 0U;
      round_active_mask_ = 0U;
      round_received_.fill(false);
    } else {
      return;
    }
  }
  for (std::size_t index = 0U; index < state_clients_.size(); ++index) {
    if ((config_.required_child_mask & (1U << index)) != 0U &&
      (!state_clients_[index] || !state_clients_[index]->service_is_ready()))
    {
      return;
    }
  }
  if (next_round_revision_ == 0U ||
    next_round_revision_ == std::numeric_limits<std::uint64_t>::max())
  {
    evidence_->latch_fault();
    return;
  }

  const std::uint64_t round_revision = next_round_revision_++;
  active_round_revision_ = round_revision;
  round_started_at_ = steady_now;
  round_remaining_ = 0U;
  for (std::size_t index = 0U; index < state_clients_.size(); ++index) {
    if ((config_.required_child_mask & (1U << index)) != 0U) {
      ++round_remaining_;
    }
  }
  round_active_mask_ = 0U;
  round_received_.fill(false);
  try {
    for (std::size_t index = 0U; index < state_clients_.size(); ++index) {
      if ((config_.required_child_mask & (1U << index)) == 0U) {
        continue;
      }
      auto request = std::make_shared<GetState::Request>();
      static_cast<void>(state_clients_[index]->async_send_request(
          request,
          [this, index, round_revision](StateClient::SharedFuture future) {
            state_response_callback(index, round_revision, std::move(future));
          }));
    }
  } catch (...) {
    for (const auto & client : state_clients_) {
      if (client) {
        static_cast<void>(client->prune_pending_requests());
      }
    }
    active_round_revision_ = 0U;
    round_remaining_ = 0U;
    round_active_mask_ = 0U;
    round_received_.fill(false);
  }
}

void NavigationRuntimeLifecycleNode::state_response_callback(
  std::size_t child_index, std::uint64_t round_revision,
  StateClient::SharedFuture future) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || !evidence_ || child_index >= state_clients_.size() ||
    round_revision == 0U || round_revision != active_round_revision_ ||
    round_received_[child_index])
  {
    return;
  }

  bool active = false;
  try {
    const auto response = future.get();
    active = response &&
      response->current_state.id ==
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  } catch (...) {
    active = false;
  }
  round_received_[child_index] = true;
  if (active) {
    round_active_mask_ |= 1U << child_index;
  }
  if (round_remaining_ > 0U) {
    --round_remaining_;
  }
  if (round_remaining_ != 0U) {
    return;
  }

  const auto steady_now = NavigationRuntimeEvidence::Clock::now();
  static_cast<void>(evidence_->observe_child_states(
      round_active_mask_, round_revision, steady_now));
  active_round_revision_ = 0U;
  round_active_mask_ = 0U;
  round_received_.fill(false);
  publish_locked(steady_now);
}

void NavigationRuntimeLifecycleNode::publish_locked(
  NavigationRuntimeEvidence::TimePoint steady_now) noexcept
{
  try {
    NavigationRuntimeEvidenceSnapshot snapshot;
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
    status.name = "forklift.navigation.runtime";
    status.hardware_id = "nav2_humble_complete_runtime";
    status.level = snapshot.ready ?
      diagnostic_msgs::msg::DiagnosticStatus::OK :
      diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    status.message = snapshot.ready ?
      "complete navigation runtime evidence ready" :
      "navigation runtime evidence is incomplete";
    status.values.push_back(key_value("ready", snapshot.ready ? "true" : "false"));
    status.values.push_back(key_value("issue_mask", std::to_string(snapshot.issue_mask)));
    status.values.push_back(key_value("revision", std::to_string(snapshot.revision)));
    status.values.push_back(key_value("graph_mask", std::to_string(snapshot.graph_mask)));
    status.values.push_back(key_value("active_mask", std::to_string(snapshot.active_mask)));
    status.values.push_back(key_value(
        "required_mask", std::to_string(config_.required_child_mask)));
    status.values.push_back(key_value(
        "odometry_fresh", snapshot.odometry_fresh ? "true" : "false"));
    status.values.push_back(key_value(
        "keepout_status_fresh",
        snapshot.keepout_status_fresh ? "true" : "false"));
    for (std::size_t index = 0U; index < config_.child_node_fqns.size(); ++index) {
      if ((config_.required_child_mask & (1U << index)) == 0U) {
        continue;
      }
      status.values.push_back(key_value(
          "child_" + std::to_string(index), config_.child_node_fqns[index]));
    }
    output.status.push_back(std::move(status));
    diagnostic_publisher_->publish(output);
  } catch (...) {
    evidence_->latch_fault();
  }
}

void NavigationRuntimeLifecycleNode::publish_readiness_locked(
  const NavigationRuntimeEvidenceSnapshot & snapshot) noexcept
{
  if (!readiness_publisher_) {
    return;
  }
  NavigationReadinessRuntimeState runtime_state =
    NavigationReadinessRuntimeState::kUnknown;
  try {
    runtime_state = navigation_runtime_state_from_lifecycle(
      get_current_state().id());
  } catch (...) {
    runtime_state = NavigationReadinessRuntimeState::kUnknown;
  }
  const auto report = readiness_gate_.compose(
    config_.gate_level, runtime_state, snapshot);
  readiness_publisher_->publish(
    make_navigation_readiness_message(report, now()));
}

void NavigationRuntimeLifecycleNode::reset_ros_resources_locked() noexcept
{
  odometry_status_subscription_.reset();
  keepout_status_subscription_.reset();
  diagnostic_publisher_.reset();
  for (auto & client : state_clients_) {
    if (client) {
      static_cast<void>(client->prune_pending_requests());
    }
    client.reset();
  }
  evidence_.reset();
  round_received_.fill(false);
  round_active_mask_ = 0U;
  round_remaining_ = 0U;
  active_round_revision_ = 0U;
  next_round_revision_ = 1U;
  configured_ = false;
  lifecycle_active_ = false;
}

}  // namespace tjy_forklift_navigation
