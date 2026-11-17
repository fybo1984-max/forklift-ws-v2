#include "tjy_forklift_hardware/can_owner_lifecycle_node.hpp"

#include <chrono>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_hardware
{
namespace
{

using HardwareFeedback = tjy_forklift_interfaces::msg::HardwareFeedback;

bool same_feedback_payload(
  const HardwareFeedback & left, const HardwareFeedback & right) noexcept
{
  return left.traction_valid == right.traction_valid &&
         left.authority_ack_valid == right.authority_ack_valid &&
         left.accepted_authority == right.accepted_authority &&
         left.accepted_authority_epoch == right.accepted_authority_epoch &&
         left.traction_speed_mps == right.traction_speed_mps &&
         left.steering_valid == right.steering_valid &&
         left.steering_encoder_raw == right.steering_encoder_raw &&
         left.steering_angle_rad == right.steering_angle_rad &&
         left.fork_height_valid == right.fork_height_valid &&
         left.fork_height_m == right.fork_height_m &&
         left.controller_fault_valid == right.controller_fault_valid &&
         left.controller_fault_code == right.controller_fault_code &&
         left.drive_lift_link_state == right.drive_lift_link_state &&
         left.steering_link_state == right.steering_link_state &&
         left.drive_lift_counters == right.drive_lift_counters &&
         left.steering_counters == right.steering_counters &&
         left.persistent_health_reasons == right.persistent_health_reasons &&
         left.transient_health_reasons == right.transient_health_reasons &&
         left.transient_stale_feedback_mask == right.transient_stale_feedback_mask &&
         left.persistent_stale_feedback_mask == right.persistent_stale_feedback_mask &&
         left.feedback_revision == right.feedback_revision &&
         left.health_revision == right.health_revision;
}

}  // namespace

CanOwnerLifecycleNode::CanOwnerLifecycleNode(
  HardwareRuntimeConfig config,
  CanOwnerRuntimeOpener runtime_opener,
  const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("forklift_can_owner", options),
  config_(std::move(config)),
  runtime_opener_(std::move(runtime_opener)),
  safety_gate_inbox_(config_.safety_gate_timeout),
  feedback_adapter_(config_.ros.feedback_frame_id),
  safety_context_adapter_(
    config_.ros.feedback_frame_id, config_.owner_core.arbiter.intent_timeout),
  docking_status_adapter_(config_),
  context_publish_period_(config_.safety_gate_timeout / 2)
{
  if (!runtime_opener_) {
    throw std::invalid_argument("CAN owner lifecycle node requires an explicit runtime opener");
  }
  static_cast<void>(make_can_owner_event_loop_config(config_));
  if (config_.ros.hardware_feedback_topic.empty() ||
    (!park_only_acceptance() &&
    (config_.ros.control_authority_topic.empty() ||
    config_.ros.vehicle_intent_topic.empty() ||
    config_.ros.mission_load_state_topic.empty() ||
    config_.ros.safety_gate_topic.empty() ||
    config_.ros.safety_context_topic.empty() ||
    config_.ros.docking_transfer_status_topic.empty() ||
    config_.ros.parking_hold_request_topic.empty())))
  {
    throw std::invalid_argument("CAN owner lifecycle node requires YAML-owned ROS topics");
  }
}

bool CanOwnerLifecycleNode::park_only_acceptance() const noexcept
{
  return config_.operating_mode == CanOwnerOperatingMode::kParkOnlyAcceptance;
}

bool CanOwnerLifecycleNode::bind_docking_transfer_action(
  const OwnerDockingTransferBinding & binding) noexcept
{
  if (park_only_acceptance()) {
    return false;
  }
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    return runtime_ && lifecycle_safety_.active() && last_owner_cycle_.has_value() &&
           docking_status_adapter_.bind_action(binding, *last_owner_cycle_);
  } catch (...) {
    return false;
  }
}

bool CanOwnerLifecycleNode::release_docking_transfer_action(
  OwnerDockingActionIdentity identity) noexcept
{
  if (park_only_acceptance()) {
    return false;
  }
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    return docking_status_adapter_.release_action(
      identity, std::chrono::steady_clock::now());
  } catch (...) {
    return false;
  }
}

SubmitResult CanOwnerLifecycleNode::submit_same_process_intent(
  const IntentEnvelope & intent) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!runtime_ || !lifecycle_safety_.active()) {
      return SubmitResult::kRejectedNoAuthority;
    }
    if (park_only_acceptance()) {
      const auto result = runtime_->submit(intent);
      latch_input_fault_locked("PARK-only acceptance rejected same-process intent");
      return result;
    }
    const auto received_at = std::chrono::steady_clock::now();
    const auto result = runtime_->submit(intent);
    if (!safety_context_adapter_.observe_intent(intent, result, received_at)) {
      latch_input_fault_locked("same-process intent contradicted safety context source");
      return SubmitResult::kRejectedConflict;
    }
    if (result != SubmitResult::kAccepted && result != SubmitResult::kIdempotent &&
      result != SubmitResult::kRejectedNoAuthority)
    {
      latch_input_fault_locked("conflicting or replayed same-process vehicle intent");
    }
    return result;
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_input_fault_locked("same-process vehicle intent exception");
    return SubmitResult::kRejectedConflict;
  }
}

std::optional<CanOwnerDirectObservation>
CanOwnerLifecycleNode::latest_direct_observation() noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!runtime_ || !last_owner_cycle_.has_value()) {
      return std::nullopt;
    }
    CanOwnerDirectObservation observation;
    observation.cycle = *last_owner_cycle_;
    observation.feedback = feedback_adapter_.message();
    observation.docking_transfer_status =
      docking_status_adapter_.snapshot().message;
    if (last_owner_cycle_->owner.session.has_value()) {
      observation.successful_heartbeat_write_at =
        last_owner_cycle_->owner.session->successful_heartbeat_write_at;
    }
    observation.lifecycle_active = lifecycle_safety_.active();
    observation.terminal_hold_latched = lifecycle_safety_.terminal_hold_latched();
    observation.input_fault_latched = lifecycle_safety_.input_fault_latched();
    return observation;
  } catch (...) {
    return std::nullopt;
  }
}

bool CanOwnerLifecycleNode::owner_runtime_acquired() noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return runtime_ != nullptr;
}

CanOwnerLifecycleNode::~CanOwnerLifecycleNode()
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (runtime_) {
    // Destruction is a maintenance boundary, not an operational stop method.
    // Request the strongest available hold before releasing the pair lease.
    static_cast<void>(runtime_->request_shutdown_hold());
  }
}

CanOwnerLifecycleNode::CallbackReturn CanOwnerLifecycleNode::on_configure(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (runtime_ || lifecycle_safety_.configured()) {
    return CallbackReturn::FAILURE;
  }
  try {
    feedback_publisher_ = create_publisher<HardwareFeedback>(
      config_.ros.hardware_feedback_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile());
    if (!park_only_acceptance()) {
      context_publisher_ = create_publisher<
      tjy_forklift_interfaces::msg::SafetyContext>(
      config_.ros.safety_context_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile());
      docking_status_publisher_ = create_publisher<
      tjy_forklift_interfaces::msg::DockingTransferStatus>(
      config_.ros.docking_transfer_status_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile());
      authority_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::ControlAuthority>(
      config_.ros.control_authority_topic,
      // Authority is deliberately volatile: an owner restart must receive a
      // newly published epoch rather than inheriting a retained old grant.
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
      [this](
        const tjy_forklift_interfaces::msg::ControlAuthority::ConstSharedPtr message) {
        authority_callback(*message);
      });
      intent_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::VehicleIntent>(
      config_.ros.vehicle_intent_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile(),
      [this](const tjy_forklift_interfaces::msg::VehicleIntent::ConstSharedPtr message) {
        intent_callback(*message);
      });
      mission_load_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::MissionLoadState>(
      config_.ros.mission_load_state_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
      [this](
        const tjy_forklift_interfaces::msg::MissionLoadState::ConstSharedPtr message) {
        mission_load_callback(*message);
      });
      safety_gate_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::SafetyGate>(
      config_.ros.safety_gate_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
      [this](const tjy_forklift_interfaces::msg::SafetyGate::ConstSharedPtr message) {
        safety_gate_callback(*message);
      });
      parking_hold_request_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::ParkingHoldRequest>(
      config_.ros.parking_hold_request_topic,
      // Volatile heartbeats prevent a stale retained hold identity from being
      // mistaken for current evidence after an attended owner restart.
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
      [this](
        const tjy_forklift_interfaces::msg::ParkingHoldRequest::ConstSharedPtr message) {
        parking_hold_request_callback(*message);
      });
    }
    const auto loop_period = make_can_owner_event_loop_config(config_).cycle_period;
    owner_timer_ = create_wall_timer(
      loop_period, [this]() {owner_timer_callback();});

    // 资源打开必须最后发生：全部ROS端点和非追赶timer建立后才允许取得CAN对。
    // 正式motion runtime只有在同进程完整现场预检通过后才注入真实opener；
    // 默认配置和任何不完整envelope都必须在到达这里之前被拒绝。
    auto opened = runtime_opener_(config_);
    if (!opened.ready()) {
      if (opened.runtime) {
        // An opener violating the all-or-none contract may still own the CAN
        // pair. Retain and tick it in terminal parking hold rather than letting
        // stack unwinding silently close a possible writer.
        runtime_ = std::move(opened.runtime);
        static_cast<void>(lifecycle_safety_.mark_configured());
        latch_terminal_hold_locked("runtime opener returned contradictory ownership");
      } else {
        reset_unowned_ros_resources_locked();
      }
      RCLCPP_ERROR(
        get_logger(), "CAN owner runtime remained closed: %s",
        opened.detail.empty() ? "unspecified fail-closed reason" : opened.detail.c_str());
      return CallbackReturn::FAILURE;
    }
    runtime_ = std::move(opened.runtime);
    const auto restored_authority = runtime_->authority_state();
    const auto restored_at = std::chrono::steady_clock::now();
    if (restored_authority.authority != ControlAuthority::kNone ||
      restored_authority.epoch == 0U ||
      restored_authority.persistence_fault_latched ||
      !feedback_adapter_.observe_authority_ack(
        ControlAuthority::kNone, restored_authority.epoch) ||
      (!park_only_acceptance() && !safety_context_adapter_.observe_authority(
        ControlAuthority::kNone, restored_authority.epoch, true, restored_at)))
    {
      static_cast<void>(runtime_->request_shutdown_hold());
      return CallbackReturn::ERROR;
    }
    if (!lifecycle_safety_.mark_configured()) {
      static_cast<void>(runtime_->request_shutdown_hold());
      return CallbackReturn::ERROR;
    }
    if (park_only_acceptance()) {
      // 与业务安全门无关的不可释放保持，保证验收进程只能持续PARK。
      static_cast<void>(runtime_->request_shutdown_hold());
    }
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    if (runtime_) {
      static_cast<void>(runtime_->request_shutdown_hold());
    } else {
      reset_unowned_ros_resources_locked();
    }
    RCLCPP_ERROR(get_logger(), "CAN owner configure failed closed: %s", error.what());
    return CallbackReturn::ERROR;
  } catch (...) {
    if (runtime_) {
      static_cast<void>(runtime_->request_shutdown_hold());
    } else {
      reset_unowned_ros_resources_locked();
    }
    RCLCPP_ERROR(get_logger(), "CAN owner configure failed closed: unknown error");
    return CallbackReturn::ERROR;
  }
}

CanOwnerLifecycleNode::CallbackReturn CanOwnerLifecycleNode::on_activate(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!runtime_ || !lifecycle_safety_.activate() || !feedback_publisher_ ||
    (!park_only_acceptance() &&
    (!context_publisher_ || !docking_status_publisher_)))
  {
    if (runtime_) {
      static_cast<void>(runtime_->request_shutdown_hold());
    }
    return CallbackReturn::FAILURE;
  }
  try {
    feedback_publisher_->on_activate();
    if (!park_only_acceptance()) {
      context_publisher_->on_activate();
      docking_status_publisher_->on_activate();
      if (!docking_status_adapter_.set_active(
          true, std::chrono::steady_clock::now()))
      {
        latch_input_fault_locked("docking transfer status activation failed");
        return CallbackReturn::ERROR;
      }
    }
    feedback_publishing_enabled_ = true;
    context_publishing_enabled_ = !park_only_acceptance();
    docking_status_publishing_enabled_ = !park_only_acceptance();
    last_feedback_.reset();
    last_context_.reset();
    last_docking_status_.reset();
    next_fork_diagnostic_at_.reset();
    last_logged_fork_action_.reset();
    next_context_publish_at_.reset();
    last_logged_decision_kind_.reset();
    last_logged_decision_blocker_.reset();
    base_nonzero_logged_ = false;
    return CallbackReturn::SUCCESS;
  } catch (...) {
    latch_input_fault_locked("hardware feedback publisher activation failed");
    return CallbackReturn::ERROR;
  }
}

CanOwnerLifecycleNode::CallbackReturn CanOwnerLifecycleNode::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  latch_terminal_hold_locked("lifecycle deactivation");
  static_cast<void>(docking_status_adapter_.set_active(
      false, std::chrono::steady_clock::now()));
  // Safety telemetry intentionally remains active after the motion lifecycle
  // is held, so BUS-OFF/freshness state stays visible while parking continues.
  return CallbackReturn::SUCCESS;
}

CanOwnerLifecycleNode::CallbackReturn CanOwnerLifecycleNode::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  latch_terminal_hold_locked("lifecycle cleanup request");
  // Cleanup is rejected for a live owner because destroying the timer/runtime
  // would substitute process teardown for a continuous parking heartbeat.
  return CallbackReturn::FAILURE;
}

CanOwnerLifecycleNode::CallbackReturn CanOwnerLifecycleNode::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  latch_terminal_hold_locked("lifecycle shutdown request");
  return CallbackReturn::SUCCESS;
}

CanOwnerLifecycleNode::CallbackReturn CanOwnerLifecycleNode::on_error(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  latch_terminal_hold_locked("lifecycle error");
  return CallbackReturn::SUCCESS;
}

void CanOwnerLifecycleNode::authority_callback(
  const tjy_forklift_interfaces::msg::ControlAuthority & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!runtime_) {
      return;
    }
    const auto decoded = decode_control_authority(message);
    if (!decoded.has_value()) {
      static_cast<void>(safety_context_adapter_.report_source_fault(
          tjy_forklift_interfaces::msg::SafetyContext::SOURCE_FAULT_AUTHORITY,
          std::chrono::steady_clock::now()));
      latch_input_fault_locked("invalid or conflicting control authority");
      return;
    }
    const auto received_at = std::chrono::steady_clock::now();
    const bool owner_accepted =
      runtime_->set_authority(decoded->first, decoded->second);
    if (owner_accepted &&
      !feedback_adapter_.observe_authority_ack(decoded->first, decoded->second))
    {
      latch_input_fault_locked("owner authority acknowledgement regressed");
      return;
    }
    if (!safety_context_adapter_.observe_authority(
        decoded->first, decoded->second, owner_accepted, received_at))
    {
      latch_input_fault_locked("invalid or conflicting control authority");
    }
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_input_fault_locked("control authority callback exception");
  }
}

void CanOwnerLifecycleNode::intent_callback(
  const tjy_forklift_interfaces::msg::VehicleIntent & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!runtime_) {
      return;
    }
    const auto decoded = decode_vehicle_intent(message);
    if (!decoded.has_value()) {
      static_cast<void>(safety_context_adapter_.report_source_fault(
          tjy_forklift_interfaces::msg::SafetyContext::SOURCE_FAULT_INTENT,
          std::chrono::steady_clock::now()));
      latch_input_fault_locked("malformed vehicle intent");
      return;
    }
    const auto received_at = std::chrono::steady_clock::now();
    const auto result = runtime_->submit(*decoded);
    const bool context_accepted = safety_context_adapter_.observe_intent(
      *decoded, result, received_at);
    if (result != SubmitResult::kAccepted && result != SubmitResult::kIdempotent &&
      result != SubmitResult::kRejectedNoAuthority)
    {
      latch_input_fault_locked("conflicting or replayed vehicle intent");
    } else if (!context_accepted) {
      latch_input_fault_locked("vehicle intent contradicted safety context source");
    }
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_input_fault_locked("vehicle intent callback exception");
  }
}

void CanOwnerLifecycleNode::mission_load_callback(
  const tjy_forklift_interfaces::msg::MissionLoadState & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!runtime_) {
      return;
    }
    if (!safety_context_adapter_.observe_mission_load(
        message, std::chrono::steady_clock::now()))
    {
      latch_input_fault_locked("malformed or regressed mission load state");
    }
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_input_fault_locked("mission load callback exception");
  }
}

void CanOwnerLifecycleNode::safety_gate_callback(
  const tjy_forklift_interfaces::msg::SafetyGate & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!runtime_) {
      return;
    }
    if (!safety_gate_inbox_.observe(message, std::chrono::steady_clock::now())) {
      latch_input_fault_locked("malformed or regressed safety gate");
    }
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_input_fault_locked("safety gate callback exception");
  }
}

void CanOwnerLifecycleNode::parking_hold_request_callback(
  const tjy_forklift_interfaces::msg::ParkingHoldRequest & message) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!runtime_) {
      return;
    }
    const auto result = parking_hold_request_inbox_.observe(message);
    if (result == ParkingHoldRequestResult::kAcceptedIdempotent) {
      return;
    }
    if (result == ParkingHoldRequestResult::kAcceptedNew) {
      latch_terminal_hold_locked(message.reason.c_str());
      return;
    }
    latch_terminal_hold_locked(
      result == ParkingHoldRequestResult::kRejectedMalformed ?
      "malformed stop-only parking hold request" :
      "replayed or contradictory stop-only parking hold request");
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_terminal_hold_locked("parking hold request callback exception");
  }
}

void CanOwnerLifecycleNode::owner_timer_callback() noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!runtime_) {
      return;
    }
    const auto steady_now = std::chrono::steady_clock::now();
    if (park_only_acceptance()) {
      OwnerExternalGates gates;
      // 双接口资源已由同一runtime持有；其实际link状态仍由rtnetlink和
      // HardwareHealthSupervisor独立约束。其余许可全部保持false。
      gates.dual_owner_ready = true;
      gates.gate_revision = 1U;
      runtime_->update_external_gates(gates);
      runtime_->update_fork_admission(ForkHeightAdmission{});
    } else {
      auto context = safety_context_adapter_.message(steady_now);
      if (safety_context_adapter_.fault_latched()) {
        latch_input_fault_locked("safety context source fault");
      }
      if (context_publishing_enabled_ && context_publisher_ &&
        (context_changed(context) || !next_context_publish_at_.has_value() ||
        steady_now >= *next_context_publish_at_))
      {
        context.header.stamp = this->now();
        context_publisher_->publish(context);
        last_context_ = context;
        // Schedule from the actual callback time. A delayed callback never emits
        // catch-up messages that could starve the 3 ms owner cycle.
        next_context_publish_at_ = steady_now + context_publish_period_;
      }
      auto gates = safety_gate_inbox_.evaluate(true, steady_now);
      gates = lifecycle_safety_.constrain(gates);
      runtime_->update_external_gates(gates);
      runtime_->update_fork_admission(
        make_ros_fork_admission(gates, lifecycle_safety_));
    }

    const auto cycle = runtime_->run_due_cycle();
    // 定时器可能因调度抖动略早于3 ms期限到达；这时run_due_cycle返回
    // cycle_executed=false且不含session。它只是“尚未到期”，不是新的运行证据，
    // 不能覆盖上一条真实执行周期，否则readiness会误判owner故障并持续PARK。
    if (cycle.owner.cycle_executed) {
      last_owner_cycle_ = cycle;
    }
    if (cycle.owner.session.has_value()) {
      const auto & session = *cycle.owner.session;
      const auto & arbitration = session.owner.arbitration;
      // Record an interrupted immutable H2 transaction once, at its receipt.
      // Low-rate telemetry can miss the stationary gate transition between
      // the action frame and the closing frame; it cannot diagnose this later.
      if (session.drive_lift_completion.has_value() &&
        session.drive_lift_completion->outcome != DriveLiftGroupOutcome::kSucceeded)
      {
        const auto & completion = *session.drive_lift_completion;
        RCLCPP_WARN(
          get_logger(),
          "H2事务未完整成功：结果=%u，组=%lu，权限代=%lu，序号=%lu，动作=%u，"
          "成功帧数=%u，动作可能已应用=%d",
          static_cast<unsigned>(completion.outcome),
          static_cast<unsigned long>(completion.group_token),
          static_cast<unsigned long>(completion.identity.authority_epoch),
          static_cast<unsigned long>(completion.identity.sequence),
          static_cast<unsigned>(completion.identity.action),
          static_cast<unsigned>(completion.successful_frame_count),
          completion.action_may_have_applied);
      }
      if (!last_logged_decision_kind_.has_value() ||
        !last_logged_decision_blocker_.has_value() ||
        *last_logged_decision_kind_ != arbitration.kind ||
        *last_logged_decision_blocker_ != arbitration.blocker)
      {
        RCLCPP_INFO(
          get_logger(),
          "Owner裁决变化：动作=%u，阻断=0x%08x，可输出=%d，权限=%u，序号=%lu，"
          "硬保持=0x%08x，持久故障=0x%08x，瞬时故障=0x%08x，"
          "瞬时过期通道=0x%02x，健康修订=%lu，门禁序列=%lu，"
          "停车反馈新鲜=%d，已停稳=%d，Owner轮速=%.6f m/s，升降状态=%u，升降故障=%u",
          static_cast<unsigned>(arbitration.kind),
          static_cast<unsigned>(arbitration.blocker),
          session.owner.motion_intent_eligible,
          static_cast<unsigned>(arbitration.authority),
          static_cast<unsigned long>(arbitration.sequence),
          session.owner.gates.hard_hold_mask,
          session.owner.health.persistent_reasons,
          session.owner.health.transient_reasons,
          session.owner.health.transient_stale_feedback_mask,
          static_cast<unsigned long>(session.owner.health.gate_revision),
          static_cast<unsigned long>(session.owner.gates.gate_sequence),
          session.owner.gates.stationary_feedback_fresh,
          session.owner.gates.stationary,
          session.feedback.traction.has_value() ?
          session.feedback.traction->speed_mps : std::numeric_limits<double>::quiet_NaN(),
          static_cast<unsigned>(session.fork_height.state),
          static_cast<unsigned>(session.fork_height.fault));
        last_logged_decision_kind_ = arbitration.kind;
        last_logged_decision_blocker_ = arbitration.blocker;
      }
      if (arbitration.authority == ControlAuthority::kForkHeight &&
        (!next_fork_diagnostic_at_.has_value() ||
        steady_now >= *next_fork_diagnostic_at_))
      {
        const int request = session.fork_request.has_value() ?
          static_cast<int>(*session.fork_request) : -1;
        RCLCPP_INFO(
          get_logger(),
          "货叉链路：裁决=%u 阻断=0x%08x 可输出=%d 请求=%d 状态=%u "
          "故障=%u 动作=%u 实测=%.6f m 目标=%.6f m 持久原因=0x%08x "
          "瞬时原因=0x%08x 安全保持=0x%08x",
          static_cast<unsigned>(arbitration.kind),
          static_cast<unsigned>(arbitration.blocker),
          session.owner.motion_intent_eligible, request,
          static_cast<unsigned>(session.fork_height.state),
          static_cast<unsigned>(session.fork_height.fault),
          static_cast<unsigned>(session.fork_height.action),
          session.fork_height.measured_height_m.value_or(-1.0),
          session.fork_height.target_height_m.value_or(-1.0),
          session.owner.health.persistent_reasons,
          session.owner.health.transient_reasons,
          session.owner.gates.hard_hold_mask);
        next_fork_diagnostic_at_ = steady_now + std::chrono::seconds(1);
      }
    }
    if (cycle.owner.session.has_value() && cycle.owner.session->write.has_value()) {
      const auto & write = *cycle.owner.session->write;
      if (park_only_acceptance() && write.kind != OwnerSessionWriteKind::kParking) {
        latch_input_fault_locked("PARK-only acceptance observed a non-PARK write");
      }
      if (write.kind == OwnerSessionWriteKind::kStartupFaultClear &&
        write.transport_success && write.receipt_accepted)
      {
        ++startup_fault_clear_write_count_;
        RCLCPP_INFO(
          get_logger(), "H2冷启动清障帧已由唯一owner发送（累计%lu次）",
          static_cast<unsigned long>(startup_fault_clear_write_count_));
      } else if (write.kind == OwnerSessionWriteKind::kStartupContactorClose &&
        write.transport_success && write.receipt_accepted)
      {
        ++startup_contactor_close_write_count_;
        RCLCPP_INFO(
          get_logger(), "H2冷启动吸合帧已由唯一owner发送（累计%lu次）",
          static_cast<unsigned long>(startup_contactor_close_write_count_));
      } else if (
        write.kind == OwnerSessionWriteKind::kTractionRecoveryFaultClear &&
        write.transport_success && write.receipt_accepted)
      {
        RCLCPP_INFO(get_logger(), "牵引未建立：唯一owner已执行一次清障");
      } else if (
        write.kind == OwnerSessionWriteKind::kTractionRecoveryContactorClose &&
        write.transport_success && write.receipt_accepted)
      {
        RCLCPP_INFO(get_logger(), "牵引未建立：唯一owner已执行一次吸合");
      } else if (write.kind == OwnerSessionWriteKind::kForkNonzero &&
        write.transport_success && write.receipt_accepted &&
        cycle.owner.session->fork_height.action != DriveLiftAction::kStop &&
        (!last_logged_fork_action_.has_value() ||
        *last_logged_fork_action_ != cycle.owner.session->fork_height.action))
      {
        last_logged_fork_action_ = cycle.owner.session->fork_height.action;
        RCLCPP_INFO(
          get_logger(), "H2已开始发送货叉非零动作：动作=%u，需求值=%u",
          static_cast<unsigned>(cycle.owner.session->fork_height.action),
          static_cast<unsigned>(cycle.owner.session->fork_height.demand));
      } else if (write.kind == OwnerSessionWriteKind::kBaseNonzero &&
        write.frame.id == kDriveCommandId &&
        write.transport_success && write.receipt_accepted &&
        !base_nonzero_logged_)
      {
        base_nonzero_logged_ = true;
        RCLCPP_INFO(
          get_logger(),
          "Owner已首次写出非零H2牵引：CAN-ID=0x%03x，动作字节=0x%02x，需求=%u",
          write.frame.id, write.frame.data[2],
          static_cast<unsigned>(
            static_cast<std::uint16_t>(write.frame.data[0]) |
            (static_cast<std::uint16_t>(write.frame.data[1]) << 8U)));
      }
    }
    if (!feedback_adapter_.observe(cycle)) {
      latch_input_fault_locked("hardware feedback adaptation failed");
    }
    if (!park_only_acceptance()) {
      static_cast<void>(docking_status_adapter_.observe_owner_cycle(cycle));
      // run_due_cycle内部取样晚于回调入口steady_now。物理适配与租约检查
      // 必须使用同一Owner源时刻，否则每次绑定后都会误报时钟倒退。
      const auto docking_status = docking_status_adapter_.tick(cycle.owner.observed_at);
      if (docking_status.state == OwnerDockingTransferStatusState::kFault) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Owner物理反馈适配故障，检查动作身份、意图序号和反馈源时间");
      }
      if (docking_status_publishing_enabled_ && docking_status_publisher_ &&
        docking_status.message.has_value() &&
        docking_status_changed(*docking_status.message))
      {
        auto message = *docking_status.message;
        message.header.stamp = this->now();
        docking_status_publisher_->publish(message);
        last_docking_status_ = std::move(message);
      }
    }
    if (!feedback_publishing_enabled_ || !feedback_publisher_) {
      return;
    }
    auto feedback = feedback_adapter_.message();
    if (!feedback_changed(feedback)) {
      return;
    }
    feedback.header.stamp = this->now();
    feedback_publisher_->publish(feedback);
    last_feedback_ = std::move(feedback);
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    latch_input_fault_locked("owner timer exception");
  }
}

void CanOwnerLifecycleNode::latch_input_fault_locked(const char * reason) noexcept
{
  const bool changed = lifecycle_safety_.latch_input_fault();
  if (runtime_) {
    static_cast<void>(runtime_->request_shutdown_hold());
  }
  if (changed && !fault_logged_) {
    fault_logged_ = true;
    RCLCPP_ERROR(get_logger(), "CAN owner latched ROS input hold: %s", reason);
  }
}

void CanOwnerLifecycleNode::latch_terminal_hold_locked(const char * reason) noexcept
{
  const bool changed = lifecycle_safety_.latch_terminal_hold();
  if (runtime_) {
    static_cast<void>(runtime_->request_shutdown_hold());
  }
  if (changed) {
    RCLCPP_WARN(
      get_logger(), "CAN owner remains alive in continuous parking hold: %s", reason);
  }
}

void CanOwnerLifecycleNode::reset_unowned_ros_resources_locked() noexcept
{
  if (runtime_) {
    return;
  }
  if (owner_timer_) {
    owner_timer_->cancel();
  }
  owner_timer_.reset();
  safety_gate_subscription_.reset();
  parking_hold_request_subscription_.reset();
  mission_load_subscription_.reset();
  intent_subscription_.reset();
  authority_subscription_.reset();
  context_publisher_.reset();
  docking_status_publisher_.reset();
  feedback_publisher_.reset();
  last_context_.reset();
  last_docking_status_.reset();
  last_owner_cycle_.reset();
  next_fork_diagnostic_at_.reset();
  last_logged_fork_action_.reset();
  next_context_publish_at_.reset();
  context_publishing_enabled_ = false;
  docking_status_publishing_enabled_ = false;
}

bool CanOwnerLifecycleNode::feedback_changed(
  const HardwareFeedback & message) const noexcept
{
  return !last_feedback_.has_value() ||
         !same_feedback_payload(*last_feedback_, message);
}

bool CanOwnerLifecycleNode::context_changed(
  const tjy_forklift_interfaces::msg::SafetyContext & message) const noexcept
{
  return !last_context_.has_value() ||
         last_context_->direction != message.direction ||
         last_context_->load_state != message.load_state ||
         last_context_->source_valid != message.source_valid ||
         last_context_->source_fault_mask != message.source_fault_mask ||
         last_context_->context_revision != message.context_revision;
}

bool CanOwnerLifecycleNode::docking_status_changed(
  const tjy_forklift_interfaces::msg::DockingTransferStatus & message) const noexcept
{
  if (!last_docking_status_.has_value()) {
    return true;
  }
  const auto & previous = *last_docking_status_;
  return previous.mission_epoch != message.mission_epoch ||
         previous.action_token != message.action_token ||
         previous.feedback_revision != message.feedback_revision ||
         previous.fork_contact_known != message.fork_contact_known ||
         previous.fork_contact != message.fork_contact ||
         previous.fork_inserted_known != message.fork_inserted_known ||
         previous.fork_inserted != message.fork_inserted ||
         previous.lift_moving_known != message.lift_moving_known ||
         previous.lift_moving != message.lift_moving ||
         previous.target_height_reached_known != message.target_height_reached_known ||
         previous.target_height_reached != message.target_height_reached ||
         previous.feedback_consistent != message.feedback_consistent;
}

}  // namespace tjy_forklift_hardware
