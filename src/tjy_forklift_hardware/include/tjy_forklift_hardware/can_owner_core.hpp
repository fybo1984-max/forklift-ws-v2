#ifndef TJY_FORKLIFT_HARDWARE__CAN_OWNER_CORE_HPP_
#define TJY_FORKLIFT_HARDWARE__CAN_OWNER_CORE_HPP_

#include <cstdint>
#include <optional>

#include "tjy_forklift_hardware/command_arbiter.hpp"
#include "tjy_forklift_hardware/health_supervisor.hpp"
#include "tjy_forklift_hardware/parking_scheduler.hpp"
#include "tjy_forklift_hardware/safety_gate_aggregator.hpp"

namespace tjy_forklift_hardware
{

struct CanOwnerCoreConfig
{
  ArbiterConfig arbiter;
  HealthConfig health;
  ParkingScheduleConfig parking;
  std::int32_t steering_hold_min_raw{};
  std::int32_t steering_hold_max_raw{};
};

struct OwnerExternalGates
{
  bool dual_owner_ready{false};
  bool safety_permit_fresh{false};
  bool stationary_feedback_fresh{false};
  bool stationary{false};
  std::uint32_t hard_hold_mask{};
  // Revision of motion-permit/hard-hold interlocks only. Normal RPM==0
  // transitions are carried by the fields above and must not cancel driving.
  std::uint64_t gate_revision{};
};

struct CanOwnerCoreDecision
{
  ArbitrationDecision arbitration;
  HealthDecision health;
  GateSnapshot gates;
  std::optional<ScheduledCanFrame> parking_frame;
  bool motion_intent_eligible{false};
  bool process_should_exit{false};
};

// Pure serialized state machine for the future sole dual-PCAN process. It does
// not own a thread, open an interface, encode motion, or send a frame.
class CanOwnerCore final
{
public:
  explicit CanOwnerCore(CanOwnerCoreConfig config);

  bool set_authority(ControlAuthority authority, std::uint64_t epoch) noexcept;
  SubmitResult submit(const IntentEnvelope & intent, MonotonicTime received_at) noexcept;
  bool observe_link(const LinkSnapshot & snapshot, MonotonicTime now) noexcept;
  bool observe_feedback(FeedbackChannel channel, MonotonicTime now) noexcept;
  bool observe_steering_feedback(std::int32_t encoder_raw, MonotonicTime now) noexcept;
  bool observe_controller_fault(std::uint16_t code, MonotonicTime now) noexcept;
  bool report_protocol_fault() noexcept;
  bool arm_feedback_monitoring(MonotonicTime now) noexcept;
  bool report_feedback_recovery_failed(
    std::uint32_t channel_mask, MonotonicTime now) noexcept;
  void discard_active_intent() noexcept;

  CanOwnerCoreDecision step(
    const OwnerExternalGates & external, MonotonicTime now,
    std::optional<CanBusRole> parking_bus_override = std::nullopt,
    bool force_parking_override = false) noexcept;
  bool complete_parking_attempt(
    std::uint64_t token, CanBusRole written_bus,
    const CanFrame & written_frame, bool success,
    MonotonicTime completed_at) noexcept;
  bool record_nonparking_send_result(
    CanBusRole bus, bool success, MonotonicTime completed_at) noexcept;

  bool parking_armed() const noexcept;
  bool feedback_monitoring_armed() const noexcept;
  bool core_fault_latched() const noexcept;

private:
  SafetyGateInput make_gate_input(
    const OwnerExternalGates & external, const HealthDecision & health) const noexcept;

  CanOwnerCoreConfig config_;
  CommandArbiter arbiter_;
  HardwareHealthSupervisor health_;
  SafetyGateAggregator gate_aggregator_;
  std::optional<ParkingHeartbeatScheduler> parking_;
  std::optional<ScheduledCanFrame> outstanding_parking_frame_;
  std::optional<DecisionKind> last_decision_kind_;
  bool steering_hold_valid_{false};
  bool force_drive_lift_parking_{false};
  bool force_steering_parking_{false};
  bool core_fault_latched_{false};
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__CAN_OWNER_CORE_HPP_
