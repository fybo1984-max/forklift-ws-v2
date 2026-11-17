#ifndef TJY_FORKLIFT_HARDWARE__SAFETY_GATE_AGGREGATOR_HPP_
#define TJY_FORKLIFT_HARDWARE__SAFETY_GATE_AGGREGATOR_HPP_

#include <cstdint>
#include <optional>

#include "tjy_forklift_hardware/command_arbiter.hpp"
#include "tjy_forklift_hardware/health_supervisor.hpp"

namespace tjy_forklift_hardware
{

// The low 30 bits remain available to reviewed external safety policies. The
// aggregator owns the top bits so hardware and integration failures cannot be
// confused with a caller-defined obstacle reason.
constexpr std::uint32_t kOwnerCoreFault = 1U << 29U;
constexpr std::uint32_t kHardwareHealthHold = 1U << 30U;
constexpr std::uint32_t kGateAggregationFault = 1U << 31U;
constexpr std::uint32_t kReservedGateHoldMask =
  kOwnerCoreFault | kHardwareHealthHold | kGateAggregationFault;

struct SafetyGateInput
{
  bool dual_owner_ready{false};
  bool safety_permit_fresh{false};
  bool stationary_feedback_fresh{false};
  bool stationary{false};
  bool owner_core_fault{false};
  std::uint32_t external_hard_hold_mask{};
  // The external safety producer increments this for transitions that may
  // assert and clear between two aggregate() calls.
  std::uint64_t external_gate_revision{};
  HealthDecision hardware_health;
};

struct SafetyGateDecision
{
  GateSnapshot gates;
  bool internal_fault_latched{false};
};

class SafetyGateAggregator final
{
public:
  SafetyGateDecision aggregate(const SafetyGateInput & input) noexcept;

  bool internal_fault_latched() const noexcept;
  std::uint64_t gate_sequence() const noexcept;

private:
  struct ObservedState
  {
    bool dual_owner_ready{false};
    bool safety_permit_fresh{false};
    bool stationary_feedback_fresh{false};
    bool stationary{false};
    std::uint32_t hard_hold_mask{};
  };

  void latch_internal_fault() noexcept;
  void advance_sequence(std::uint64_t amount) noexcept;

  std::optional<ObservedState> previous_state_;
  std::optional<std::uint64_t> previous_external_revision_;
  std::optional<std::uint64_t> previous_health_revision_;
  bool internal_fault_latched_{false};
  std::uint64_t gate_sequence_{};
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__SAFETY_GATE_AGGREGATOR_HPP_
